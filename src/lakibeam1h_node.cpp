#include "lakibeam1h_decoder.h"

#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <arpa/inet.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <stdexcept>

namespace {
class Socket {
public:
    Socket() : fd(::socket(AF_INET, SOCK_DGRAM, 0)) {
        if (fd < 0) throw std::runtime_error(std::string("socket: ") + std::strerror(errno));
    }
    ~Socket() { ::close(fd); }
    Socket(const Socket&) = delete;
    Socket& operator=(const Socket&) = delete;
    const int fd;
};

class LakiBeam1H : public rclcpp::Node {
public:
    LakiBeam1H() : Node("lakibeam1h") {
        // Startup-only parameters cannot silently change without reconfiguring RX.
        host_ = parameter<std::string>("hostip", "0.0.0.0");
        sensor_ = parameter<std::string>("sensorip", "192.168.198.2");
        frame_id_ = parameter<std::string>("frame_id", "laser");
        const auto type = parameter<std::string>("output_type", "both");
        const auto scan_topic = parameter<std::string>("scan_topic", "scan");
        const auto pcd_topic = parameter<std::string>("pcd_topic", "pcd");
        const auto reliability = parameter<std::string>("qos_reliability", "reliable");
        port_ = parameter<int>("port", 2368);
        inverted_ = parameter<bool>("inverted", false);
        offset_ = parameter<double>("angle_offset", 0.0);
        minimum_ = parameter<double>("range_min", 0.0);
        maximum_ = parameter<double>("range_max", 100.0);
        if (inet_pton(AF_INET, host_.c_str(), &local_.sin_addr) != 1 ||
            inet_pton(AF_INET, sensor_.c_str(), &expected_) != 1 ||
            expected_.s_addr == INADDR_ANY || port_ < 1 || port_ > 65535 || frame_id_.empty() ||
            (type != "scan" && type != "pcd" && type != "both") ||
            (reliability != "reliable" && reliability != "best_effort") ||
            !std::isfinite(offset_) || !std::isfinite(minimum_) || !std::isfinite(maximum_) ||
            minimum_ < 0 || maximum_ <= minimum_ || maximum_ > 131.07 ||
            (type == "both" && get_node_topics_interface()->resolve_topic_name(scan_topic) ==
                               get_node_topics_interface()->resolve_topic_name(pcd_topic))) {
            throw std::invalid_argument("Invalid 1H address, port, topics, output_type, QoS or range parameters");
        }
        rclcpp::QoS qos(rclcpp::KeepLast(5));
        qos.durability_volatile();
        if (reliability == "best_effort") qos.best_effort();
        else qos.reliable();
        if (type != "pcd") scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>(scan_topic, qos);
        if (type != "scan") pcd_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(pcd_topic, qos);
    }

    void run() {
        Socket socket;
        local_.sin_family = AF_INET;
        local_.sin_port = htons(static_cast<uint16_t>(port_));
        int buffer_size = 4 * 1024 * 1024;
        if (setsockopt(socket.fd, SOL_SOCKET, SO_RCVBUF, &buffer_size, sizeof(buffer_size)) < 0)
            RCLCPP_WARN(get_logger(), "Cannot enlarge UDP receive buffer: %s", std::strerror(errno));
        // Exclusive bind: never split one sensor stream between competing nodes.
        if (bind(socket.fd, reinterpret_cast<sockaddr*>(&local_), sizeof(local_)) < 0)
            throw std::runtime_error("bind " + host_ + ":" + std::to_string(port_) + ": " + std::strerror(errno));
        RCLCPP_INFO(get_logger(), "1H / 1H Pro: listen %s:%d, source %s; receive-only (no device writes)",
                    host_.c_str(), port_, sensor_.c_str());
        lakibeam1h::Decoder decoder;
        auto last_frame = std::chrono::steady_clock::now();
        auto last_warning = last_frame;
        auto last_reject_warning = last_frame - std::chrono::seconds(5);
        while (rclcpp::ok()) {
            rclcpp::spin_some(shared_from_this());
            if (!rclcpp::ok()) break;
            const auto steady_now = std::chrono::steady_clock::now();
            if (steady_now - last_frame >= std::chrono::seconds(5) &&
                steady_now - last_warning >= std::chrono::seconds(5)) {
                RCLCPP_WARN(get_logger(), "No complete 1H frames for 5s: check target IP/port, sensorip, network and normal output mode");
                last_warning = steady_now;
            }
            pollfd event = {socket.fd, POLLIN, 0};
            const int available = poll(&event, 1, 100);
            if (available < 0) {
                if (errno == EINTR) continue;
                throw std::runtime_error(std::string("poll: ") + std::strerror(errno));
            }
            if (!available) continue;
            if (!(event.revents & POLLIN)) throw std::runtime_error("UDP poll error");
            // Extra byte detects oversize datagrams; MSG_DONTWAIT avoids a receive race.
            std::uint8_t data[1207];
            sockaddr_in source = {};
            socklen_t length = sizeof(source);
            const ssize_t size = recvfrom(socket.fd, data, sizeof(data), MSG_DONTWAIT,
                                         reinterpret_cast<sockaddr*>(&source), &length);
            if (size < 0) {
                if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) continue;
                throw std::runtime_error(std::string("recvfrom: ") + std::strerror(errno));
            }
            if (source.sin_addr.s_addr != expected_.s_addr) continue;
            lakibeam1h::Frame frame;
            const auto rejected = decoder.rejected_packets();
            if (decoder.consume(data, static_cast<std::size_t>(size), now().seconds(), frame)) {
                publish(frame);
                last_frame = steady_now;
            }
            if (decoder.rejected_packets() != rejected &&
                steady_now - last_reject_warning >= std::chrono::seconds(5)) {
                RCLCPP_WARN(get_logger(), "Rejected invalid/diagnostic 1H UDP packet; normal single-return output required");
                last_reject_warning = steady_now;
            }
        }
    }

private:
    template<class T> T parameter(const std::string& name, const T& value) {
        rcl_interfaces::msg::ParameterDescriptor descriptor;
        descriptor.read_only = true;
        return declare_parameter<T>(name, value, descriptor);
    }

    void publish(const lakibeam1h::Frame& frame) {
        // Device time is only microseconds within an hour, with no sync flag.
        // Use ROS receive time; do not claim a device UTC/PTP acquisition stamp.
        const rclcpp::Time stamp(static_cast<int64_t>(frame.host_stamp * 1e9), get_clock()->get_clock_type());
        if (scan_pub_) {
            auto converted = lakibeam1h::make_scan(frame, inverted_, offset_, minimum_, maximum_);
            sensor_msgs::msg::LaserScan scan;
            scan.header.frame_id = frame_id_;
            scan.header.stamp = stamp;
            scan.angle_min = converted.angle_min;
            scan.angle_max = converted.angle_max;
            scan.angle_increment = converted.angle_increment;
            scan.scan_time = frame.duration;
            scan.time_increment = 0;  // Unobserved sector/inverted order is not a uniform time grid.
            scan.range_min = minimum_;
            scan.range_max = maximum_;
            scan.ranges = std::move(converted.ranges);
            scan.intensities = std::move(converted.intensities);
            scan_pub_->publish(scan);
        }
        if (pcd_pub_) {
            const auto points = lakibeam1h::make_cloud(frame, inverted_, offset_, minimum_, maximum_);
            sensor_msgs::msg::PointCloud2 cloud;
            cloud.header.frame_id = frame_id_;
            cloud.header.stamp = stamp;
            cloud.height = 1;
            sensor_msgs::PointCloud2Modifier modifier(cloud);
            modifier.setPointCloud2Fields(5,
                "x", 1, sensor_msgs::msg::PointField::FLOAT32,
                "y", 1, sensor_msgs::msg::PointField::FLOAT32,
                "z", 1, sensor_msgs::msg::PointField::FLOAT32,
                "intensity", 1, sensor_msgs::msg::PointField::FLOAT32,
                "time", 1, sensor_msgs::msg::PointField::FLOAT32);
            modifier.resize(points.size());
            const uint16_t endian_test = 1;
            cloud.is_bigendian = *reinterpret_cast<const uint8_t*>(&endian_test) == 0;
            cloud.is_dense = true;
            if (!points.empty()) {
                sensor_msgs::PointCloud2Iterator<float> x(cloud, "x");
                for (const auto& p : points) {
                    x[0] = p.x; x[1] = p.y; x[2] = p.z; x[3] = p.intensity; x[4] = p.time;
                    ++x;
                }
            }
            pcd_pub_->publish(cloud);
        }
    }

    std::string host_, sensor_, frame_id_;
    int port_;
    bool inverted_;
    double offset_, minimum_, maximum_;
    sockaddr_in local_ = {};
    in_addr expected_ = {};
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pcd_pub_;
};
}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    int result = EXIT_SUCCESS;
    try {
        auto node = std::make_shared<LakiBeam1H>();
        node->run();
    } catch (const std::exception& error) {
        // A signal can invalidate the context during spin/publish.
        if (rclcpp::ok()) {
            RCLCPP_FATAL(rclcpp::get_logger("lakibeam1h"), "%s", error.what());
            result = EXIT_FAILURE;
        }
    }
    rclcpp::shutdown();
    return result;
}
