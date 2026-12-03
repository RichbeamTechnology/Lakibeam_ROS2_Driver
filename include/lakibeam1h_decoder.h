#ifndef LAKIBEAM1H_DECODER_H
#define LAKIBEAM1H_DECODER_H

#include <cstddef>
#include <cstdint>
#include <vector>

namespace lakibeam1h {

struct Point {
    unsigned angle;  // hundredths of a degree, sensor coordinates
    float range;     // metres; zero is an invalid return
    float intensity;
    double time;     // packet time relative to the frame, seconds
};

struct Frame {
    std::vector<Point> points;
    unsigned step;
    double host_stamp;  // ROS reception time of the first packet
    double duration;
};

struct Scan {
    double angle_min, angle_max, angle_increment;
    std::vector<float> ranges, intensities;
};

struct CartesianPoint { float x, y, z, intensity, time; };

class Decoder {
public:
    Decoder();
    // One packet belongs to one firmware frame. The next repeated/decreasing start closes
    // the frame; the initial partial frame is discarded. Never writes a device.
    bool consume(const std::uint8_t* data, std::size_t size, double host_stamp,
                 Frame& completed);
    void reset();
    std::size_t buffered_points() const { return frame_.points.size(); }
    std::uint64_t rejected_packets() const { return rejected_; }

private:
    Frame frame_;
    bool have_previous_, synchronized_;
    unsigned previous_angle_, previous_step_;
    std::uint32_t previous_timestamp_, first_timestamp_;
    std::uint64_t rejected_;
};

Scan make_scan(const Frame& frame, bool inverted, double offset_degrees,
               float range_min, float range_max);
std::vector<CartesianPoint> make_cloud(const Frame& frame, bool inverted,
                                     double offset_degrees,
                                     float range_min, float range_max);

}  // namespace lakibeam1h
#endif
