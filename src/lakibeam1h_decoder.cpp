#include "lakibeam1h_decoder.h"

#include <cmath>
#include <limits>

namespace lakibeam1h {
namespace {
const double pi = 3.14159265358979323846;
const std::uint32_t hour_us = 3600000000U;
const std::size_t max_points = 10000;
unsigned u16(const std::uint8_t* p) { return p[0] | (unsigned(p[1]) << 8); }
std::uint32_t u32(const std::uint8_t* p) {
    return u16(p) | (std::uint32_t(u16(p + 2)) << 16);
}
std::uint32_t elapsed(std::uint32_t now, std::uint32_t before) {
    return now >= before ? now - before : hour_us - before + now;
}
bool valid_range(float range, float minimum, float maximum) {
    return range > 0 && range >= minimum && range <= maximum;
}
double angle(unsigned azimuth, bool inverted, double offset) {
    const double degrees = double(azimuth) / 100.0 - 180.0;
    return ((inverted ? -degrees : degrees) + offset) * pi / 180.0;
}
}  // namespace

Decoder::Decoder() : rejected_(0) { reset(); }
void Decoder::reset() {
    frame_ = Frame();
    have_previous_ = synchronized_ = false;
    previous_angle_ = previous_step_ = 0;
    previous_timestamp_ = first_timestamp_ = 0;
}

bool Decoder::consume(const std::uint8_t* data, std::size_t size,
                      double host_stamp, Frame& completed) {
    // The new path accepts only normal single-return 1H packets. Diagnostic
    // dual lanes have other units and must never be rendered as normal ranges.
    bool valid = data && size == 1206;
    unsigned step = 0;
    if (valid) {
        valid = data[1204] == 0x37 && data[1205] == 0x40;
        for (unsigned b = 0; b < 12 && valid; ++b) {
            const std::uint8_t* block = data + b * 100;
            valid = u16(block) == 0xeeff && u16(block + 2) < 36000;
            if (b < 11) {
                const unsigned delta = (u16(block + 102) + 36000 - u16(block + 2)) % 36000;
                const unsigned current = delta / 16;
                valid = valid && delta % 16 == 0 &&
                    (current == 4 || current == 8 || current == 12 || current == 16) &&
                    (!step || current == step);
                step = current;
            }
            for (unsigned c = 0; c < 16 && valid; ++c)
                valid = u16(block + 4 + c * 6 + 3) == 0 && block[4 + c * 6 + 5] == 0;
        }
    }
    const std::uint32_t timestamp = valid ? u32(data + 1200) : 0;
    if (!valid || timestamp >= hour_us) {
        ++rejected_;
        reset();
        return false;
    }
    const unsigned first_angle = u16(data + 2);
    if (have_previous_) {
        const std::uint32_t dt = elapsed(timestamp, previous_timestamp_);
        if (!dt && first_angle == previous_angle_) return false; // duplicate
        if (!dt || dt > 500000 || step != previous_step_) {
            // Includes out-of-order packets, clock jumps and mode changes.
            reset();
        }
    }
    // Equal starts with a newer timestamp also delimit a sector that fits in
    // one UDP packet. Identical timestamp/start pairs were removed above.
    const bool boundary = have_previous_ && first_angle <= previous_angle_;
    bool ready = false;
    if (boundary) {
        const std::uint32_t duration = elapsed(timestamp, first_timestamp_);
        if (synchronized_ && !frame_.points.empty() && duration > 0 && duration <= 500000) {
            frame_.duration = duration * 1e-6;
            // Packet timestamps locate the first physical point. Intermediate
            // point times assume uniform rotation, as in the paired firmware.
            for (std::size_t i = 0; i < frame_.points.size(); ++i)
                frame_.points[i].time += (i % 192) * frame_.duration * step / 36000.0;
            completed = frame_;
            ready = true;
        }
        frame_.points.clear();
        synchronized_ = true;
    }
    if (frame_.points.empty()) {
        first_timestamp_ = timestamp;
        frame_.host_stamp = host_stamp;
        frame_.step = step;
    }
    if (frame_.points.size() + 192 > max_points) {
        ++rejected_;
        reset();
        return ready;
    }
    for (unsigned b = 0; b < 12; ++b) {
        const std::uint8_t* block = data + b * 100;
        for (unsigned c = 0; c < 16; ++c) {
            const Point point = {(u16(block + 2) + c * step) % 36000,
                float(u16(block + 4 + c * 6)) * 0.002f,
                float(block[4 + c * 6 + 2]), elapsed(timestamp, first_timestamp_) * 1e-6};
            frame_.points.push_back(point);
        }
    }
    previous_timestamp_ = timestamp;
    previous_angle_ = first_angle;
    previous_step_ = step;
    have_previous_ = true;
    return ready;
}

Scan make_scan(const Frame& frame, bool inverted, double offset,
               float range_min, float range_max) {
    Scan scan;
    const std::size_t count = frame.step ? 36000 / frame.step : 0;
    scan.angle_min = -pi + offset * pi / 180.0;
    scan.angle_increment = count ? 2 * pi / count : 0;
    scan.angle_max = scan.angle_min + (count ? count - 1 : 0) * scan.angle_increment;
    scan.ranges.assign(count, std::numeric_limits<float>::infinity());
    scan.intensities.assign(count, 0);
    for (const Point& point : frame.points) {
        if (!count || !valid_range(point.range, range_min, range_max)) continue;
        const unsigned azimuth = inverted ? (36000 - point.angle) % 36000 : point.angle;
        const std::size_t bin = (azimuth + frame.step / 2) / frame.step % count;
        if (point.range < scan.ranges[bin]) {
            scan.ranges[bin] = point.range;
            scan.intensities[bin] = point.intensity;
        }
    }
    return scan;
}

std::vector<CartesianPoint> make_cloud(const Frame& frame, bool inverted,
                                     double offset, float range_min, float range_max) {
    std::vector<CartesianPoint> cloud;
    cloud.reserve(frame.points.size());
    for (const Point& point : frame.points) {
        if (!valid_range(point.range, range_min, range_max)) continue;
        const double theta = angle(point.angle, inverted, offset);
        const CartesianPoint p = {float(std::cos(theta) * point.range),
            float(std::sin(theta) * point.range), 0, point.intensity, float(point.time)};
        cloud.push_back(p);
    }
    return cloud;
}
}  // namespace lakibeam1h
