#include "lakibeam1h_decoder.h"
#include <cassert>
#include <cmath>
#include <fstream>
#include <iostream>
#include <vector>

namespace {
const unsigned hour = 3600000000U;
void put16(std::vector<std::uint8_t>& p, unsigned at, unsigned value) {
    p[at] = value & 255; p[at + 1] = value >> 8;
}
std::vector<std::uint8_t> packet(unsigned azimuth, unsigned step, unsigned time) {
    std::vector<std::uint8_t> p(1206, 0);
    for (unsigned b = 0; b < 12; ++b) {
        put16(p, b * 100, 0xeeff);
        put16(p, b * 100 + 2, (azimuth + b * 16 * step) % 36000);
        for (unsigned c = 0; c < 16; ++c) {
            put16(p, b * 100 + 4 + c * 6, 500); // exactly one metre
            p[b * 100 + 6 + c * 6] = 42;
        }
    }
    for (unsigned i = 0; i < 4; ++i) p[1200 + i] = (time >> (i * 8)) & 255;
    p[1204] = 0x37; p[1205] = 0x40;
    return p;
}
void unit_tests() {
    for (unsigned step : {4U, 8U, 12U, 16U}) {
        lakibeam1h::Decoder decoder;
        lakibeam1h::Frame frame;
        const unsigned packets = (30720 + 192 * step - 1) / (192 * step);
        unsigned published = 0;
        for (unsigned revolution = 0; revolution < 4; ++revolution) {
            for (unsigned n = 0; n < packets; ++n) {
                const unsigned t = (hour - 5000ULL + (revolution * packets + n) * 1000ULL) % hour;
                auto p = packet(3072 + n * 192 * step, step, t);
                if (decoder.consume(p.data(), p.size(), 100.0 + t * 1e-6, frame)) {
                    ++published;
                    assert(frame.points.size() == packets * 192);
                    assert(std::fabs(frame.points[0].range - 1.0) < 1e-6);
                    assert(std::fabs(frame.duration - packets * .001) < 1e-9);
                    assert(frame.points.back().time > frame.points.front().time);
                    auto scan = lakibeam1h::make_scan(frame, false, 0, 0, 100);
                    assert(scan.ranges.size() == 36000 / step);
                    assert(std::isinf(scan.ranges[0])); // no fake full-circle stretching
                    assert(scan.ranges[3072 / step] == 1.0f);
                    assert(std::fabs(scan.angle_max - scan.angle_min -
                        (scan.ranges.size() - 1) * scan.angle_increment) < 1e-9);
                }
            }
        }
        assert(published == 2); // initial partial and last pending frames discarded
    }
    lakibeam1h::Decoder decoder;
    lakibeam1h::Frame frame;
    auto p = packet(3072, 16, 100);
    decoder.consume(p.data(), p.size(), 0, frame);
    decoder.consume(p.data(), p.size(), 0, frame);
    assert(decoder.buffered_points() == 192); // duplicate
    for (unsigned mutation = 0; mutation < 5; ++mutation) {
        auto bad = p;
        std::size_t size = bad.size();
        if (mutation == 0) --size;
        if (mutation == 1) { bad.push_back(0); ++size; }
        if (mutation == 2) bad[400] = 0;
        if (mutation == 3) bad[1205] = 0;
        if (mutation == 4) bad[7] = 1; // diagnostic return2
        assert(!decoder.consume(bad.data(), size, 0, frame));
        assert(decoder.buffered_points() == 0);
    }
    for (unsigned n = 0; n < 1000; ++n) {
        p = packet(3072 + n, 4, 1000 + n * 1000);
        assert(!decoder.consume(p.data(), p.size(), 0, frame));
        assert(decoder.buffered_points() <= 10000);
    }
    assert(decoder.rejected_packets() > 5);

    decoder.reset();
    unsigned short_frames = 0;
    for (unsigned n = 0; n < 4; ++n) {
        p = packet(3072, 16, 1000 + n * 10000);
        if (decoder.consume(p.data(), p.size(), n * .01, frame)) ++short_frames;
    }
    assert(short_frames == 2); // repeated starts of single-packet sectors

    frame.step = 16;
    frame.points = {{9000, 2.0f, 42, .001}, {18000, 0, 0, 0}};
    for (bool inverted : {false, true}) {
        auto cloud = lakibeam1h::make_cloud(frame, inverted, 30, 0, 100);
        auto scan = lakibeam1h::make_scan(frame, inverted, 30, 0, 100);
        assert(cloud.size() == 1 && cloud[0].intensity == 42);
        const double theta = std::atan2(cloud[0].y, cloud[0].x);
        const unsigned bin = inverted ? (27000 + 8) / 16 : (9000 + 8) / 16;
        assert(scan.ranges[bin] == 2.0f);
        assert(std::fabs(std::sin(theta - scan.angle_min - bin * scan.angle_increment)) < .002);
        assert(std::fabs(std::hypot(cloud[0].x, cloud[0].y) - 2) < 1e-6);
    }
    std::cout << "PASS units, sector frames, all four resolutions, hour rollover, duplicate/malformed/dual packets, bounded buffering and scan/cloud geometry\n";
}
void replay(const char* path) {
    std::ifstream stream(path, std::ios::binary);
    assert(stream.good());
    std::vector<std::uint8_t> data(1206);
    lakibeam1h::Decoder decoder;
    lakibeam1h::Frame frame;
    unsigned packets = 0, frames = 0;
    std::size_t points = 0;
    while (stream.read(reinterpret_cast<char*>(data.data()), data.size())) {
        ++packets;
        if (decoder.consume(data.data(), data.size(), packets * .001, frame)) {
            ++frames;
            auto scan = lakibeam1h::make_scan(frame, false, 0, 0, 100);
            auto cloud = lakibeam1h::make_cloud(frame, false, 0, 0, 100);
            points += cloud.size();
            assert(scan.ranges.size() == 36000 / frame.step);
            for (const auto& point : cloud) {
                assert(std::isfinite(point.x) && std::isfinite(point.y));
                assert(point.time >= 0 && point.time <= frame.duration * 1.05);
            }
        }
    }
    assert(stream.gcount() == 0 && frames > 0 && points > 0);
    std::cout << "PASS physical packet replay: packets=" << packets << " frames=" << frames
              << " valid_cloud_points=" << points << " rejected=" << decoder.rejected_packets() << '\n';
}
}
int main(int argc, char** argv) {
    unit_tests();
    if (argc > 1) replay(argv[1]);
}
