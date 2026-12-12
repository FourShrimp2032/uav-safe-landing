#include <cstdint>
#include <iostream>
#include <string>
#include <vector>

#include "safe_landing/ultrasonic.hpp"

namespace {

using safe_landing::UltrasonicParser;
int failures = 0;

void check(bool condition, const std::string &name) {
    if (!condition) {
        std::cerr << "FAIL: " << name << '\n';
        ++failures;
    }
}

std::vector<std::uint8_t> frame(int mm) {
    std::uint8_t high = static_cast<std::uint8_t>(mm / 256), low = static_cast<std::uint8_t>(mm % 256);
    return {0xFF, high, low, static_cast<std::uint8_t>((0xFF + high + low) & 0xFF)};
}

std::vector<int> feed(UltrasonicParser &parser, const std::vector<std::uint8_t> &bytes) {
    return parser.feed(bytes.data(), bytes.size());
}

void test_documented_example() {
    // The DFRobot example: 0xFF 0x07 0xA1 0xA7 = 1953 mm.
    UltrasonicParser parser;
    std::vector<int> d = feed(parser, {0xFF, 0x07, 0xA1, 0xA7});
    check(d.size() == 1 && d[0] == 1953, "documented example frame = 1953 mm");
}

void test_stream_and_split() {
    UltrasonicParser parser;
    std::vector<std::uint8_t> bytes;
    for (int mm : {830, 831, 2500, 7499}) {
        auto f = frame(mm);
        bytes.insert(bytes.end(), f.begin(), f.end());
    }
    std::vector<int> all;
    for (std::size_t i = 0; i < bytes.size(); i += 3) {   // arrives in odd pieces
        std::size_t n = std::min<std::size_t>(3, bytes.size() - i);
        auto d = parser.feed(bytes.data() + i, n);
        all.insert(all.end(), d.begin(), d.end());
    }
    check((all == std::vector<int>{830, 831, 2500, 7499}), "stream split into 3-byte pieces");
    check(parser.good_frames() == 4 && parser.bad_frames() == 0, "frame counters");
}

void test_garbage_and_bad_checksum() {
    UltrasonicParser parser;
    std::vector<std::uint8_t> bytes = {0x12, 0x34, 0x00};          // noise before
    std::vector<std::uint8_t> bad = {0xFF, 0x03, 0x3E, 0x00};       // wrong checksum
    bytes.insert(bytes.end(), bad.begin(), bad.end());
    auto good = frame(830);
    bytes.insert(bytes.end(), good.begin(), good.end());
    std::vector<int> d = feed(parser, bytes);
    check(d.size() == 1 && d[0] == 830, "noise and a corrupt frame are skipped");
    check(parser.bad_frames() == 1, "corrupt frame counted");
}

void test_resync_on_ff_inside() {
    // Start reading in the middle of a frame whose low byte is 0xFF (mm = 511):
    // the parser must not lose the next real frame.
    UltrasonicParser parser;
    auto a = frame(511);   // FF 01 FF FF
    auto b = frame(1200);
    std::vector<std::uint8_t> bytes(a.begin() + 2, a.end());   // "FF FF" tail of frame a
    bytes.insert(bytes.end(), b.begin(), b.end());
    std::vector<int> d = feed(parser, bytes);
    check(!d.empty() && d.back() == 1200, "recovers the next frame after starting mid-frame");
}

}  // namespace

int main() {
    test_documented_example();
    test_stream_and_split();
    test_garbage_and_bad_checksum();
    test_resync_on_ff_inside();
    if (failures == 0) {
        std::cout << "All ultrasonic parser tests passed\n";
    }
    return failures == 0 ? 0 : 1;
}
