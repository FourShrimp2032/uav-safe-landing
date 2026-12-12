// UART ultrasonic rangefinder, DFRobot A01NYUB / A02YYUW protocol (the sensor on the
// drone is marked A0120AU and is read the same way: 9600 baud, 8N1, it sends by itself).
//
// One frame = 4 bytes: 0xFF, distance high byte, distance low byte, checksum, where
// checksum = (0xFF + high + low) & 0xFF and distance = high * 256 + low, in millimetres.
// https://wiki.dfrobot.com/sen0313/docs/20019
//
// Pure C++, no ROS, so the parsing can be unit-tested.
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace safe_landing {

class UltrasonicParser {
public:
    // Feed raw bytes as they arrive (any split). Returns the distance in millimetres of
    // every complete frame with a correct checksum, in order.
    std::vector<int> feed(const std::uint8_t *data, std::size_t size);

    long good_frames() const { return good_; }
    long bad_frames() const { return bad_; }   // 0xFF seen, but the checksum was wrong

private:
    std::uint8_t frame_[4] = {0, 0, 0, 0};
    int have_ = 0;
    long good_ = 0;
    long bad_ = 0;
};

}  // namespace safe_landing
