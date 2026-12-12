#include "safe_landing/ultrasonic.hpp"

namespace safe_landing {

std::vector<int> UltrasonicParser::feed(const std::uint8_t *data, std::size_t size) {
    std::vector<int> distances;
    for (std::size_t index = 0; index < size; ++index) {
        std::uint8_t byte = data[index];
        if (have_ == 0) {
            if (byte == 0xFF) {
                frame_[have_++] = byte;
            }
            continue;   // anything before a header is skipped
        }
        frame_[have_++] = byte;
        if (have_ < 4) {
            continue;
        }
        std::uint8_t sum = static_cast<std::uint8_t>((0xFF + frame_[1] + frame_[2]) & 0xFF);
        if (sum == frame_[3]) {
            distances.push_back(frame_[1] * 256 + frame_[2]);
            ++good_;
            have_ = 0;
            continue;
        }
        // Wrong checksum: we may have started on a 0xFF inside a frame. Restart from the
        // next 0xFF in what we hold, so no real frame is lost.
        ++bad_;
        int restart = 0;
        for (int i = 1; i < 4; ++i) {
            if (frame_[i] == 0xFF) {
                restart = i;
                break;
            }
        }
        if (restart == 0) {
            have_ = 0;
        } else {
            for (int i = restart; i < 4; ++i) {
                frame_[i - restart] = frame_[i];
            }
            have_ = 4 - restart;
        }
    }
    return distances;
}

}  // namespace safe_landing
