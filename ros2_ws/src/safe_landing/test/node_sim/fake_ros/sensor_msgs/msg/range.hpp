#pragma once
#include <cstdint>
#include <memory>
#include "std_msgs/msg/header.hpp"
namespace sensor_msgs { namespace msg {
struct Range {
    using SharedPtr = std::shared_ptr<Range>;
    using ConstSharedPtr = std::shared_ptr<const Range>;
    static constexpr uint8_t ULTRASOUND = 0;
    static constexpr uint8_t INFRARED = 1;
    std_msgs::msg::Header header;
    uint8_t radiation_type = 0;
    float field_of_view = 0, min_range = 0, max_range = 0, range = 0;
};
} }
