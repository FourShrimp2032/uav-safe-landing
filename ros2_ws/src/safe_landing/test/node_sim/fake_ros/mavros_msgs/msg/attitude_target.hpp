#pragma once
#include <cstdint>
#include <memory>
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "std_msgs/msg/header.hpp"
namespace mavros_msgs { namespace msg {
struct AttitudeTarget {
    using SharedPtr = std::shared_ptr<AttitudeTarget>;
    using ConstSharedPtr = std::shared_ptr<const AttitudeTarget>;
    static constexpr uint8_t IGNORE_ROLL_RATE = 1;
    static constexpr uint8_t IGNORE_PITCH_RATE = 2;
    static constexpr uint8_t IGNORE_YAW_RATE = 4;
    static constexpr uint8_t IGNORE_THRUST = 64;
    static constexpr uint8_t IGNORE_ATTITUDE = 128;
    std_msgs::msg::Header header;
    uint8_t type_mask = 0;
    geometry_msgs::msg::Quaternion orientation;
    geometry_msgs::msg::Vector3 body_rate;
    float thrust = 0.0f;
};
} }
