#pragma once
#include <cstdint>
#include <memory>
#include "std_msgs/msg/header.hpp"
namespace mavros_msgs { namespace msg {
struct ExtendedState {
    using SharedPtr = std::shared_ptr<ExtendedState>;
    using ConstSharedPtr = std::shared_ptr<const ExtendedState>;
    std_msgs::msg::Header header;
    uint8_t vtol_state = 0;
    uint8_t landed_state = 0;   // 0 undefined, 1 on ground, 2 in air, 3 takeoff, 4 landing
};
} }
