#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include "std_msgs/msg/header.hpp"
namespace mavros_msgs { namespace msg {
struct State {
    using SharedPtr = std::shared_ptr<State>;
    using ConstSharedPtr = std::shared_ptr<const State>;
    std_msgs::msg::Header header;
    bool connected = false, armed = false, guided = false, manual_input = false;
    std::string mode;
    uint8_t system_status = 0;
};
} }
