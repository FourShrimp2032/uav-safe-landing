#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include "std_msgs/msg/header.hpp"
namespace mavros_msgs { namespace msg {
struct StatusText {
    using SharedPtr = std::shared_ptr<StatusText>;
    using ConstSharedPtr = std::shared_ptr<const StatusText>;
    std_msgs::msg::Header header;
    uint8_t severity = 0;
    std::string text;
};
} }
