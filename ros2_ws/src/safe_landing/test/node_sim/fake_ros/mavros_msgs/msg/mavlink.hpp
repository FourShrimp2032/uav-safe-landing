#pragma once
#include <cstdint>
#include <memory>
#include <vector>
#include "std_msgs/msg/header.hpp"
namespace mavros_msgs { namespace msg {
struct Mavlink {
    using SharedPtr = std::shared_ptr<Mavlink>;
    using ConstSharedPtr = std::shared_ptr<const Mavlink>;
    std_msgs::msg::Header header;
    uint8_t framing_status = 0, magic = 0, len = 0, incompat_flags = 0, compat_flags = 0, seq = 0;
    uint8_t sysid = 0, compid = 0;
    uint32_t msgid = 0;
    uint16_t checksum = 0;
    std::vector<uint64_t> payload64;
    std::vector<uint8_t> signature;
};
} }
