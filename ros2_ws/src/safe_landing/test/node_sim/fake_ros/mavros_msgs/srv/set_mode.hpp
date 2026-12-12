#pragma once
#include <cstdint>
#include <memory>
#include <string>
namespace mavros_msgs { namespace srv {
struct SetMode {
    struct Request { uint8_t base_mode = 0; std::string custom_mode; };
    struct Response { bool mode_sent = false; };
};
} }
