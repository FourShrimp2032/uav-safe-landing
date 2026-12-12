#pragma once
#include <cstdint>
#include <memory>
namespace mavros_msgs { namespace srv {
struct CommandBool {
    struct Request { bool value = false; };
    struct Response { bool success = false; uint8_t result = 0; };
};
} }
