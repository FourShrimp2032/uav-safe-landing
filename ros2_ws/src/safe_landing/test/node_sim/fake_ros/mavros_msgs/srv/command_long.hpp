#pragma once
#include <cstdint>
#include <memory>
namespace mavros_msgs { namespace srv {
struct CommandLong {
    struct Request {
        bool broadcast = false;
        uint16_t command = 0;
        uint8_t confirmation = 0;
        float param1 = 0, param2 = 0, param3 = 0, param4 = 0, param5 = 0, param6 = 0, param7 = 0;
    };
    struct Response { bool success = false; uint8_t result = 0; };
};
} }
