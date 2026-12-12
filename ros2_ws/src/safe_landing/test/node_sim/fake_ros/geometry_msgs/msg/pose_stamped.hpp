#pragma once
#include <memory>
#include "std_msgs/msg/header.hpp"
namespace geometry_msgs { namespace msg {
struct Point { double x = 0.0, y = 0.0, z = 0.0; };
struct Quaternion { double x = 0.0, y = 0.0, z = 0.0, w = 1.0; };
struct Vector3 { double x = 0.0, y = 0.0, z = 0.0; };
struct Pose { Point position; Quaternion orientation; };
struct PoseStamped {
    using SharedPtr = std::shared_ptr<PoseStamped>;
    using ConstSharedPtr = std::shared_ptr<const PoseStamped>;
    std_msgs::msg::Header header;
    Pose pose;
};
} }
