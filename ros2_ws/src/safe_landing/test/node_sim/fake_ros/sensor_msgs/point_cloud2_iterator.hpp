#pragma once
// Enough of the real header for landing_node.cpp: xyz float clouds only.
#include <cstring>
#include <string>
#include "sensor_msgs/msg/point_cloud2.hpp"
namespace sensor_msgs {
class PointCloud2Modifier {
public:
    explicit PointCloud2Modifier(msg::PointCloud2 &cloud) : cloud_(cloud) {}
    void setPointCloud2FieldsByString(int, const char *) {
        cloud_.fields = {{"x", 0, 7, 1}, {"y", 4, 7, 1}, {"z", 8, 7, 1}};
        cloud_.point_step = 12;
    }
    void resize(size_t n) {
        cloud_.width = static_cast<uint32_t>(n);
        cloud_.height = 1;
        cloud_.row_step = cloud_.point_step * cloud_.width;
        cloud_.data.assign(cloud_.row_step, 0);
    }
private:
    msg::PointCloud2 &cloud_;
};
template <typename T>
class PointCloud2Iterator {
public:
    PointCloud2Iterator(msg::PointCloud2 &cloud, const std::string &field) : cloud_(cloud) {
        offset_ = field == "x" ? 0 : field == "y" ? 4 : 8;
    }
    T &operator*() { return *reinterpret_cast<T *>(&cloud_.data[index_ * 12 + offset_]); }
    PointCloud2Iterator &operator++() { ++index_; return *this; }
private:
    msg::PointCloud2 &cloud_;
    size_t offset_ = 0;
    size_t index_ = 0;
};
}
