#pragma once
// bgr8 / rgb8 only: what the camera and landing_node use.
#include <memory>
#include <stdexcept>
#include <string>
#include <opencv2/imgproc.hpp>
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/header.hpp"
namespace cv_bridge {
struct Exception : std::runtime_error {
    using std::runtime_error::runtime_error;
};
struct CvImage {
    std_msgs::msg::Header header;
    std::string encoding;
    cv::Mat image;
    CvImage() = default;
    CvImage(const std_msgs::msg::Header &h, const std::string &e, const cv::Mat &m)
        : header(h), encoding(e), image(m) {}
    sensor_msgs::msg::Image::SharedPtr toImageMsg() const {
        auto msg = std::make_shared<sensor_msgs::msg::Image>();
        msg->header = header;
        msg->encoding = encoding;
        msg->height = static_cast<uint32_t>(image.rows);
        msg->width = static_cast<uint32_t>(image.cols);
        msg->step = static_cast<uint32_t>(image.cols * image.elemSize());
        cv::Mat c = image.isContinuous() ? image : image.clone();
        msg->data.assign(c.data, c.data + c.total() * c.elemSize());
        return msg;
    }
};
using CvImagePtr = std::shared_ptr<CvImage>;
inline CvImagePtr toCvCopy(const sensor_msgs::msg::Image::ConstSharedPtr &msg,
                           const std::string &encoding) {
    if (encoding != "bgr8" || (msg->encoding != "bgr8" && msg->encoding != "rgb8")) {
        throw Exception("fake cv_bridge: only bgr8/rgb8 -> bgr8");
    }
    if (msg->data.size() < static_cast<size_t>(msg->step) * msg->height) {
        throw Exception("fake cv_bridge: image data too short");
    }
    cv::Mat view(static_cast<int>(msg->height), static_cast<int>(msg->width), CV_8UC3,
                 const_cast<uint8_t *>(msg->data.data()), msg->step);
    auto out = std::make_shared<CvImage>();
    out->header = msg->header;
    out->encoding = "bgr8";
    if (msg->encoding == "rgb8") {
        cv::cvtColor(view, out->image, cv::COLOR_RGB2BGR);
    } else {
        out->image = view.clone();
    }
    return out;
}
}
