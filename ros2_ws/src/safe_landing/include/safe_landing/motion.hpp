#pragma once

#include <deque>
#include <optional>
#include <vector>

#include <opencv2/core.hpp>

#include "safe_landing/look.hpp"

namespace safe_landing {

struct MotionParams {
    int work_width = 480;
    int diff_threshold = 28;
    double min_area_m2 = 0.08;
    int persist_frames = 2;
    int history = 3;
    double persist_radius_m = 1.0;
    int min_matches = 30;
    int min_second_plane = 15;
    double parallax_max_angle_deg = 35.0;
    double parallax_min_flow_px = 0.5;
};

struct Blob {
    double u;
    double v;
    double radius_px;
    double area_m2;
};

class MotionDetector {
public:
    explicit MotionDetector(MotionParams params = {});

    void reset();
    std::vector<Blob> update(const cv::Mat &bgr, double gsd_m,
                             std::optional<cv::Point2d> epipole_uv = std::nullopt,
                             std::optional<double> agl = std::nullopt);
    bool reliable() const;

private:
    cv::Mat track(const cv::Mat &previous, const cv::Mat &current,
                  std::optional<double> ground_growth, const cv::Mat &mask) const;
    std::vector<Blob> diff_blobs(const cv::Mat &current, const cv::Mat &homography,
                                 double gsd_small, double scale,
                                 std::optional<cv::Point2d> epipole) const;
    bool is_parallax(const cv::Mat &flow, const cv::Mat &labels, int label,
                     cv::Point2d center, cv::Point2d epipole) const;
    std::vector<Blob> persistent(const std::vector<Blob> &blobs, double gsd_m) const;

    MotionParams params_;
    LookParams look_params_;
    cv::Mat previous_;
    cv::Mat previous_ground_;
    std::optional<double> previous_agl_;
    std::deque<std::vector<Blob>> recent_;
    bool reliable_ = false;
};

}
