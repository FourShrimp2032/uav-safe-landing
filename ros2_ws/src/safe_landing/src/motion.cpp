#include "safe_landing/motion.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#if __has_include(<opencv2/features.hpp>)
#include <opencv2/features.hpp>
#endif
#include <opencv2/video/tracking.hpp>

namespace safe_landing {

namespace {

double median(std::vector<float> values) {
    if (values.empty()) {
        return 0.0;
    }
    size_t middle = values.size() / 2;
    std::nth_element(values.begin(), values.begin() + middle, values.end());
    double upper = values[middle];
    if (values.size() % 2 == 1) {
        return upper;
    }
    std::nth_element(values.begin(), values.begin() + middle - 1, values.end());
    return (upper + values[middle - 1]) / 2.0;
}

double growth(const cv::Mat &homography, const cv::Size &size) {
    std::vector<cv::Point2f> points = {
        cv::Point2f(size.width / 2.0f, size.height / 2.0f),
        cv::Point2f(size.width / 2.0f + 50.0f, size.height / 2.0f),
        cv::Point2f(size.width / 2.0f, size.height / 2.0f + 50.0f)
    };
    std::vector<cv::Point2f> transformed;
    cv::perspectiveTransform(points, transformed, homography);
    cv::Point2f first = transformed[1] - transformed[0];
    cv::Point2f second = transformed[2] - transformed[0];
    return std::abs(first.x * second.y - first.y * second.x) / 2500.0;
}

double growth_error(const cv::Mat &homography, const cv::Size &size, double expected) {
    double actual = growth(homography, size);
    if (actual <= 0.0 || expected <= 0.0) {
        return std::numeric_limits<double>::infinity();
    }
    return std::abs(std::log(actual / expected));
}

}

MotionDetector::MotionDetector(MotionParams params) : params_(params) {}

void MotionDetector::reset() {
    previous_.release();
    previous_ground_.release();
    previous_agl_.reset();
    recent_.clear();
}

bool MotionDetector::reliable() const {
    return reliable_;
}

std::vector<Blob> MotionDetector::update(const cv::Mat &bgr, double gsd_m,
                                         std::optional<cv::Point2d> epipole_uv,
                                         std::optional<double> agl) {
    if (bgr.empty() || gsd_m <= 0.0) {
        reliable_ = false;
        return {};
    }
    double scale = static_cast<double>(params_.work_width) / bgr.cols;
    cv::Mat small_bgr, gray, small;
    cv::resize(bgr, small_bgr, cv::Size(), scale, scale, cv::INTER_AREA);
    cv::cvtColor(small_bgr, gray, cv::COLOR_BGR2GRAY);
    cv::GaussianBlur(gray, small, cv::Size(5, 5), 0.0);
    double gsd_small = gsd_m / scale;
    std::vector<Blob> blobs;
    reliable_ = false;
    if (!previous_.empty()) {
        std::optional<double> expected_growth;
        if (agl && previous_agl_ && *agl > 0.5) {
            expected_growth = std::pow(*previous_agl_ / *agl, 2.0);
        }
        cv::Mat homography = track(previous_, small, expected_growth, previous_ground_);
        if (!homography.empty()) {
            reliable_ = true;
            std::optional<cv::Point2d> epipole;
            if (epipole_uv) {
                epipole = *epipole_uv * scale;
            }
            blobs = diff_blobs(small, homography, gsd_small, scale, epipole);
        }
    }
    previous_ = small;
    previous_agl_ = agl;
    cv::Mat1b bad = bad_pixel_mask(small_bgr, gsd_small, look_params_);
    cv::bitwise_not(bad, previous_ground_);
    if (cv::countNonZero(previous_ground_) <= 0.2 * previous_ground_.total()) {
        previous_ground_.release();
    }
    recent_.push_back(blobs);
    while (static_cast<int>(recent_.size()) > params_.history) {
        recent_.pop_front();
    }
    return persistent(blobs, gsd_m);
}

cv::Mat MotionDetector::track(const cv::Mat &previous, const cv::Mat &current,
                              std::optional<double> ground_growth,
                              const cv::Mat &mask) const {
    std::vector<cv::Point2f> corners;
    cv::goodFeaturesToTrack(previous, corners, 400, 0.005, 8.0, mask);
    if (static_cast<int>(corners.size()) < params_.min_matches) {
        return {};
    }
    std::vector<cv::Point2f> next;
    std::vector<unsigned char> status;
    std::vector<float> errors;
    cv::calcOpticalFlowPyrLK(previous, current, corners, next, status, errors,
                             cv::Size(21, 21), 3);
    std::vector<cv::Point2f> from, to;
    for (size_t index = 0; index < corners.size(); ++index) {
        if (status[index]) {
            from.push_back(corners[index]);
            to.push_back(next[index]);
        }
    }
    if (static_cast<int>(from.size()) < params_.min_matches) {
        return {};
    }
    cv::Mat inliers;
    cv::Mat best = cv::findHomography(from, to, cv::RANSAC, 2.0, inliers);
    if (best.empty() || cv::countNonZero(inliers) < params_.min_matches) {
        return {};
    }
    if (!ground_growth) {
        return best;
    }
    double best_error = growth_error(best, current.size(), *ground_growth);
    std::vector<cv::Point2f> remaining_from, remaining_to;
    for (size_t index = 0; index < from.size(); ++index) {
        if (!inliers.at<unsigned char>(static_cast<int>(index))) {
            remaining_from.push_back(from[index]);
            remaining_to.push_back(to[index]);
        }
    }
    for (int iteration = 0; iteration < 2; ++iteration) {
        if (static_cast<int>(remaining_from.size()) < params_.min_second_plane) {
            break;
        }
        cv::Mat second_inliers;
        cv::Mat second = cv::findHomography(remaining_from, remaining_to,
                                            cv::RANSAC, 2.0, second_inliers);
        if (second.empty() ||
            cv::countNonZero(second_inliers) < params_.min_second_plane) {
            break;
        }
        double error = growth_error(second, current.size(), *ground_growth);
        if (error < best_error) {
            best = second;
            best_error = error;
        }
        std::vector<cv::Point2f> next_from, next_to;
        for (size_t index = 0; index < remaining_from.size(); ++index) {
            if (!second_inliers.at<unsigned char>(static_cast<int>(index))) {
                next_from.push_back(remaining_from[index]);
                next_to.push_back(remaining_to[index]);
            }
        }
        remaining_from = std::move(next_from);
        remaining_to = std::move(next_to);
    }
    return best;
}

std::vector<Blob> MotionDetector::diff_blobs(const cv::Mat &current,
                                              const cv::Mat &homography,
                                              double gsd_small, double scale,
                                              std::optional<cv::Point2d> epipole) const {
    cv::Mat warped, valid, diff, mask, labels, stats, centers;
    cv::warpPerspective(previous_, warped, homography, current.size());
    cv::warpPerspective(cv::Mat(previous_.size(), CV_8U, cv::Scalar(255)),
                        valid, homography, current.size());
    cv::erode(valid, valid, cv::Mat::ones(9, 9, CV_8U));
    cv::absdiff(current, warped, diff);
    diff.setTo(0, valid == 0);
    cv::compare(diff, params_.diff_threshold, mask, cv::CMP_GT);
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, cv::Mat::ones(3, 3, CV_8U));
    cv::dilate(mask, mask, cv::Mat::ones(5, 5, CV_8U));
    int count = cv::connectedComponentsWithStats(mask, labels, stats, centers);
    cv::Mat flow;
    std::vector<Blob> blobs;
    for (int label = 1; label < count; ++label) {
        double area = stats.at<int>(label, cv::CC_STAT_AREA) * gsd_small * gsd_small;
        if (area < params_.min_area_m2) {
            continue;
        }
        cv::Point2d center(centers.at<double>(label, 0), centers.at<double>(label, 1));
        if (epipole) {
            if (flow.empty()) {
                cv::calcOpticalFlowFarneback(warped, current, flow, 0.5, 3, 15,
                                             3, 5, 1.2, 0);
            }
            if (is_parallax(flow, labels, label, center, *epipole)) {
                continue;
            }
        }
        double radius = 0.5 * std::max(stats.at<int>(label, cv::CC_STAT_WIDTH),
                                        stats.at<int>(label, cv::CC_STAT_HEIGHT));
        blobs.push_back({center.x / scale, center.y / scale, radius / scale, area});
    }
    return blobs;
}

bool MotionDetector::is_parallax(const cv::Mat &flow, const cv::Mat &labels, int label,
                                 cv::Point2d center, cv::Point2d epipole) const {
    std::vector<float> horizontal, vertical;
    for (int row = 0; row < labels.rows; ++row) {
        for (int col = 0; col < labels.cols; ++col) {
            if (labels.at<int>(row, col) == label) {
                cv::Point2f value = flow.at<cv::Point2f>(row, col);
                horizontal.push_back(value.x);
                vertical.push_back(value.y);
            }
        }
    }
    cv::Point2d movement(median(std::move(horizontal)), median(std::move(vertical)));
    double magnitude = std::hypot(movement.x, movement.y);
    cv::Point2d outward = center - epipole;
    double outward_length = std::hypot(outward.x, outward.y);
    if (magnitude < params_.parallax_min_flow_px || outward_length < 1.0) {
        return false;
    }
    double cosine = movement.dot(outward) / (magnitude * outward_length);
    double threshold = std::cos(params_.parallax_max_angle_deg * CV_PI / 180.0);
    return cosine >= threshold;
}

std::vector<Blob> MotionDetector::persistent(const std::vector<Blob> &blobs,
                                              double gsd_m) const {
    if (params_.persist_frames <= 1) {
        return blobs;
    }
    double radius_px = params_.persist_radius_m / gsd_m;
    std::vector<Blob> confirmed;
    for (const auto &blob : blobs) {
        int seen = 0;
        for (const auto &frame : recent_) {
            for (const auto &other : frame) {
                if (std::hypot(blob.u - other.u, blob.v - other.v) <=
                    radius_px + other.radius_px) {
                    ++seen;
                    break;
                }
            }
        }
        if (seen >= params_.persist_frames) {
            confirmed.push_back(blob);
        }
    }
    return confirmed;
}

}
