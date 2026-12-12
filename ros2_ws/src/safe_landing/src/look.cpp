#include "safe_landing/look.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <string>

#include <opencv2/imgproc.hpp>
#if __has_include(<opencv2/geometry/2d.hpp>)
#include <opencv2/geometry/2d.hpp>
#endif

namespace safe_landing {

namespace {

bool higher_score(const Candidate &left, const Candidate &right) {
    return left.score > right.score;
}

}

double LookResult::clearance_at(double u, double v) const {
    if (cell_px <= 0 || clearance_m.empty()) {
        return 0.0;
    }
    int row = static_cast<int>(std::floor(v / cell_px));
    int col = static_cast<int>(std::floor(u / cell_px));
    if (row < 0 || col < 0 || row >= clearance_m.rows || col >= clearance_m.cols) {
        return 0.0;
    }
    return clearance_m(row, col);
}

cv::Mat1b bad_pixel_mask(const cv::Mat &bgr, double gsd_m, const LookParams &params) {
    if (bgr.empty() || gsd_m <= 0.0) {
        return {};
    }
    cv::Mat hsv;
    cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);
    std::vector<cv::Mat> hsv_channels;
    cv::split(hsv, hsv_channels);
    cv::Mat1b colour_ok(bgr.rows, bgr.cols);
    for (int row = 0; row < bgr.rows; ++row) {
        for (int col = 0; col < bgr.cols; ++col) {
            int hue = hsv_channels[0].at<unsigned char>(row, col);
            int saturation = hsv_channels[1].at<unsigned char>(row, col);
            int value = hsv_channels[2].at<unsigned char>(row, col);
            bool green = hue >= params.green_hue.x && hue <= params.green_hue.y;
            bool brown = hue >= params.brown_hue.x && hue <= params.brown_hue.y;
            bool accepted = (green || brown) && saturation >= params.min_saturation &&
                            value >= params.min_value;
            colour_ok(row, col) = accepted ? 255 : 0;
        }
    }

    double sigma_px = std::max(0.8, params.texture_sigma_m / gsd_m);
    cv::Mat gray, gray_float, blurred, x_gradient, y_gradient, magnitude;
    cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
    gray.convertTo(gray_float, CV_32F);
    cv::GaussianBlur(gray_float, blurred, cv::Size(), sigma_px);
    cv::Sobel(blurred, x_gradient, CV_32F, 1, 0, 3, 1.0 / 8.0);
    cv::Sobel(blurred, y_gradient, CV_32F, 0, 1, 3, 1.0 / 8.0);
    cv::magnitude(x_gradient, y_gradient, magnitude);
    cv::Mat1b busy;
    cv::compare(magnitude, params.edge_threshold, busy, cv::CMP_GT);

    cv::Mat lab;
    cv::cvtColor(bgr, lab, cv::COLOR_BGR2Lab);
    std::vector<cv::Mat> lab_channels;
    cv::split(lab, lab_channels);
    cv::Mat1f colour_gradient = cv::Mat1f::zeros(bgr.rows, bgr.cols);
    for (int channel = 1; channel <= 2; ++channel) {
        cv::Mat channel_float;
        lab_channels[channel].convertTo(channel_float, CV_32F);
        cv::GaussianBlur(channel_float, blurred, cv::Size(), sigma_px);
        cv::Sobel(blurred, x_gradient, CV_32F, 1, 0, 3, 1.0 / 8.0);
        cv::Sobel(blurred, y_gradient, CV_32F, 0, 1, 3, 1.0 / 8.0);
        colour_gradient += x_gradient.mul(x_gradient) + y_gradient.mul(y_gradient);
    }
    cv::sqrt(colour_gradient, colour_gradient);
    cv::Mat1b colour_busy;
    cv::compare(colour_gradient, params.colour_edge_threshold, colour_busy, cv::CMP_GT);
    cv::bitwise_or(busy, colour_busy, busy);
    cv::Mat1b bad;
    cv::bitwise_not(colour_ok, bad);
    cv::bitwise_or(bad, busy, bad);
    return bad;
}

LookResult find_spots(const cv::Mat &bgr, double gsd_m,
                      std::optional<cv::Point2d> center_uv,
                      const std::vector<BlockedCircle> &blocked_uv,
                      const LookParams &params,
                      const std::vector<BlockedSide> &blocked_sides) {
    LookResult result;
    if (bgr.empty() || gsd_m <= 0.0) {
        return result;
    }
    result.cell_px = std::max(4, static_cast<int>(std::round(params.cell_m / gsd_m)));
    int rows = bgr.rows / result.cell_px;
    int cols = bgr.cols / result.cell_px;
    result.cell_bad = cv::Mat1b::ones(std::max(rows, 1), std::max(cols, 1)) * 255;
    result.clearance_m = cv::Mat1f::zeros(std::max(rows, 1), std::max(cols, 1));
    if (rows < 3 || cols < 3) {
        return result;
    }

    cv::Rect crop(0, 0, cols * result.cell_px, rows * result.cell_px);
    LookParams::Ground ground = choose_ground(bgr(crop), params);
    bool bare = ground == LookParams::Ground::Bare;
    cv::Mat1b bad_pixels = bare ? bare_hazard_mask(bgr(crop), gsd_m, params, &result.ground)
                                : bad_pixel_mask(bgr(crop), gsd_m, params);
    result.ground.used = ground;
    for (int row = 0; row < rows; ++row) {
        for (int col = 0; col < cols; ++col) {
            cv::Rect cell(col * result.cell_px, row * result.cell_px,
                          result.cell_px, result.cell_px);
            double fraction = static_cast<double>(cv::countNonZero(bad_pixels(cell))) /
                              cell.area();
            // Bare: every pixel left in the mask belongs to an object big enough
            // to matter, so any of it makes the cell bad.
            bool cell_is_bad = bare ? fraction > 0.0 : fraction > params.bad_cell_fraction;
            result.cell_bad(row, col) = cell_is_bad ? 255 : 0;
            double u = (col + 0.5) * result.cell_px;
            double v = (row + 0.5) * result.cell_px;
            for (const auto &blocked : blocked_uv) {
                double dx = u - blocked.u;
                double dy = v - blocked.v;
                if (dx * dx + dy * dy <= blocked.radius_px * blocked.radius_px) {
                    result.cell_bad(row, col) = 255;
                }
            }
            for (const auto &side : blocked_sides) {
                if ((u - side.u) * side.du + (v - side.v) * side.dv > 0.0) {
                    result.cell_bad(row, col) = 255;
                }
            }
        }
    }

    cv::Mat1b good = cv::Mat1b::zeros(rows + 2, cols + 2);
    for (int row = 0; row < rows; ++row) {
        for (int col = 0; col < cols; ++col) {
            good(row + 1, col + 1) = result.cell_bad(row, col) ? 0 : 1;
        }
    }
    cv::Mat distance;
    cv::distanceTransform(good, distance, cv::DIST_L2, 5);
    cv::Point2d center = center_uv.value_or(cv::Point2d(bgr.cols / 2.0, bgr.rows / 2.0));
    std::vector<Candidate> eligible;
    for (int row = 0; row < rows; ++row) {
        for (int col = 0; col < cols; ++col) {
            double clearance = std::max(distance.at<float>(row + 1, col + 1) - 0.5f,
                                        0.0f) * params.cell_m;
            result.clearance_m(row, col) = static_cast<float>(clearance);
            if (clearance < params.required_radius_m) {
                continue;
            }
            double u = (col + 0.5) * result.cell_px;
            double v = (row + 0.5) * result.cell_px;
            double mission_distance = std::hypot(u - center.x, v - center.y) * gsd_m;
            double score = std::min(clearance, params.clearance_credit_m) -
                           params.distance_weight * mission_distance;
            eligible.push_back({u, v, clearance, mission_distance, score});
        }
    }
    std::stable_sort(eligible.begin(), eligible.end(), higher_score);
    for (const auto &candidate : eligible) {
        bool separated = true;
        for (const auto &picked : result.candidates) {
            if (std::hypot(candidate.u - picked.u, candidate.v - picked.v) * gsd_m <
                params.min_separation_m) {
                separated = false;
                break;
            }
        }
        if (separated) {
            result.candidates.push_back(candidate);
        }
        if (static_cast<int>(result.candidates.size()) >= params.max_candidates) {
            break;
        }
    }
    return result;
}

cv::Mat draw_debug(const cv::Mat &bgr, const LookResult &result,
                   std::optional<cv::Point2d> target_uv,
                   const std::vector<BlockedCircle> &moving) {
    cv::Mat output = bgr.clone();
    if (output.empty()) {
        return output;
    }
    cv::Mat tint = cv::Mat::zeros(output.size(), output.type());
    for (int row = 0; row < result.cell_bad.rows; ++row) {
        for (int col = 0; col < result.cell_bad.cols; ++col) {
            if (result.cell_bad(row, col)) {
                cv::Rect cell(col * result.cell_px, row * result.cell_px,
                              result.cell_px, result.cell_px);
                tint(cell).setTo(cv::Scalar(0, 0, 255));
            }
        }
    }
    cv::addWeighted(output, 1.0, tint, 0.45, 0.0, output);
    for (size_t index = 0; index < result.candidates.size(); ++index) {
        const Candidate &candidate = result.candidates[index];
        cv::Point point(static_cast<int>(candidate.u), static_cast<int>(candidate.v));
        cv::circle(output, point, 10, cv::Scalar(0, 255, 255), 2);
        cv::putText(output, std::to_string(index + 1), point + cv::Point(12, 0),
                    cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 255), 2);
    }
    if (target_uv) {
        cv::Point point(static_cast<int>(target_uv->x), static_cast<int>(target_uv->y));
        cv::drawMarker(output, point, cv::Scalar(255, 255, 0), cv::MARKER_CROSS, 30, 2);
    }
    for (const auto &blob : moving) {
        cv::circle(output, cv::Point(static_cast<int>(blob.u), static_cast<int>(blob.v)),
                   static_cast<int>(std::max(blob.radius_px, 8.0)),
                   cv::Scalar(255, 0, 255), 2);
    }
    return output;
}

}
