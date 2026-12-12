#include "safe_landing/feel.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>

namespace safe_landing {

namespace {

double median_height(const std::vector<cv::Vec3d> &points) {
    std::vector<double> heights;
    heights.reserve(points.size());
    for (const auto &point : points) {
        heights.push_back(point[2]);
    }
    size_t middle = heights.size() / 2;
    std::nth_element(heights.begin(), heights.begin() + middle, heights.end());
    double upper = heights[middle];
    if (heights.size() % 2 == 1) {
        return upper;
    }
    std::nth_element(heights.begin(), heights.begin() + middle - 1, heights.end());
    return (upper + heights[middle - 1]) / 2.0;
}

std::vector<double> residuals_for(const std::vector<cv::Vec3d> &points,
                                  const cv::Vec3d &coefficients) {
    std::vector<double> residuals;
    residuals.reserve(points.size());
    for (const auto &point : points) {
        double predicted = coefficients[0] * point[0] + coefficients[1] * point[1] +
                           coefficients[2];
        residuals.push_back(point[2] - predicted);
    }
    return residuals;
}

}

PlaneFit fit_plane(const std::vector<cv::Vec3d> &points, double threshold, int iterations) {
    if (points.empty()) {
        return {};
    }
    std::vector<bool> use(points.size(), true);
    cv::Vec3d coefficients(0.0, 0.0, median_height(points));
    for (int iteration = 0; iteration < iterations; ++iteration) {
        int count = static_cast<int>(std::count(use.begin(), use.end(), true));
        if (count < 3) {
            break;
        }
        cv::Mat design(count, 3, CV_64F);
        cv::Mat height(count, 1, CV_64F);
        int row = 0;
        for (size_t index = 0; index < points.size(); ++index) {
            if (!use[index]) {
                continue;
            }
            design.at<double>(row, 0) = points[index][0];
            design.at<double>(row, 1) = points[index][1];
            design.at<double>(row, 2) = 1.0;
            height.at<double>(row, 0) = points[index][2];
            ++row;
        }
        cv::Mat solution;
        if (!cv::solve(design, height, solution, cv::DECOMP_SVD)) {
            break;
        }
        coefficients = cv::Vec3d(solution.at<double>(0), solution.at<double>(1),
                                 solution.at<double>(2));
        std::vector<double> residuals = residuals_for(points, coefficients);
        std::vector<bool> next_use(points.size(), false);
        int next_count = 0;
        for (size_t index = 0; index < points.size(); ++index) {
            next_use[index] = std::abs(residuals[index]) <= threshold;
            if (next_use[index]) {
                ++next_count;
            }
        }
        if (next_count < 3 || next_use == use) {
            break;
        }
        use = std::move(next_use);
    }
    return {coefficients, residuals_for(points, coefficients)};
}

GroundFeel::GroundFeel(cv::Point2d target, FeelParams params)
    : target_(target), params_(params) {}

bool GroundFeel::add_point(double x, double y, double z) {
    if (std::hypot(x - target_.x, y - target_.y) > params_.check_radius_m) {
        return false;
    }
    points_.emplace_back(x, y, z);
    return true;
}

const std::vector<cv::Vec3d> &GroundFeel::points() const {
    return points_;
}

FeelResult GroundFeel::evaluate() const {
    FeelResult result;
    result.n_points = static_cast<int>(points_.size());
    result.ground_z = std::numeric_limits<double>::quiet_NaN();
    if (result.n_points < 3) {
        return result;
    }

    std::vector<bool> sectors(params_.sectors, false);
    for (const auto &point : points_) {
        double dx = point[0] - target_.x;
        double dy = point[1] - target_.y;
        if (std::hypot(dx, dy) >= params_.inner_radius_m) {
            double angle = (std::atan2(dy, dx) + CV_PI) / (2.0 * CV_PI);
            int sector = static_cast<int>(angle * params_.sectors);
            sector = std::clamp(sector, 0, params_.sectors - 1);
            sectors[sector] = true;
        }
    }
    result.sectors_covered = static_cast<int>(std::count(sectors.begin(), sectors.end(), true));

    PlaneFit plane = fit_plane(points_, params_.bump_threshold_m);
    double x_slope = plane.coefficients[0];
    double y_slope = plane.coefficients[1];
    result.uphill = cv::Point2d(x_slope, y_slope);
    result.slope_deg = std::atan(std::hypot(x_slope, y_slope)) * 180.0 / CV_PI;
    result.ground_z = x_slope * target_.x + y_slope * target_.y + plane.coefficients[2];
    for (size_t index = 0; index < points_.size(); ++index) {
        double distance = std::hypot(points_[index][0] - target_.x,
                                     points_[index][1] - target_.y);
        if (distance > params_.bump_radius_m) {
            continue;
        }
        double residual = std::abs(plane.residuals[index]);
        result.max_residual_m = std::max(result.max_residual_m, residual);
        if (residual > params_.bump_threshold_m) {
            ++result.bump_points;
        }
    }

    result.complete = result.n_points >= params_.min_points &&
                      result.sectors_covered >= params_.min_sectors;
    bool ready = result.complete ||
                 (result.n_points >= params_.early_slope_points &&
                  result.sectors_covered >= 4);
    std::ostringstream reason;
    if (ready && result.slope_deg > params_.max_slope_deg) {
        result.unsafe = true;
        reason << "slope " << std::fixed << std::setprecision(1) << result.slope_deg
               << " deg > " << std::setprecision(0) << params_.max_slope_deg;
    } else if (ready && result.bump_points >= params_.min_bump_points) {
        result.unsafe = true;
        reason << "bump: " << result.bump_points << " points off the ground by >"
               << std::fixed << std::setprecision(2) << params_.bump_threshold_m << " m";
    } else if (ready && params_.takeoff_ground_z.has_value() &&
               result.ground_z - *params_.takeoff_ground_z > params_.max_height_m) {
        result.unsafe = true;
        reason << "surface " << std::fixed << std::setprecision(1)
               << result.ground_z - *params_.takeoff_ground_z
               << " m above the takeoff ground (roof?) and no camera to check";
    } else if (!result.complete) {
        reason << "collecting (" << result.n_points << " pts, "
               << result.sectors_covered << "/" << params_.sectors << " sectors)";
    } else {
        reason << "ok";
    }
    result.safe = result.complete && !result.unsafe;
    result.reason = reason.str();
    return result;
}

}
