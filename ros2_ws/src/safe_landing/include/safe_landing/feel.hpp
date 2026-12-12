#pragma once

#include <optional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace safe_landing {

struct FeelParams {
    double check_radius_m = 1.3;
    double bump_radius_m = 1.0;
    int min_points = 80;
    int sectors = 8;
    int min_sectors = 7;
    double inner_radius_m = 0.3;
    double max_slope_deg = 10.0;
    double bump_threshold_m = 0.12;
    int min_bump_points = 3;
    int early_slope_points = 40;
    std::optional<double> takeoff_ground_z;
    double max_height_m = 1.0;
};

struct FeelResult {
    int n_points = 0;
    int sectors_covered = 0;
    double slope_deg = 0.0;
    int bump_points = 0;
    double max_residual_m = 0.0;
    double ground_z = 0.0;
    cv::Point2d uphill;
    bool complete = false;
    bool safe = false;
    bool unsafe = false;
    std::string reason = "collecting";
};

struct PlaneFit {
    cv::Vec3d coefficients;
    std::vector<double> residuals;
};

PlaneFit fit_plane(const std::vector<cv::Vec3d> &points, double threshold,
                   int iterations = 3);

class GroundFeel {
public:
    GroundFeel(cv::Point2d target, FeelParams params = {});

    bool add_point(double x, double y, double z);
    FeelResult evaluate() const;
    const std::vector<cv::Vec3d> &points() const;

private:
    cv::Point2d target_;
    FeelParams params_;
    std::vector<cv::Vec3d> points_;
};

}
