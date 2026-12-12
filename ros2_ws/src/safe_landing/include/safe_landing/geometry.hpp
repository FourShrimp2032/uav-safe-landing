#pragma once

#include <optional>

#include <opencv2/core.hpp>

namespace safe_landing {

using Rotation = cv::Matx33d;
using Point3 = cv::Vec3d;

struct Intrinsics {
    double fx;
    double fy;
    double cx;
    double cy;
};

Rotation quat_to_rot(double x, double y, double z, double w);
cv::Vec4d yaw_to_quat(double yaw);
double rot_yaw(const Rotation &rotation);
Intrinsics intrinsics_from_fov(int width, int height, double hfov_rad);
Point3 beam_direction(double tilt_deg);
Point3 beam_hit(double range_m, const Rotation &rotation, const Point3 &position,
                const Point3 &offset_body, const Point3 &direction_body);

class Camera {
public:
    Camera(Intrinsics intrinsics, Point3 offset_body = Point3(0.0, 0.0, 0.0));

    std::optional<cv::Point2d> pixel_to_ground(double u, double v,
                                               const Rotation &rotation,
                                               const Point3 &position,
                                               double ground_z) const;
    std::optional<cv::Point2d> ground_to_pixel(double x, double y, double ground_z,
                                               const Rotation &rotation,
                                               const Point3 &position) const;
    double gsd(double agl) const;

private:
    Intrinsics intrinsics_;
    Point3 offset_body_;
};

}
