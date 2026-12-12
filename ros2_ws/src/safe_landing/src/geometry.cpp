#include "safe_landing/geometry.hpp"

#include <cmath>

namespace safe_landing {

namespace {

const Rotation kBodyOptical(0.0, -1.0, 0.0,
                            -1.0, 0.0, 0.0,
                            0.0, 0.0, -1.0);

}

Rotation quat_to_rot(double x, double y, double z, double w) {
    double norm = std::sqrt(x * x + y * y + z * z + w * w);
    if (norm == 0.0) {
        norm = 1.0;
    }
    x /= norm;
    y /= norm;
    z /= norm;
    w /= norm;
    return Rotation(
        1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w),
        2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w),
        2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y));
}

cv::Vec4d yaw_to_quat(double yaw) {
    return cv::Vec4d(0.0, 0.0, std::sin(yaw / 2.0), std::cos(yaw / 2.0));
}

double rot_yaw(const Rotation &rotation) {
    return std::atan2(rotation(1, 0), rotation(0, 0));
}

Intrinsics intrinsics_from_fov(int width, int height, double hfov_rad) {
    double focal = (width / 2.0) / std::tan(hfov_rad / 2.0);
    return {focal, focal, width / 2.0, height / 2.0};
}

Point3 beam_direction(double tilt_deg) {
    double tilt = tilt_deg * CV_PI / 180.0;
    return Point3(std::sin(tilt), 0.0, -std::cos(tilt));
}

Point3 beam_hit(double range_m, const Rotation &rotation, const Point3 &position,
                const Point3 &offset_body, const Point3 &direction_body) {
    return position + rotation * (offset_body + range_m * direction_body);
}

Camera::Camera(Intrinsics intrinsics, Point3 offset_body)
    : intrinsics_(intrinsics), offset_body_(offset_body) {}

std::optional<cv::Point2d> Camera::pixel_to_ground(double u, double v,
                                                    const Rotation &rotation,
                                                    const Point3 &position,
                                                    double ground_z) const {
    Point3 ray_optical((u - intrinsics_.cx) / intrinsics_.fx,
                       (v - intrinsics_.cy) / intrinsics_.fy, 1.0);
    Point3 ray_world = rotation * (kBodyOptical * ray_optical);
    if (ray_world[2] > -1e-6) {
        return std::nullopt;
    }
    Point3 origin = position + rotation * offset_body_;
    double distance = (ground_z - origin[2]) / ray_world[2];
    if (distance <= 0.0) {
        return std::nullopt;
    }
    Point3 hit = origin + distance * ray_world;
    return cv::Point2d(hit[0], hit[1]);
}

std::optional<cv::Point2d> Camera::ground_to_pixel(double x, double y, double ground_z,
                                                    const Rotation &rotation,
                                                    const Point3 &position) const {
    Point3 origin = position + rotation * offset_body_;
    Point3 optical = kBodyOptical.t() * (rotation.t() *
                                        (Point3(x, y, ground_z) - origin));
    if (optical[2] <= 1e-6) {
        return std::nullopt;
    }
    return cv::Point2d(intrinsics_.fx * optical[0] / optical[2] + intrinsics_.cx,
                       intrinsics_.fy * optical[1] / optical[2] + intrinsics_.cy);
}

double Camera::gsd(double agl) const {
    return agl / intrinsics_.fx;
}

}
