#include <cmath>
#include <iostream>
#include <string>
#include <vector>

#include <opencv2/imgproc.hpp>

#include "safe_landing/feel.hpp"
#include "safe_landing/geometry.hpp"
#include "safe_landing/look.hpp"
#include "safe_landing/motion.hpp"

namespace {

constexpr double pi = 3.141592653589793;
int failures = 0;

void check(bool condition, const std::string &name) {
    if (!condition) {
        std::cerr << "FAIL: " << name << '\n';
        ++failures;
    }
}

void test_geometry() {
    using namespace safe_landing;
    Camera camera(intrinsics_from_fov(960, 540, 66.0 * pi / 180.0));
    Point3 position(3.0, 4.0, 15.0);
    auto center = camera.pixel_to_ground(480.0, 270.0, Rotation::eye(), position, 0.0);
    check(center && std::abs(center->x - 3.0) < 1e-9 &&
          std::abs(center->y - 4.0) < 1e-9, "camera center");
    cv::Vec4d quaternion = yaw_to_quat(0.7);
    Rotation rotation = quat_to_rot(quaternion[0], quaternion[1],
                                   quaternion[2], quaternion[3]);
    for (const cv::Point2d pixel : {cv::Point2d(100, 50), cv::Point2d(480, 270),
                                    cv::Point2d(900, 500)}) {
        auto ground = camera.pixel_to_ground(pixel.x, pixel.y, rotation, position, 0.5);
        if (!ground) {
            check(false, "camera projection");
            continue;
        }
        auto back = camera.ground_to_pixel(ground->x, ground->y, 0.5,
                                           rotation, position);
        check(back && cv::norm(*back - pixel) < 1e-6, "camera round trip");
    }
    check(std::abs(rot_yaw(rotation) - 0.7) < 1e-9, "yaw round trip");
    Point3 direction = beam_direction(15.0);
    Point3 hit = beam_hit(3.0 / std::cos(15.0 * pi / 180.0), Rotation::eye(),
                          Point3(0.0, 0.0, 3.0), Point3(0.0, 0.0, 0.0), direction);
    check(std::abs(hit[2]) < 1e-9 &&
          std::abs(hit[0] - 3.0 * std::tan(15.0 * pi / 180.0)) < 1e-9,
          "tilted range beam");
}

void add_flat_points(safe_landing::GroundFeel &feel, double height) {
    for (int index = 0; index < 400; ++index) {
        double angle = index * 2.399963229728653;
        double radius = 0.35 + 0.9 * std::sqrt((index % 101) / 100.0);
        double noise = 0.005 * std::sin(index * 19.0);
        feel.add_point(radius * std::cos(angle), radius * std::sin(angle),
                       height + noise);
    }
}

void test_feel() {
    using namespace safe_landing;
    GroundFeel flat(cv::Point2d(0.0, 0.0));
    add_flat_points(flat, 0.0);
    FeelResult flat_result = flat.evaluate();
    check(flat_result.complete && flat_result.safe &&
          flat_result.sectors_covered == 8, "flat ground safe: " + flat_result.reason);

    GroundFeel slope(cv::Point2d(0.0, 0.0));
    for (int index = 0; index < 300; ++index) {
        double angle = index * 2.399963229728653;
        double radius = 0.4 + 0.9 * (index % 50) / 50.0;
        double x = radius * std::cos(angle);
        double y = radius * std::sin(angle);
        slope.add_point(x, y, std::tan(20.0 * pi / 180.0) * x);
    }
    FeelResult slope_result = slope.evaluate();
    check(slope_result.unsafe && slope_result.reason.rfind("slope", 0) == 0 &&
          slope_result.uphill.x > 0.3, "slope rejected: " + slope_result.reason);

    FeelParams params;
    params.takeoff_ground_z = 0.0;
    GroundFeel roof(cv::Point2d(0.0, 0.0), params);
    add_flat_points(roof, 5.0);
    FeelResult roof_result = roof.evaluate();
    check(roof_result.unsafe && roof_result.reason.find("roof") != std::string::npos,
          "blind roof rejected: " + roof_result.reason);

    GroundFeel bump(cv::Point2d(0.0, 0.0));
    add_flat_points(bump, 0.0);
    for (int index = 0; index < 5; ++index) {
        bump.add_point(0.2 + index * 0.02, 0.1, 0.4);
    }
    FeelResult bump_result = bump.evaluate();
    check(bump_result.unsafe && bump_result.reason.rfind("bump", 0) == 0,
          "bump rejected: " + bump_result.reason);

    std::vector<cv::Vec3d> plane_points;
    for (int index = 0; index < 200; ++index) {
        double x = (index % 20) / 10.0 - 1.0;
        double y = (index / 20) / 5.0 - 1.0;
        plane_points.emplace_back(x, y, 0.1 * x + 0.005 * std::sin(index));
    }
    plane_points[0][2] += 1.0;
    PlaneFit plane = fit_plane(plane_points, 0.12);
    check(std::abs(plane.coefficients[0] - 0.1) < 0.01 &&
          std::abs(plane.residuals[0]) > 0.9, "plane fit ignores outlier");
}

void test_look() {
    using namespace safe_landing;
    cv::Mat grass(540, 960, CV_8UC3, cv::Scalar(48, 110, 65));
    LookResult open = find_spots(grass, 0.0202);
    check(!open.candidates.empty(), "grass candidate exists");
    if (!open.candidates.empty()) {
        check(open.candidates[0].distance_m < 0.3, "grass center chosen");
    }
    LookResult blocked = find_spots(grass, 0.0202, std::nullopt,
                                     {{480.0, 270.0, 2.0 / 0.0202}});
    check(!blocked.candidates.empty(), "blocked alternative exists");
    if (!blocked.candidates.empty()) {
        check(blocked.candidates[0].distance_m > 2.0, "blocked center skipped");
    }
    cv::rectangle(grass, cv::Rect(400, 300, 11, 11),
                  cv::Scalar(48, 84, 120), cv::FILLED);
    LookResult soil = find_spots(grass, 0.0193);
    int row = 305 / soil.cell_px;
    int col = 405 / soil.cell_px;
    bool bad = false;
    for (int nearby_row = row - 1; nearby_row <= row + 1; ++nearby_row) {
        for (int nearby_col = col - 1; nearby_col <= col + 1; ++nearby_col) {
            bad = bad || soil.cell_bad(nearby_row, nearby_col) != 0;
        }
    }
    check(bad, "small soil patch blocked");
}

void test_motion() {
    safe_landing::MotionDetector detector;
    cv::Mat grass(540, 960, CV_8UC3, cv::Scalar(48, 110, 65));
    cv::RNG random(42);
    for (int index = 0; index < 2500; ++index) {
        cv::Point point(random.uniform(0, grass.cols), random.uniform(0, grass.rows));
        int shade = random.uniform(95, 125);
        cv::circle(grass, point, random.uniform(1, 4),
                   cv::Scalar(48, shade, 65), cv::FILLED);
    }
    check(detector.update(grass, 0.0202).empty(), "first frame has no motion");
    detector.reset();
    check(!detector.reliable(), "motion reset");
    bool found_person = false;
    for (int index = 0; index < 6; ++index) {
        cv::Mat frame = grass.clone();
        cv::ellipse(frame, cv::Point(280 + index * 20, 270), cv::Size(14, 22),
                    0.0, 0.0, 360.0, cv::Scalar(0, 0, 0), cv::FILLED);
        cv::Mat transform = cv::Mat::eye(2, 3, CV_64F);
        transform.at<double>(0, 2) += index * 3.0;
        transform.at<double>(1, 2) -= index * 2.0;
        cv::Mat shifted;
        cv::warpAffine(frame, shifted, transform, frame.size());
        if (!detector.update(shifted, 0.0202).empty()) {
            found_person = true;
        }
    }
    check(detector.reliable(), "motion tracking reliable");
    check(found_person, "walking person detected");

    safe_landing::MotionDetector static_detector;
    bool false_motion = false;
    for (int index = 0; index < 6; ++index) {
        cv::Mat transform = cv::Mat::eye(2, 3, CV_64F);
        transform.at<double>(0, 2) = index * 4.0;
        transform.at<double>(1, 2) = index * 3.0;
        cv::Mat shifted;
        cv::warpAffine(grass, shifted, transform, grass.size());
        false_motion = false_motion || !static_detector.update(shifted, 0.0202).empty();
    }
    check(static_detector.reliable(), "static scene tracking reliable");
    check(!false_motion, "static scene has no moving objects");
}

}

int main() {
    test_geometry();
    test_feel();
    test_look();
    test_motion();
    if (failures == 0) {
        std::cout << "All algorithm tests passed\n";
    }
    return failures == 0 ? 0 : 1;
}
