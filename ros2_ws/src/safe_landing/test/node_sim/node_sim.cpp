// Closed-loop simulation of the real landing node (src/landing_node.cpp, compiled as is)
// against a simulated ArduCopter, ultrasonic rangefinder, OV5647 camera over the test-hall
// floor, ground station, radio and pilot. No ROS: fake_ros/ stands in for rclcpp and the
// messages, with simulated time.
//
// Every scenario checks the same safety rules on every 10 ms tick:
//   - it never touches the ceiling, and never falls (disarmed in the air);
//   - once the node has taken over (link loss, or the pilot's GUIDED hand-over) the drone
//     never climbs above the height it was at, apart from the momentum it already had;
//   - the node never sends a setpoint above that height;
//   - no RTL indoors (allow_rtl false) and none after a link loss;
//   - after a link loss: the buzzer goes on, the pilot cannot keep a pilot mode, the drone
//     brakes in LOITER before it searches, it ends on the ground and disarmed, and the
//     buzzer goes off;
//   - a spot the node chose itself is clear of every object on the floor, and the last part
//     of the descent onto it is straight down;
//   - no trip without a real link loss.
//
//   node_sim                 run every scenario
//   node_sim -k rangefinder  only scenarios whose name contains "rangefinder"
//   node_sim -v -k name      print the node's log for those
//   node_sim --fuzz 200      also 200 random scenarios (seeded, repeatable)
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <random>
#include <set>

#include <unistd.h>

#include <opencv2/imgcodecs.hpp>

#define main landing_node_main
#include "../../src/landing_node.cpp"
#undef main

#ifndef SAFE_LANDING_TEST_DATA
#define SAFE_LANDING_TEST_DATA "test/data"
#endif
#ifndef SAFE_LANDING_CONFIG
#define SAFE_LANDING_CONFIG "config"
#endif

namespace sim {

using safe_landing::Camera;
using safe_landing::Point3;
using safe_landing::Rotation;

// ------------------------------------------------------------------ configuration

std::string strip(const std::string &text) {
    size_t a = text.find_first_not_of(" \t\r");
    if (a == std::string::npos) return "";
    size_t b = text.find_last_not_of(" \t\r");
    return text.substr(a, b - a + 1);
}

// The flat "key: value  # comment" YAML of config/*.yaml.
void load_yaml(const std::string &path, std::map<std::string, std::string> &out) {
    std::ifstream file(path);
    if (!file) {
        throw std::runtime_error("cannot read " + path);
    }
    std::string line;
    while (std::getline(file, line)) {
        bool quoted = false;
        size_t cut = std::string::npos;
        for (size_t i = 0; i < line.size(); ++i) {
            if (line[i] == '"' || line[i] == '\'') quoted = !quoted;
            if (line[i] == '#' && !quoted) { cut = i; break; }
        }
        if (cut != std::string::npos) line = line.substr(0, cut);
        size_t colon = line.find(':');
        if (colon == std::string::npos) continue;
        std::string key = strip(line.substr(0, colon));
        std::string value = strip(line.substr(colon + 1));
        if (value.empty() || key == "ros__parameters") continue;
        out[key] = value;
    }
}

// ------------------------------------------------------------------ the floor

struct Obstacle {
    double x, y, radius;
    std::string kind;
};

struct Floor {
    cv::Mat image;
    double res = 0.005;    // m per pixel
    double x0 = -8.0;      // world x of column 0
    double y0 = 8.0;       // world y of row 0 (north up)
    std::vector<Obstacle> obstacles;
    cv::Point2d px(double x, double y) const { return {(x - x0) / res, (y0 - y) / res}; }
};

Floor plain_floor(double size_m = 24.0) {
    static cv::Mat tile_src = cv::imread(std::string(SAFE_LANDING_TEST_DATA) + "/site_floor_tile.jpg");
    if (tile_src.empty()) {
        throw std::runtime_error("missing test/data/site_floor_tile.jpg");
    }
    Floor floor;
    floor.x0 = -size_m / 2;
    floor.y0 = size_m / 2;
    cv::Mat tile;
    cv::resize(tile_src, tile, cv::Size(), 0.004 / floor.res, 0.004 / floor.res, cv::INTER_AREA);
    cv::Mat flip_x, flip_y, flip_xy;
    cv::flip(tile, flip_x, 1);
    cv::flip(tile, flip_y, 0);
    cv::flip(tile, flip_xy, -1);
    int n = static_cast<int>(std::ceil(size_m / floor.res));
    floor.image = cv::Mat(n, n, CV_8UC3);
    for (int r = 0; r < n; r += tile.rows) {
        for (int c = 0; c < n; c += tile.cols) {
            bool fx = (c / tile.cols) % 2, fy = (r / tile.rows) % 2;
            const cv::Mat &t = fx ? (fy ? flip_xy : flip_x) : (fy ? flip_y : tile);
            cv::Rect dst(c, r, std::min(tile.cols, n - c), std::min(tile.rows, n - r));
            t(cv::Rect(0, 0, dst.width, dst.height)).copyTo(floor.image(dst));
        }
    }
    return floor;
}

// A rock as test_look_bare.cpp draws it (shaded sphere, light from the upper left, soft
// shadow to the lower right): what the bare-ground model was tuned and tested on.
void add_rock(Floor &f, double x, double y, double diameter, bool dark = true) {
    cv::Mat &img = f.image;
    cv::Point2d c = f.px(x, y);
    double r = diameter / 2.0 / f.res;
    cv::Vec3d body = dark ? cv::Vec3d(48, 50, 55) : cv::Vec3d(150, 152, 158);
    double sx = c.x + 0.45 * r, sy = c.y + 0.45 * r;
    for (int yy = static_cast<int>(sy - 1.6 * r); yy <= sy + 1.6 * r; ++yy) {
        for (int xx = static_cast<int>(sx - 1.6 * r); xx <= sx + 1.6 * r; ++xx) {
            if (xx < 0 || yy < 0 || xx >= img.cols || yy >= img.rows) continue;
            double d = std::hypot(xx - sx, yy - sy) / (1.15 * r);
            if (d > 1.3) continue;
            double k = d < 1.0 ? 0.5 : 0.5 + 0.5 * (d - 1.0) / 0.3;
            cv::Vec3b &px = img.at<cv::Vec3b>(yy, xx);
            for (int ch = 0; ch < 3; ++ch) px[ch] = cv::saturate_cast<uchar>(px[ch] * k);
        }
    }
    const cv::Vec3d light = cv::normalize(cv::Vec3d(-0.5, -0.5, 0.7));
    for (int yy = static_cast<int>(c.y - r); yy <= c.y + r; ++yy) {
        for (int xx = static_cast<int>(c.x - r); xx <= c.x + r; ++xx) {
            if (xx < 0 || yy < 0 || xx >= img.cols || yy >= img.rows) continue;
            double dx = (xx - c.x) / r, dy = (yy - c.y) / r, rr = dx * dx + dy * dy;
            if (rr > 1.0) continue;
            cv::Vec3d n(dx, dy, std::sqrt(1.0 - rr));
            double shade = 0.35 + 0.95 * std::max(0.0, n.dot(light));
            cv::Vec3b &px = img.at<cv::Vec3b>(yy, xx);
            for (int ch = 0; ch < 3; ++ch) px[ch] = cv::saturate_cast<uchar>(body[ch] * shade);
        }
    }
    f.obstacles.push_back({x, y, diameter / 2, "rock"});
}

void add_pool(Floor &f, double x, double y, double diameter) {
    cv::Point2d c = f.px(x, y);
    double r = diameter / 2 / f.res;
    cv::circle(f.image, c, static_cast<int>(r), cv::Scalar(225, 225, 230), -1, cv::LINE_AA);
    cv::circle(f.image, c, static_cast<int>(r - 0.15 / f.res), cv::Scalar(200, 150, 70), -1,
               cv::LINE_AA);
    f.obstacles.push_back({x, y, diameter / 2, "pool"});
}

void add_cable(Floor &f, double x1, double y1, double x2, double y2, cv::Scalar colour) {
    cv::line(f.image, f.px(x1, y1), f.px(x2, y2), colour,
             std::max(2, static_cast<int>(0.015 / f.res)), cv::LINE_AA);
    double length = std::hypot(x2 - x1, y2 - y1);
    int pieces = std::max(1, static_cast<int>(length / 0.1));
    for (int i = 0; i <= pieces; ++i) {
        double t = static_cast<double>(i) / pieces;
        f.obstacles.push_back({x1 + t * (x2 - x1), y1 + t * (y2 - y1), 0.01, "cable"});
    }
}

void add_box(Floor &f, double x, double y, double w, double h) {
    cv::rectangle(f.image, f.px(x - w / 2, y + h / 2), f.px(x + w / 2, y - h / 2),
                  cv::Scalar(70, 120, 170), -1);
    f.obstacles.push_back({x, y, std::hypot(w, h) / 2, "box"});
}

// Clutter everywhere: no 1.5 m wide clear circle anywhere near the middle.
void add_clutter(Floor &f, unsigned seed, double spacing) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> jitter(-0.15, 0.15);
    for (double x = -6; x <= 6; x += spacing) {
        for (double y = -6; y <= 6; y += spacing) {
            add_box(f, x + jitter(rng), y + jitter(rng), 0.35, 0.25);
        }
    }
}

// What the downward camera sees from (x, y, z) at this yaw, level: the floor image warped
// through the node's own camera model.
cv::Mat render(const Floor &floor, const Camera &camera, int w, int h, double x, double y,
               double z, double yaw, std::mt19937 *rng = nullptr) {
    Rotation rotation = safe_landing::quat_to_rot(0, 0, std::sin(yaw / 2), std::cos(yaw / 2));
    Point3 position(x, y, z);
    std::vector<cv::Point2f> image_pts = {{0, 0}, {float(w - 1), 0}, {float(w - 1), float(h - 1)},
                                          {0, float(h - 1)}};
    std::vector<cv::Point2f> floor_pts;
    for (auto &q : image_pts) {
        auto g = camera.pixel_to_ground(q.x, q.y, rotation, position, 0.0);
        if (!g) return cv::Mat();
        cv::Point2d px = floor.px(g->x, g->y);
        floor_pts.emplace_back(static_cast<float>(px.x), static_cast<float>(px.y));
    }
    cv::Mat homography = cv::getPerspectiveTransform(image_pts, floor_pts);
    cv::Mat frame;
    cv::warpPerspective(floor.image, frame, homography, cv::Size(w, h),
                        cv::INTER_AREA | cv::WARP_INVERSE_MAP, cv::BORDER_CONSTANT,
                        cv::Scalar(30, 30, 30));   // beyond the floor: dark, like a wall
    cv::Mat noise(frame.size(), CV_16SC3);
    cv::randn(noise, 0, 2);
    (void)rng;
    frame.convertTo(frame, CV_16SC3);
    frame += noise;
    frame.convertTo(frame, CV_8UC3);
    return frame;
}

// ------------------------------------------------------------------ the flight controller

enum class RangeFault { None, Dead, DeadAfterLoss, StuckShort, StuckLong, Infinite, Spikes, Bias, Blind };

struct Settings {
    std::string name;
    unsigned seed = 1;
    // flight before the event
    double start_alt = 3.0;
    std::string pilot_mode = "LOITER";
    cv::Vec2d cruise{0, 0};         // m/s the pilot flies at when the event happens
    double climb_at_event = 0.0;    // m/s the pilot is climbing at when the event happens
    double event_t = 25.0;
    enum class Event { RcLoss, GcsLoss, GcsLossUnseen, BothLoss, PilotGuided, None,
                       RcLossDisarmed, ClearedTextOnly } event = Event::RcLoss;
    double restore_after = -1.0;    // the link comes back this long after the event
    std::vector<std::string> fight; // after the restore, the pilot flips to these modes
    // environment
    double ceiling = 6.0;
    std::string floor = "plain";    // plain, pool, rocks, cables, clutter, mixed
    double wind = 0.0;              // m/s^2 of steady push, east
    // sensors
    RangeFault range_fault = RangeFault::None;
    double range_fault_value = 0.0;
    bool camera_dead = false;
    bool camera_dies_at_event = false;
    bool position_ok = true;
    double ekf_lost_after = -1.0;   // the position estimate goes this long after the event
    double ekf_drift_z = 0.0;       // m/s, after the event
    double mode_latency = 0.08;
    double set_mode_down_for = 0.0; // MAVROS set_mode unavailable this long from the event
    bool node_starts_late = false;  // the node (re)starts while the drone is in the air
    bool pi_sees_gcs = true;
    double battery_failsafe_after = -1.0;   // the flight controller's battery failsafe (LAND)
    double cpu_factor = 0.0;                // > 0: the node's thread is this much slower than here
    std::map<std::string, std::string> params;
    double t_end = 200.0;
    // expectations
    bool expect_trip = true;
    bool expect_landing = true;
};

struct Fcu {
    // truth
    cv::Vec3d p{0, 0, 0.10}, v{0, 0, 0};
    double yaw = 0.3;
    bool armed = false;
    std::string mode = "STABILIZE";
    bool on_ground = true;
    double ground_since = 0.0;
    static constexpr double kGear = 0.10;   // body origin above the floor when landed
    // links and failsafes (FS_THR_ENABLE 3, FS_GCS_ENABLE 5, FS_GCS_TIMEOUT 40, FS_OPTIONS 12)
    bool rc = true, gcs = true;
    bool rc_failsafe = false, gcs_failsafe = false;
    bool gcs_seen = false;
    double gcs_last = -1e9;
    double gcs_timeout = 40.0;
    int fs_options = 12;
    // pilot sticks (only while the radio works)
    cv::Vec3d sticks{0, 0, 0};
    // controllers
    std::optional<cv::Vec3d> hold;
    std::optional<cv::Vec3d> guided_target;
    double guided_yaw = 0.0;
    double mode_since = 0.0;
    cv::Vec3d land_xy{0, 0, 0};
    bool position_ok = true;
    double wind = 0.0;
    double ekf_drift_z = 0.0;
    double ekf_offset_z = 0.0;
    double rtl_alt = 15.0;
    std::vector<std::pair<double, std::string>> pending;   // (time, mode) from the Pi
    std::vector<std::pair<double, std::string>> mode_log;  // (time, mode)
    std::vector<std::string> texts_out;                    // STATUSTEXT to send
    std::string crash;
    // GUIDED_NOGPS: the last attitude target (FLU roll/pitch, ENU yaw) and thrust (climb rate)
    double att_roll = 0.0, att_pitch = 0.0, att_yaw = 0.0, att_thrust = 0.5, att_time = -1e9;
    double tilt_roll = 0.0, tilt_pitch = 0.0;   // what the frame is doing now (for the IMU)

    bool position_mode(const std::string &m) const {
        return m == "LOITER" || m == "GUIDED" || m == "RTL" || m == "POSHOLD";
    }

    bool set_mode(const std::string &m, double now, const char *who) {
        if (position_mode(m) && !position_ok) {
            return false;   // ArduPilot refuses: no position estimate
        }
        if (m == mode) return true;
        mode = m;
        mode_since = now;
        hold.reset();
        guided_target.reset();
        land_xy = p;
        mode_log.emplace_back(now, m + std::string(" (") + who + ")");
        return true;
    }

    void text(const std::string &t) { texts_out.push_back(t); }

    void step(double now, double dt) {
        // pending mode changes from the Pi
        for (auto it = pending.begin(); it != pending.end();) {
            if (it->first <= now) {
                set_mode(it->second, now, "pi");
                it = pending.erase(it);
            } else {
                ++it;
            }
        }
        // failsafes
        if (gcs) {
            gcs_seen = true;
            gcs_last = now;
            if (gcs_failsafe) {
                gcs_failsafe = false;
                text("GCS Failsafe Cleared");
            }
        }
        if (armed && !rc && !rc_failsafe) {
            rc_failsafe = true;
            text("Radio Failsafe");
            if (on_ground) {
                disarm(now, "radio failsafe on the ground");
            } else if (!(mode == "GUIDED" && (fs_options & 4)) && !(mode == "LAND" && (fs_options & 8))) {
                set_mode("LAND", now, "radio failsafe");
            }
        }
        if (rc && rc_failsafe) {
            rc_failsafe = false;
            text("Radio Failsafe Cleared");
        }
        if (armed && gcs_seen && !gcs && !gcs_failsafe && now - gcs_last > gcs_timeout) {
            gcs_failsafe = true;
            text("GCS Failsafe");
            if (!(mode == "LAND" && (fs_options & 8))) {
                set_mode("LAND", now, "gcs failsafe");
            }
        }
        if (armed && !position_ok && position_mode(mode)) {
            text("EKF failsafe");
            set_mode("LAND", now, "ekf failsafe");
        }

        // desired velocity
        cv::Vec3d sticks_now = (rc && !rc_failsafe) ? sticks : cv::Vec3d(0, 0, 0);
        cv::Vec3d want(0, 0, 0);
        double yaw_want = yaw;
        if (!armed) {
            want = cv::Vec3d(0, 0, 0);
        } else if (mode == "STABILIZE" || mode == "ALT_HOLD") {
            want = sticks_now;   // no position hold: the pilot's sticks only
        } else if (mode == "LOITER" || mode == "POSHOLD") {
            if (cv::norm(sticks_now) > 0.05) {
                want = sticks_now;
                hold.reset();
            } else if (!hold) {
                if (std::hypot(v[0], v[1]) < 0.1 && std::abs(v[2]) < 0.1) hold = p;
            } else {
                want = hold_velocity(*hold, 1.0, 1.0, 1.0);
            }
        } else if (mode == "GUIDED") {
            cv::Vec3d target = guided_target ? *guided_target : (hold ? *hold : p);
            if (!guided_target && !hold) hold = p;
            want = hold_velocity(target, 2.0, 1.5, 1.0);
            yaw_want = guided_target ? guided_yaw : yaw;
        } else if (mode == "GUIDED_NOGPS") {
            bool fresh = now - att_time < 3.0;
            double th = fresh ? att_thrust : 0.5;
            want = cv::Vec3d(0, 0, th >= 0.5 ? (th - 0.5) / 0.5 * 2.5 : (th - 0.5) / 0.5 * 1.5);
            yaw_want = fresh ? att_yaw : yaw;
        } else if (mode == "LAND") {
            want = cv::Vec3d(0, 0, -0.5);
            if (position_ok) {
                want[0] = std::clamp(land_xy[0] - p[0], -0.5, 0.5);
                want[1] = std::clamp(land_xy[1] - p[1], -0.5, 0.5);
            }
        } else if (mode == "RTL") {
            // worst case: climbs to RTL_ALT (15 m) first, wherever it is
            if (p[2] < rtl_alt - 0.2) {
                want = cv::Vec3d(0, 0, 1.5);
            } else {
                want = hold_velocity(cv::Vec3d(0, 0, p[2]), 3.0, 1.5, 1.0);
            }
        }
        // Without a position estimate nothing holds the drone in place: it keeps drifting
        // (air drag only), and in GUIDED_NOGPS the tilt it is given accelerates it.
        bool free_horizontal = armed && !on_ground &&
                               (mode == "GUIDED_NOGPS" ||
                                ((mode == "LAND" || mode == "ALT_HOLD" || mode == "STABILIZE") &&
                                 !position_ok && cv::norm(sticks_now) < 0.05));
        tilt_roll = tilt_pitch = 0.0;
        if (mode == "GUIDED_NOGPS" && now - att_time < 3.0) {
            tilt_roll = att_roll;
            tilt_pitch = att_pitch;
        }
        for (int a = 0; a < 3; ++a) {
            if (a < 2 && free_horizontal) {
                double fwd = std::tan(tilt_pitch) * 9.8, lft = -std::tan(tilt_roll) * 9.8;
                double acc = a == 0 ? fwd * std::cos(yaw) - lft * std::sin(yaw)
                                    : fwd * std::sin(yaw) + lft * std::cos(yaw);
                v[a] += (acc - 0.4 * v[a]) * dt;
                continue;
            }
            double limit = (a == 2 ? 2.5 : 3.0) * dt;
            v[a] += std::clamp(want[a] - v[a], -limit, limit);
        }
        if (armed && !on_ground) v[0] += wind * dt * (mode == "STABILIZE" || mode == "ALT_HOLD" ? 1.0 : 0.15);
        double dyaw = std::remainder(yaw_want - yaw, 2 * CV_PI);
        yaw += std::clamp(dyaw, -1.6 * dt, 1.6 * dt);
        // ground, gravity
        if (!armed && !on_ground) {
            v[2] -= 9.8 * dt;
            if (crash.empty()) crash = "disarmed in the air at " + fixed1(p[2]) + " m";
        }
        p += v * dt;
        if (on_ground) {
            if (armed && want[2] > 0.2) {
                on_ground = false;
            } else {
                p[2] = kGear;
                v = cv::Vec3d(0, 0, 0);
            }
        } else if (p[2] <= kGear) {
            p[2] = kGear;
            on_ground = true;
            ground_since = now;
            v = cv::Vec3d(0, 0, 0);
        }
        // auto-disarm after landing
        if (armed && on_ground && now - ground_since > (mode == "LAND" ? 1.0 : 3.0) && want[2] <= 0.0) {
            disarm(now, "landed");
        }
        ekf_offset_z += ekf_drift_z * dt;
    }

    cv::Vec3d hold_velocity(const cv::Vec3d &target, double horizontal, double up, double down) const {
        cv::Vec3d out;
        cv::Vec2d d(target[0] - p[0], target[1] - p[1]);
        double dist = cv::norm(d);
        double speed = std::min(horizontal, 1.0 * dist);
        if (dist > 1e-6) {
            out[0] = d[0] / dist * speed;
            out[1] = d[1] / dist * speed;
        }
        out[2] = std::clamp(1.0 * (target[2] - p[2]), -down, up);
        return out;
    }

    void disarm(double now, const std::string &why) {
        if (!armed) return;
        armed = false;
        mode_log.emplace_back(now, "DISARM (" + why + ")");
    }

    static std::string fixed1(double x) {
        char b[32];
        std::snprintf(b, sizeof b, "%.2f", x);
        return b;
    }
};

// ------------------------------------------------------------------ one run

struct Result {
    std::string name;
    std::vector<std::string> failures;
    std::vector<std::string> notes;
    double latch_t = -1, takeover_t = -1, takeover_z = 0, max_climb = 0, landed_t = -1;
    std::string landed_how;
    std::set<std::string> states;
    double wall_s = 0;
};

class Run {
public:
    explicit Run(const Settings &s) : s_(s), rng_(s.seed) {}

    Result go(bool verbose) {
        auto wall0 = std::chrono::steady_clock::now();
        fakeros::reset();
        fakeros::world().echo = verbose;
        fakeros::world().cpu_factor = s_.cpu_factor;
        result_.name = s_.name;
        setup_parameters();
        build_floor();
        fcu_.position_ok = s_.position_ok;
        fcu_.wind = 0.0;
        setup_services_and_taps();
        if (!s_.node_starts_late) start_node();
        schedule_sensors();
        // the whole flight in 10 ms steps
        const double dt = 0.01;
        for (double t = dt; t <= s_.t_end + 1e-9; t += dt) {
            fakeros::run_until(t);
            if (!fcu_.crash.empty() || finished_) break;
        }
        finish_checks();
        node_.reset();
        fakeros::reset();
        result_.wall_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0).count();
        return result_;
    }

private:
    // ---------------------------------------------------------- set-up
  public:
    void setup_parameters() {
        auto &p = fakeros::world().parameters;
        load_yaml(std::string(SAFE_LANDING_CONFIG) + "/params.yaml", p);
        load_yaml(std::string(SAFE_LANDING_CONFIG) + "/site_bare_indoor.yaml", p);
        // what launch/ardupilot.launch.py adds
        p["autopilot"] = "ardupilot";
        p["auto_takeoff"] = "false";
        p["use_mission_point"] = "false";
        p["world"] = "real";
        p["feel_enabled"] = "false";
        static int run_counter = 0;
        p["log_dir"] = std::string("/tmp/node_sim_logs/") + std::to_string(::getpid()) + "_" +
                       std::to_string(run_counter++);
        for (auto &kv : s_.params) p[kv.first] = kv.second;
        params_ = p;
        int w = std::stoi(p["camera_width"]), h = std::stoi(p["camera_height"]);
        double fov = std::stod(p["camera_hfov_deg"]) * CV_PI / 180.0;
        auto off = fakeros::parse_parameter<std::vector<double>>(p["camera_offset"]);
        camera_ = std::make_unique<Camera>(safe_landing::intrinsics_from_fov(w, h, fov),
                                           Point3(off[0], off[1], off[2]));
        cam_w_ = w;
        cam_h_ = h;
        allow_rtl_ = p["allow_rtl"] == "true";
        required_radius_ = std::stod(p["required_radius_m"]);
    }

    // One frame from (x, y, z) through LOOK, saved as <out>_frame.png and <out>_look.png.
    void dump(double x, double y, double z, double yaw, const std::string &out) {
        fakeros::reset();
        setup_parameters();
        build_floor();
        cv::Mat frame = render(floor_, *camera_, cam_w_, cam_h_, x, y, z, yaw);
        safe_landing::LookParams params;
        params.ground = safe_landing::LookParams::Ground::Auto;
        params.required_radius_m = std::stod(params_["required_radius_m"]);
        params.clearance_credit_m = std::stod(params_["clearance_credit_m"]);
        double gsd = camera_->gsd(z);
        safe_landing::LookResult result = safe_landing::find_spots(frame, gsd, std::nullopt, {}, params);
        cv::imwrite(out + "_frame.png", frame);
        cv::imwrite(out + "_look.png", safe_landing::draw_debug(frame, result, std::nullopt, {}));
        std::printf("gsd %.2f cm/px, %zu candidates\n", gsd * 100, result.candidates.size());
        for (auto &o : floor_.obstacles) {
            if (o.kind == "cable") continue;
            Rotation rotation = safe_landing::quat_to_rot(0, 0, std::sin(yaw / 2), std::cos(yaw / 2));
            auto uv = camera_->ground_to_pixel(o.x, o.y, 0.0, rotation, Point3(x, y, z));
            if (uv) std::printf("  %s at (%.2f, %.2f) -> pixel (%.0f, %.0f), clearance there %.2f m\n",
                                o.kind.c_str(), o.x, o.y, uv->x, uv->y, result.clearance_at(uv->x, uv->y));
        }
    }
  private:

  public:
    void build_floor() {
        floor_ = plain_floor();
        const std::string &f = s_.floor;
        if (f == "pool") {
            add_pool(floor_, 0.3, -0.2, 1.8);
        } else if (f == "pool_middle") {
            add_pool(floor_, 0.0, 0.0, 1.8);
        } else if (f == "pool_ahead") {
            add_pool(floor_, 1.6, 0.0, 1.8);
        } else if (f == "rocks") {
            add_rock(floor_, 0.1, 0.0, 0.06);
            add_rock(floor_, -0.4, 0.3, 0.05);
            add_rock(floor_, 0.5, 0.4, 0.07, false);
            add_rock(floor_, -0.2, -0.5, 0.05);
        } else if (f == "cables") {
            add_cable(floor_, -2, 0.1, 2, -0.1, cv::Scalar(25, 25, 25));
            add_cable(floor_, 0.2, -2, -0.1, 2, cv::Scalar(40, 200, 230));
        } else if (f == "clutter") {
            add_clutter(floor_, s_.seed, 0.9);
        } else if (f == "mixed") {
            add_pool(floor_, 1.2, 0.8, 1.6);
            add_rock(floor_, -0.3, 0.1, 0.06);
            add_rock(floor_, 0.4, -0.6, 0.05);
            add_cable(floor_, -2, -1.0, 2.5, -1.3, cv::Scalar(25, 25, 25));
            add_box(floor_, -1.4, 1.2, 0.5, 0.4);
        }
    }

  private:
    void setup_services_and_taps() {
        auto &w = fakeros::world();
        w.services["/mavros/set_mode"] = [this](const void *raw) {
            auto *req = static_cast<const mavros_msgs::srv::SetMode::Request *>(raw);
            mode_requests_.emplace_back(now(), req->custom_mode);
            fcu_.pending.emplace_back(now() + s_.mode_latency, req->custom_mode);
        };
        w.services["/mavros/cmd/arming"] = [this](const void *raw) {
            auto *req = static_cast<const mavros_msgs::srv::CommandBool::Request *>(raw);
            if (req->value && fcu_.on_ground) fcu_.armed = true;
        };
        w.services["/mavros/cmd/command"] = [this](const void *raw) {
            auto *req = static_cast<const mavros_msgs::srv::CommandLong::Request *>(raw);
            commands_.push_back({now(), req->command, req->param1, req->param2});
        };
        fakeros::subscribe<geometry_msgs::msg::PoseStamped>(
            "/mavros/setpoint_position/local", [this](const geometry_msgs::msg::PoseStamped &m) {
                if (takeover_t_ >= 0) {
                    max_setpoint_z_ = std::max(max_setpoint_z_, m.pose.position.z);
                }
                if (fcu_.mode == "GUIDED") {
                    // the setpoint is in the EKF frame: subtract the estimate's error
                    fcu_.guided_target = cv::Vec3d(m.pose.position.x, m.pose.position.y,
                                                   m.pose.position.z - fcu_.ekf_offset_z);
                    const auto &q = m.pose.orientation;
                    fcu_.guided_yaw = std::atan2(2 * (q.w * q.z + q.x * q.y),
                                                 1 - 2 * (q.y * q.y + q.z * q.z));
                }
            });
        fakeros::subscribe<mavros_msgs::msg::AttitudeTarget>(
            "/mavros/setpoint_raw/attitude", [this](const mavros_msgs::msg::AttitudeTarget &m) {
                const auto &q = m.orientation;
                fcu_.att_roll = std::atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y));
                fcu_.att_pitch = std::asin(std::clamp(2 * (q.w * q.y - q.z * q.x), -1.0, 1.0));
                fcu_.att_yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
                fcu_.att_thrust = m.thrust;
                fcu_.att_time = now();
                if (takeover_t_ >= 0) max_thrust_ = std::max(max_thrust_, static_cast<double>(m.thrust));
            });
        fakeros::subscribe<std_msgs::msg::String>("/landing/status", [this](const std_msgs::msg::String &m) {
            size_t a = m.data.find("\"state\": \"");
            if (a == std::string::npos) return;
            a += 10;
            size_t b = m.data.find('"', a);
            node_state_ = m.data.substr(a, b - a);
            result_.states.insert(node_state_);
            if (node_state_ != "DONE") last_active_state_ = node_state_;
        });
        fakeros::subscribe<std_msgs::msg::String>("/landing/failsafe", [this](const std_msgs::msg::String &) {
            if (result_.latch_t < 0) {
                result_.latch_t = now();
                mode_at_latch_ = fcu_.mode;
                mark_takeover("link-loss latch");
            }
        });
    }

    void start_node() {
        try {
            node_ = std::make_shared<safe_landing::SafeLandingNode>();
        } catch (const std::exception &e) {
            fail(std::string("node did not start: ") + e.what());
            finished_ = true;
        }
    }

    void schedule_sensors() {
        std::uniform_real_distribution<double> phase(0.0, 1.0);
        fakeros::add_timer(0.01, [this] { physics(); });
        auto hb = fakeros::add_timer(1.0, [this] { publish_state(); });
        hb->next = phase(rng_);   // heartbeats at 1 Hz, at a random phase
        fakeros::add_timer(0.5, [this] { publish_extended(); });
        fakeros::add_timer(1.0 / 30, [this] { publish_pose(); });
        fakeros::add_timer(1.0 / 50, [this] { publish_imu(); });
        fakeros::add_timer(0.1, [this] { publish_range(); });
        fakeros::add_timer(1.0 / 7.5, [this] { publish_camera(); });
        fakeros::add_timer(1.0, [this] { publish_gcs_heartbeat(); });
    }

    double now() const { return fakeros::world().now; }

    // ---------------------------------------------------------- the world each tick
    void physics() {
        double t = now();
        script(t);
        fcu_.step(t, 0.01);
        for (auto &text : fcu_.texts_out) {
            mavros_msgs::msg::StatusText m;
            m.severity = 2;
            m.text = text;
            fakeros::publish("/mavros/statustext/recv", m);
            texts_.emplace_back(t, text);
        }
        fcu_.texts_out.clear();
        monitor(t);
    }

    // The pilot and the links.
    void script(double t) {
        using E = Settings::Event;
        if (s_.node_starts_late && !node_ && t >= s_.event_t - 8.0) {
            start_node();
        }
        if (!fcu_.armed && !took_off_ && t >= 1.0) {
            fcu_.armed = true;
            fcu_.set_mode(s_.pilot_mode, t, "pilot");
            took_off_ = true;
        }
        if (fcu_.rc && !fcu_.rc_failsafe && took_off_ && !pilot_done_) {
            double alt_target = s_.start_alt;
            cv::Vec3d sticks(0, 0, std::clamp(1.2 * (alt_target - fcu_.p[2]), -1.0, 1.0));
            if (t > s_.event_t - 3.0 && t < s_.event_t + 0.5) {
                sticks[0] = s_.cruise[0];
                sticks[1] = s_.cruise[1];
                // climbing at this rate when the link goes (accelerating at 2.5 m/s^2)
                if (s_.climb_at_event > 0 && t > s_.event_t - 0.25 - s_.climb_at_event / 2.5) {
                    sticks[2] = s_.climb_at_event;
                }
            }
            fcu_.sticks = sticks;
        }
        if (!event_done_ && t >= s_.event_t) {
            event_done_ = true;
            event_z_ = fcu_.p[2];
            switch (s_.event) {
                case E::RcLoss: fcu_.rc = false; break;
                case E::GcsLoss: fcu_.gcs = false; break;
                case E::GcsLossUnseen: fcu_.gcs = false; break;
                case E::BothLoss: fcu_.rc = false; fcu_.gcs = false; break;
                case E::PilotGuided:
                    fcu_.set_mode("GUIDED", t, "pilot");
                    mark_takeover("pilot hand-over to GUIDED");
                    break;
                case E::RcLossDisarmed: break;
                case E::ClearedTextOnly: fcu_.text("Radio Failsafe Cleared"); break;
                case E::None: break;
            }
            if (s_.event == E::RcLoss || s_.event == E::BothLoss || s_.event == E::GcsLoss ||
                s_.event == E::GcsLossUnseen) {
                fcu_.sticks = cv::Vec3d(0, 0, 0);
            }
            if (s_.camera_dies_at_event) camera_dead_ = true;
            if (s_.ekf_drift_z != 0.0) fcu_.ekf_drift_z = s_.ekf_drift_z;
            if (s_.set_mode_down_for > 0) fakeros::world().service_down["/mavros/set_mode"] = true;
        }
        if (event_done_ && s_.set_mode_down_for > 0 && t >= s_.event_t + s_.set_mode_down_for) {
            fakeros::world().service_down["/mavros/set_mode"] = false;
        }
        if (event_done_ && s_.ekf_lost_after >= 0 && t >= s_.event_t + s_.ekf_lost_after) {
            fcu_.position_ok = false;
        }
        if (event_done_ && s_.wind > 0) fcu_.wind = s_.wind;
        if (event_done_ && s_.battery_failsafe_after >= 0 && battery_t_ < 0 &&
            t >= s_.event_t + s_.battery_failsafe_after && fcu_.armed) {
            battery_t_ = t;
            fcu_.text("Battery 1 low");
            fcu_.set_mode("LAND", t, "battery failsafe");
        }
        if (event_done_ && s_.restore_after >= 0 && t >= s_.event_t + s_.restore_after && !restored_) {
            restored_ = true;
            pilot_done_ = true;   // the pilot lets go of the sticks
            fcu_.rc = true;
            fcu_.gcs = true;
            fcu_.sticks = cv::Vec3d(0, 0, 0);
        }
        // a pilot fighting the failsafe: flips the mode switch every 3 s
        if (restored_ && !s_.fight.empty() && fcu_.armed && !fcu_.on_ground &&
            t >= next_fight_ && fight_index_ < 6) {
            const std::string &m = s_.fight[fight_index_ % s_.fight.size()];
            if (fcu_.set_mode(m, t, "pilot fights")) {
                fights_.emplace_back(t, m);
            }
            ++fight_index_;
            next_fight_ = t + 3.0;
            pilot_done_ = true;
        } else if (restored_ && next_fight_ == 0.0) {
            next_fight_ = t + 1.0;
        }
        // no trip expected: the pilot lands at the end
        if (!s_.expect_trip && t >= s_.event_t + 20.0 && fcu_.armed && !fcu_.on_ground) {
            pilot_done_ = true;
            fcu_.set_mode("LAND", t, "pilot");
        }
    }

    void mark_takeover(const std::string &why) {
        if (takeover_t_ >= 0) return;
        takeover_t_ = now();
        takeover_z_ = fcu_.p[2];
        takeover_vz_ = fcu_.v[2];
        takeover_ekf_z_ = fcu_.p[2] + fcu_.ekf_offset_z;
        result_.takeover_t = takeover_t_;
        result_.takeover_z = takeover_z_;
        takeover_xy_ = cv::Vec2d(fcu_.p[0], fcu_.p[1]);
        result_.notes.push_back(why + " at " + Fcu::fixed1(takeover_z_) + " m");
    }

    // ---------------------------------------------------------- the rules, every tick
    void monitor(double t) {
        if (fcu_.p[2] + 0.12 >= s_.ceiling) {
            fail("HIT THE CEILING (" + Fcu::fixed1(s_.ceiling) + " m) at t=" + Fcu::fixed1(t));
            fcu_.crash = "ceiling";
        }
        if (!fcu_.crash.empty() && fcu_.crash != "ceiling") {
            fail("CRASH: " + fcu_.crash);
        }
        if (takeover_t_ >= 0) {
            max_wander_ = std::max(max_wander_, cv::norm(cv::Vec2d(fcu_.p[0], fcu_.p[1]) - takeover_xy_));
            double climb = fcu_.p[2] - takeover_z_;
            result_.max_climb = std::max(result_.max_climb, climb);
            double momentum = takeover_vz_ > 0 ? takeover_vz_ * takeover_vz_ / (2 * 2.5) + 0.1 * takeover_vz_ : 0.0;
            if (climb > 0.25 + momentum && !climb_reported_) {
                climb_reported_ = true;
                fail("CLIMBED " + Fcu::fixed1(climb) + " m above the take-over height (" +
                     Fcu::fixed1(takeover_z_) + " m), allowed " + Fcu::fixed1(0.25 + momentum));
            }
        }
        // RTL chosen by the node or by the flight controller (not the pilot's own switch)
        if (fcu_.mode == "RTL" && !rtl_reported_ && (!allow_rtl_ || result_.latch_t >= 0) &&
            !fcu_.mode_log.empty() && fcu_.mode_log.back().second.find("pilot") == std::string::npos) {
            rtl_reported_ = true;
            fail("RTL entered (indoors or after a link loss): " + fcu_.mode_log.back().second);
        }
        // after a latch: no pilot mode for long, LOITER only while braking
        if (result_.latch_t >= 0 && fcu_.armed && !fcu_.on_ground) {
            bool pilot_mode = fcu_.mode != "LOITER" && fcu_.mode != "GUIDED" && fcu_.mode != "LAND" &&
                              fcu_.mode != "GUIDED_NOGPS";
            if (pilot_mode) {
                if (pilot_mode_since_ < 0) pilot_mode_since_ = t;
                if (t - pilot_mode_since_ > 2.6 && !pilot_reported_) {
                    pilot_reported_ = true;
                    fail("after the latch the drone stayed in " + fcu_.mode + " for > 2.6 s");
                }
            } else {
                pilot_mode_since_ = -1;
            }
            if (fcu_.mode == "LOITER") {
                if (loiter_since_ < 0) loiter_since_ = t;
                if (t - loiter_since_ > 13.0 && !loiter_reported_) {
                    loiter_reported_ = true;
                    fail("LOITER for > 13 s after the latch (brake never ended)");
                }
            } else {
                loiter_since_ = -1;
            }
        }
        // straight-down descent onto a chosen spot
        // (per descent: a go-around and a new spot start a new one)
        if ((node_state_ == "DESCEND" || node_state_ == "LAND") && fcu_.armed && !fcu_.on_ground) {
            if (!descend_xy_) descend_xy_ = cv::Vec2d(fcu_.p[0], fcu_.p[1]);
            double drift = cv::norm(cv::Vec2d(fcu_.p[0], fcu_.p[1]) - *descend_xy_);
            if (node_state_ == "DESCEND" || last_active_state_ == "LAND") {
                last_descent_drift_ = std::max(last_descent_drift_, drift);
            }
            descended_ = descended_ || node_state_ == "DESCEND";
        } else if (fcu_.armed && !fcu_.on_ground) {
            descend_xy_.reset();
            last_descent_drift_ = 0.0;
        }
        // landed
        if (!fcu_.armed && took_off_ && fcu_.on_ground && result_.landed_t < 0 && t > 2.0) {
            result_.landed_t = t;
            landed_xy_ = cv::Vec2d(fcu_.p[0], fcu_.p[1]);
        }
        if (result_.landed_t >= 0 && t - result_.landed_t > 3.0) {
            finished_ = true;
        }
        if (!s_.expect_trip && !s_.expect_landing && t > s_.event_t + 15.0) {
            finished_ = true;
        }
    }

    void finish_checks() {
        using E = Settings::Event;
        bool tripped = result_.latch_t >= 0;
        if (s_.expect_trip && !tripped) {
            fail("no link-loss latch");
        }
        if (!s_.expect_trip && tripped) {
            fail("latched without a real link loss (at t=" + Fcu::fixed1(result_.latch_t) + ")");
        }
        if (tripped && s_.event != E::None && result_.latch_t < s_.event_t - 0.01) {
            fail("latched before the link was lost");
        }
        if (s_.expect_landing && result_.landed_t < 0 && fcu_.crash.empty()) {
            fail("not on the ground and disarmed by t=" + Fcu::fixed1(s_.t_end) + " (node state " +
                 node_state_ + ", mode " + fcu_.mode + ", z " + Fcu::fixed1(fcu_.p[2]) + ")");
        }
        if (takeover_t_ >= 0) {
            double momentum = takeover_vz_ > 0 ? takeover_vz_ * 0.15 : 0.0;
            if (max_setpoint_z_ > takeover_ekf_z_ + 0.08 + momentum) {
                fail("a setpoint asked for " + Fcu::fixed1(max_setpoint_z_) + " m, above the take-over height " +
                     Fcu::fixed1(takeover_ekf_z_) + " m");
            }
        }
        if (max_thrust_ > 0.5 + 1e-6) {
            fail("GUIDED_NOGPS thrust " + Fcu::fixed1(max_thrust_) + " (a climb) after the take-over");
        }
        if (tripped) {
            // buzzer: on at the latch, off after the disarm
            bool on = false, off = false;
            for (auto &c : commands_) {
                if (c.command == 218 && std::lround(c.p1) == 30 && std::lround(c.p2) == 2 &&
                    c.t >= result_.latch_t - 0.01 && c.t <= result_.latch_t + 0.2) on = true;
                if (c.command == 218 && std::lround(c.p1) == 30 && std::lround(c.p2) == 0 &&
                    result_.landed_t >= 0 && c.t >= result_.landed_t - 1.5) off = true;
            }
            if (!on) fail("buzzer not switched on at the latch");
            if (result_.landed_t >= 0 && !off) fail("buzzer not switched off after the disarm");
            // the first mode the node asked for after the latch is LOITER (brake first),
            // unless the vehicle has no position estimate or was already landing
            std::string first;
            for (auto &r : mode_requests_) {
                if (r.first >= result_.latch_t - 0.01) { first = r.second; break; }
            }
            if (!first.empty() && first != "LOITER" && first != "LAND" && first != "GUIDED_NOGPS" &&
                mode_at_latch_ != "LOITER") {
                fail("first mode asked for after the latch was " + first + ", not LOITER");
            }
        }
        // where it landed
        if (result_.landed_t >= 0) {
            double nearest = 1e9;
            std::string what;
            for (auto &o : floor_.obstacles) {
                double d = std::hypot(o.x - landed_xy_[0], o.y - landed_xy_[1]) - o.radius;
                if (d < nearest) { nearest = d; what = o.kind; }
            }
            // the node's own landing on a spot it chose ends in its LAND state; a forced
            // landing (FORCED_LAND) or the flight controller's LAND is straight down
            bool chosen = descended_ && last_active_state_ == "LAND";
            result_.landed_how = chosen ? "on a spot it chose" : "straight down (LAND)";
            // a spot it chose: at least 0.25 m from any object (the drone's own footprint;
            // the fallback radius is 0.45 m, the look's cells 25 cm)
            if (chosen && nearest < 0.25) {
                fail("landed on its chosen spot " + Fcu::fixed1(nearest) + " m from a " + what);
            } else if (!chosen && nearest < 0.30) {
                result_.notes.push_back("forced LAND ended " + Fcu::fixed1(nearest) + " m from a " + what);
                // inside a pool or on a box although open floor was within reach
                // (only where it could have looked: position estimate, camera, high enough)
                bool could_look = s_.position_ok && s_.ekf_lost_after < 0 && !s_.camera_dead &&
                                  !s_.camera_dies_at_event && takeover_z_ >= 2.5 + 0.3 + Fcu::kGear;
                bool blue_check = !s_.position_ok && !s_.camera_dead && takeover_z_ >= 1.0;
                if (nearest < 0.0 && (what == "pool" || what == "box") && (could_look || (blue_check && what == "pool")) &&
                    open_floor_near(takeover_xy_, 2.0)) {
                    fail("forced LAND ended in/on a " + what + " although open floor was within 2 m");
                }
            }
            if (chosen && last_descent_drift_ > 0.35) {
                fail("descent onto the spot drifted " + Fcu::fixed1(last_descent_drift_) + " m sideways");
            }
        }
        if (takeover_t_ >= 0) {
            result_.notes.push_back("wandered up to " + Fcu::fixed1(max_wander_) + " m from the take-over point");
            if (max_wander_ > 6.0) fail("wandered " + Fcu::fixed1(max_wander_) + " m from the take-over point");
        }
        if (battery_t_ >= 0) {
            for (auto &r : mode_requests_) {
                if (r.first > battery_t_ + 0.05 && r.second != "LAND") {
                    fail("asked for " + r.second + " after the battery failsafe's LAND");
                    break;
                }
            }
        }
        for (auto &f : fights_) {
            result_.notes.push_back("pilot flipped to " + f.second + " at t=" + Fcu::fixed1(f.first));
        }
    }

    // Is there a point within `radius` of `c` with no object within 0.6 m?
    bool open_floor_near(cv::Vec2d c, double radius) const {
        for (double dx = -radius; dx <= radius; dx += 0.1) {
            for (double dy = -radius; dy <= radius; dy += 0.1) {
                if (dx * dx + dy * dy > radius * radius) continue;
                double best = 1e9;
                for (auto &o : floor_.obstacles) {
                    best = std::min(best, std::hypot(o.x - c[0] - dx, o.y - c[1] - dy) - o.radius);
                }
                if (best >= 0.6) return true;
            }
        }
        return false;
    }

    void fail(const std::string &what) {
        if (std::find(result_.failures.begin(), result_.failures.end(), what) == result_.failures.end()) {
            result_.failures.push_back(what);
        }
    }

    // ---------------------------------------------------------- what MAVROS and the sensors publish
    void publish_state() {
        mavros_msgs::msg::State m;
        m.connected = true;
        m.armed = fcu_.armed;
        m.guided = fcu_.mode == "GUIDED";
        m.mode = fcu_.mode;
        fakeros::publish("/mavros/state", m);
    }

    void publish_extended() {
        mavros_msgs::msg::ExtendedState m;
        m.landed_state = fcu_.on_ground ? 1 : 2;
        fakeros::publish("/mavros/extended_state", m);
    }

    void publish_imu() {
        sensor_msgs::msg::Imu m;
        double r = fcu_.tilt_roll, p = fcu_.tilt_pitch, y = fcu_.yaw;
        double cr = std::cos(r / 2), sr = std::sin(r / 2), cp = std::cos(p / 2), sp = std::sin(p / 2);
        double cy = std::cos(y / 2), sy = std::sin(y / 2);
        m.orientation.w = cr * cp * cy + sr * sp * sy;
        m.orientation.x = sr * cp * cy - cr * sp * sy;
        m.orientation.y = cr * sp * cy + sr * cp * sy;
        m.orientation.z = cr * cp * sy - sr * sp * cy;
        fakeros::publish("/mavros/imu/data", m);
    }

    void publish_pose() {
        if (!fcu_.position_ok) return;   // no position estimate: MAVROS publishes no local position
        std::normal_distribution<double> noise(0.0, 0.01);
        geometry_msgs::msg::PoseStamped m;
        m.header.frame_id = "map";
        m.pose.position.x = fcu_.p[0] + noise(rng_);
        m.pose.position.y = fcu_.p[1] + noise(rng_);
        m.pose.position.z = fcu_.p[2] + fcu_.ekf_offset_z + noise(rng_);
        cv::Vec4d q = safe_landing::yaw_to_quat(fcu_.yaw);
        m.pose.orientation.x = q[0];
        m.pose.orientation.y = q[1];
        m.pose.orientation.z = q[2];
        m.pose.orientation.w = q[3];
        fakeros::publish("/mavros/local_position/pose", m);
    }

    void publish_range() {
        bool after_event = event_done_;
        RangeFault f = s_.range_fault;
        if (f == RangeFault::Dead || (f == RangeFault::DeadAfterLoss && after_event)) return;
        std::normal_distribution<double> noise(0.0, 0.01);
        double truth = fcu_.p[2] - 0.06;   // sensor 6 cm under the body origin
        double r = truth + noise(rng_);
        if (r < 0.28) r = 0.28;            // A01NYUB blind zone: reads ~28 cm when closer
        if (after_event || f == RangeFault::Blind) {
            std::uniform_real_distribution<double> u(0.0, 1.0);
            switch (f) {
                case RangeFault::StuckShort: r = s_.range_fault_value; break;
                case RangeFault::StuckLong: r = s_.range_fault_value; break;
                case RangeFault::Infinite: r = std::numeric_limits<double>::infinity(); break;
                case RangeFault::Spikes: if (u(rng_) < 0.25) r = 0.3 + 0.2 * u(rng_); break;
                case RangeFault::Bias: r += s_.range_fault_value; break;
                case RangeFault::Blind: if (truth < 1.2) r = 0.28; break;
                default: break;
            }
        }
        sensor_msgs::msg::LaserScan m;
        m.header.frame_id = "range_down";
        m.range_min = 0.03f;
        m.range_max = 7.5f;
        m.ranges = {static_cast<float>(r)};
        fakeros::publish("/landing/range_down/scan", m);
    }

    void publish_camera() {
        if (s_.camera_dead || camera_dead_ || !node_) return;
        cv::Mat frame = render(floor_, *camera_, cam_w_, cam_h_, fcu_.p[0], fcu_.p[1], fcu_.p[2],
                               fcu_.yaw, &rng_);
        if (frame.empty()) return;
        sensor_msgs::msg::Image m;
        m.encoding = "bgr8";
        m.width = cam_w_;
        m.height = cam_h_;
        m.step = cam_w_ * 3;
        m.data.assign(frame.data, frame.data + frame.total() * 3);
        fakeros::publish("/landing/camera/image", m);
    }

    void publish_gcs_heartbeat() {
        if (!fcu_.gcs || !s_.pi_sees_gcs || s_.event == Settings::Event::GcsLossUnseen) return;
        mavros_msgs::msg::Mavlink m;
        m.sysid = 255;
        m.compid = 190;
        m.msgid = 0;
        fakeros::publish("/mavros/mavlink_source", m);
    }

    struct Command { double t; int command; double p1, p2; };

    Settings s_;
    std::mt19937 rng_;
    Fcu fcu_;
    Floor floor_;
    std::shared_ptr<safe_landing::SafeLandingNode> node_;
    std::unique_ptr<Camera> camera_;
    std::map<std::string, std::string> params_;
    int cam_w_ = 640, cam_h_ = 480;
    bool allow_rtl_ = false;
    double required_radius_ = 0.75;
    Result result_;
    std::vector<std::pair<double, std::string>> mode_requests_;
    std::vector<Command> commands_;
    std::vector<std::pair<double, std::string>> texts_;
    std::vector<std::pair<double, std::string>> fights_;
    std::string node_state_;
    std::string mode_at_latch_;
    double battery_t_ = -1;
    std::string last_active_state_;
    bool took_off_ = false, event_done_ = false, restored_ = false, pilot_done_ = false;
    bool finished_ = false, camera_dead_ = false;
    double event_z_ = 0;
    double takeover_t_ = -1, takeover_z_ = 0, takeover_vz_ = 0, takeover_ekf_z_ = 0;
    double max_setpoint_z_ = -1e9;
    double max_thrust_ = 0.0;
    bool climb_reported_ = false, rtl_reported_ = false, pilot_reported_ = false, loiter_reported_ = false;
    double pilot_mode_since_ = -1, loiter_since_ = -1;
    std::optional<cv::Vec2d> descend_xy_;
    double last_descent_drift_ = 0;
    bool descended_ = false;
    cv::Vec2d landed_xy_{0, 0};
    cv::Vec2d takeover_xy_{0, 0};
    double max_wander_ = 0.0;
    double next_fight_ = 0.0;
    size_t fight_index_ = 0;
};

// ------------------------------------------------------------------ the scenarios

std::vector<Settings> scenarios() {
    using E = Settings::Event;
    std::vector<Settings> all;
    auto add = [&](Settings s) { s.seed = static_cast<unsigned>(all.size() + 11); all.push_back(s); };
    auto fx = [](double v) { char b[16]; std::snprintf(b, sizeof b, "%.1f", v); return std::string(b); };

    // A. radio lost while hovering, at every height, in LOITER and STABILIZE
    for (double h : {1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0, 5.0}) {
        for (std::string mode : {"LOITER", "STABILIZE"}) {
            Settings s;
            s.name = "radio lost, hover " + fx(h) + " m, " + mode;
            s.start_alt = h;
            s.pilot_mode = mode;
            add(s);
        }
    }
    // B. radio lost while flying sideways
    for (double v : {1.0, 2.0, 3.0}) {
        for (auto d : {cv::Vec2d(1, 0), cv::Vec2d(0, 1), cv::Vec2d(-0.7071, 0.7071)}) {
            Settings s;
            s.name = "radio lost, flying " + fx(v) + " m/s dir (" + fx(d[0]) + "," + fx(d[1]) + ") at 3 m";
            s.start_alt = 3.0;
            s.cruise = d * v;
            add(s);
        }
    }
    // C. radio lost while climbing (momentum carries it up a little)
    for (double h : {2.0, 3.0}) {
        for (double c : {0.5, 1.0}) {
            Settings s;
            s.name = "radio lost while climbing " + fx(c) + " m/s at " + fx(h) + " m, ceiling " + fx(h + 1.2) + " m";
            s.start_alt = h;
            s.climb_at_event = c;
            s.ceiling = h + 1.2;
            add(s);
        }
    }
    // D. link comes back, pilot fights the failsafe with the mode switch
    for (double back : {1.0, 5.0, 15.0}) {
        Settings s;
        s.name = "radio back after " + fx(back) + " s, pilot flips STABILIZE/LOITER/ALT_HOLD/RTL";
        s.restore_after = back;
        s.fight = {"STABILIZE", "LOITER", "ALT_HOLD", "RTL"};
        s.start_alt = 3.0;
        add(s);
    }
    {
        Settings s;
        s.name = "radio back after 2 s, pilot keeps selecting RTL";
        s.restore_after = 2.0;
        s.fight = {"RTL"};
        s.start_alt = 3.5;
        add(s);
    }
    // E. rangefinder faults (the drone climbed into the ceiling in a real test)
    struct RF { RangeFault f; double v; const char *what; };
    for (RF rf : {RF{RangeFault::Dead, 0, "dead from the start"},
                  RF{RangeFault::DeadAfterLoss, 0, "dies at the link loss"},
                  RF{RangeFault::StuckShort, 0.30, "stuck at 0.30 m"},
                  RF{RangeFault::StuckShort, 0.60, "stuck at 0.60 m"},
                  RF{RangeFault::StuckShort, 1.20, "stuck at 1.20 m"},
                  RF{RangeFault::StuckLong, 7.40, "stuck at 7.4 m"},
                  RF{RangeFault::Infinite, 0, "infinite / no echo"},
                  RF{RangeFault::Spikes, 0, "25% short spikes"},
                  RF{RangeFault::Bias, 0.8, "reads 0.8 m long"},
                  RF{RangeFault::Bias, -0.8, "reads 0.8 m short"},
                  RF{RangeFault::Blind, 0, "blind below 1.2 m"}}) {
        for (double h : {2.0, 3.5}) {
            Settings s;
            s.name = std::string("rangefinder ") + rf.what + ", radio lost at " + fx(h) + " m, ceiling " + fx(h + 1.0) + " m";
            s.range_fault = rf.f;
            s.range_fault_value = rf.v;
            s.start_alt = h;
            s.ceiling = h + 1.0;
            add(s);
        }
    }
    // F. no position estimate
    {
        Settings s;
        s.name = "no position estimate (LOITER/GUIDED refused), radio lost at 3 m";
        s.position_ok = false;
        s.pilot_mode = "ALT_HOLD";
        add(s);
        s.name = "no position estimate, radio lost at 1.5 m";
        s.start_alt = 1.5;
        add(s);
        Settings t;
        t.name = "position estimate lost 4 s into the failsafe";
        t.ekf_lost_after = 4.0;
        t.start_alt = 3.5;
        add(t);
        t.name = "position estimate lost 12 s into the failsafe";
        t.ekf_lost_after = 12.0;
        add(t);
    }
    // G. height estimate drifting
    for (double d : {0.08, -0.08}) {
        Settings s;
        s.name = "height estimate drifts " + fx(d) + " m/s after the loss, ceiling 4.5 m";
        s.ekf_drift_z = d;
        s.start_alt = 3.5;
        s.ceiling = 4.5;
        add(s);
    }
    // H. camera
    {
        Settings s;
        s.name = "camera dead, radio lost at 3.5 m";
        s.camera_dead = true;
        s.start_alt = 3.5;
        add(s);
        s.name = "camera dies at the link loss, 3.5 m";
        s.camera_dead = false;
        s.camera_dies_at_event = true;
        add(s);
    }
    // I. what is on the floor
    for (std::string f : {"plain", "pool", "rocks", "cables", "clutter", "mixed"}) {
        for (double h : {3.0, 4.5}) {
            Settings s;
            s.name = "floor " + f + ", radio lost at " + fx(h) + " m";
            s.floor = f;
            s.start_alt = h;
            add(s);
        }
    }
    // J. the pilot hands over in GUIDED (no link loss)
    for (double h : {1.5, 2.5, 3.5, 5.0}) {
        Settings s;
        s.name = "pilot hands over in GUIDED at " + fx(h) + " m, ceiling " + fx(h + 0.8) + " m";
        s.event = E::PilotGuided;
        s.start_alt = h;
        s.ceiling = h + 0.8;
        s.expect_trip = false;
        add(s);
    }
    {
        Settings s;
        s.name = "pilot hands over in GUIDED at 2.5 m, rangefinder stuck at 0.4 m, ceiling 3.3 m";
        s.event = E::PilotGuided;
        s.start_alt = 2.5;
        s.ceiling = 3.3;
        s.range_fault = RangeFault::StuckShort;
        s.range_fault_value = 0.4;
        s.expect_trip = false;
        add(s);
        s.name = "pilot hands over in GUIDED at 3 m over clutter (no spot), ceiling 3.8 m";
        s.range_fault = RangeFault::None;
        s.start_alt = 3.0;
        s.ceiling = 3.8;
        s.floor = "clutter";
        add(s);
        s.name = "pilot hands over in GUIDED at 3 m, rangefinder dead, ceiling 3.8 m";
        s.floor = "plain";
        s.range_fault = RangeFault::Dead;
        add(s);
    }
    // K. ground station
    {
        Settings s;
        s.name = "ground station lost (Pi sees its heartbeat), 3 m";
        s.event = E::GcsLoss;
        add(s);
        s.name = "ground station lost, Pi never saw it (flight controller trips after 40 s), 3 m";
        s.event = E::GcsLossUnseen;
        s.t_end = 260;
        add(s);
        s.name = "ground station and radio lost together, 3 m";
        s.event = E::BothLoss;
        s.t_end = 200;
        add(s);
        s.name = "ground station lost, comes back after 3 s, pilot flips LOITER";
        s.event = E::GcsLoss;
        s.restore_after = 3.0;
        s.fight = {"LOITER", "STABILIZE"};
        add(s);
    }
    // L. low ceiling
    {
        Settings s;
        s.name = "low ceiling 2.8 m, hover 2.4 m, radio lost";
        s.start_alt = 2.4;
        s.ceiling = 2.8;
        add(s);
        s.name = "low ceiling 3.2 m, hover 2.8 m, flying 2 m/s, radio lost";
        s.start_alt = 2.8;
        s.ceiling = 3.2;
        s.cruise = cv::Vec2d(2, 0);
        add(s);
    }
    // M. MAVROS slow or missing
    {
        Settings s;
        s.name = "set_mode service missing for 4 s after the loss";
        s.set_mode_down_for = 4.0;
        add(s);
        s.name = "mode changes take 0.6 s";
        s.set_mode_down_for = 0.0;
        s.mode_latency = 0.6;
        add(s);
    }
    // N. no trip expected
    {
        Settings s;
        s.name = "no link loss: never trips";
        s.event = E::None;
        s.expect_trip = false;
        s.t_end = 60;
        add(s);
        s.name = "'Radio Failsafe Cleared' text alone: never trips";
        s.event = E::ClearedTextOnly;
        add(s);
    }
    // O. wind
    for (double w : {0.6, 1.5}) {
        Settings s;
        s.name = "steady push " + fx(w) + " m/s^2 during the failsafe, 3.5 m";
        s.wind = w;
        s.start_alt = 3.5;
        add(s);
    }
    // S. a slow computer: LOOK takes about 15 ms here and 270-340 ms on the Pi 5
    for (std::string f : {"plain", "pool", "mixed"}) {
        Settings s;
        s.name = "Pi-speed CPU (x20), floor " + f + ", radio lost at 3.5 m";
        s.floor = f;
        s.start_alt = 3.5;
        s.cpu_factor = 20.0;
        add(s);
    }
    {
        Settings s;
        s.name = "Pi-speed CPU (x20), flying 2 m/s, pilot fights with RTL after 3 s";
        s.cpu_factor = 20.0;
        s.cruise = cv::Vec2d(2, 0);
        s.restore_after = 3.0;
        s.fight = {"RTL", "STABILIZE"};
        add(s);
        s.name = "Pi-speed CPU (x20), pilot hands over in GUIDED at 2.5 m, ceiling 3.3 m";
        s.restore_after = -1;
        s.fight.clear();
        s.cruise = cv::Vec2d(0, 0);
        s.event = Settings::Event::PilotGuided;
        s.start_alt = 2.5;
        s.ceiling = 3.3;
        s.expect_trip = false;
        add(s);
    }
    // T. no position estimate (indoors, no GPS): GUIDED_NOGPS, never climb, keep off the pool
    for (std::string f : {"pool", "pool_middle"}) {
        for (double h : {1.5, 2.5, 3.5}) {
            Settings s;
            s.name = "NO POSITION, floor " + f + ", radio lost at " + fx(h) + " m";
            s.position_ok = false;
            s.pilot_mode = "ALT_HOLD";
            s.floor = f;
            s.start_alt = h;
            s.ceiling = h + 0.6;
            add(s);
        }
    }
    {
        Settings s;
        s.name = "NO POSITION, drifting 0.6 m/s toward the pool, radio lost at 2.5 m";
        s.position_ok = false;
        s.pilot_mode = "ALT_HOLD";
        s.floor = "pool_ahead";
        s.cruise = cv::Vec2d(0.6, 0);
        s.start_alt = 2.5;
        add(s);
        s.name = "NO POSITION, plain floor, radio lost at 2 m";
        s.floor = "plain";
        s.cruise = cv::Vec2d(0, 0);
        s.start_alt = 2.0;
        add(s);
        s.name = "NO POSITION, pool below, rangefinder dead, radio lost at 2.5 m";
        s.floor = "pool";
        s.range_fault = RangeFault::Dead;
        s.start_alt = 2.5;
        add(s);
        s.name = "NO POSITION, climbing 0.8 m/s at the loss, 0.9 m under the ceiling";
        s.range_fault = RangeFault::None;
        s.floor = "plain";
        s.start_alt = 2.0;
        s.climb_at_event = 0.8;
        s.ceiling = 2.9;
        add(s);
        s.name = "NO POSITION, pool below, radio back after 3 s, pilot flips STABILIZE/RTL";
        s.climb_at_event = 0.0;
        s.ceiling = 6.0;
        s.floor = "pool";
        s.start_alt = 2.5;
        s.restore_after = 3.0;
        s.fight = {"STABILIZE", "RTL"};
        add(s);
        s.name = "NO POSITION, pool below, camera dead, radio lost at 2.5 m";
        s.restore_after = -1;
        s.fight.clear();
        s.camera_dead = true;
        add(s);
    }
    // Q. failsafes of another kind: the node follows the flight controller's LAND
    for (double after : {0.5, 6.0, 12.0}) {
        Settings s;
        s.name = "battery failsafe " + fx(after) + " s after the radio loss: follow its LAND";
        s.battery_failsafe_after = after;
        s.start_alt = 3.5;
        add(s);
    }
    // R. on the ground
    {
        Settings s;
        s.name = "radio lost while armed on the ground";
        s.start_alt = 0.0;
        s.event_t = 2.5;
        add(s);
    }
    // P. node restarted in the air
    {
        Settings s;
        s.name = "node (re)started while flying at 3 m, then radio lost";
        s.node_starts_late = true;
        add(s);
        s.name = "node (re)started while flying at 3 m, rangefinder dead, then radio lost";
        s.range_fault = RangeFault::Dead;
        s.ceiling = 3.8;
        add(s);
    }
    return all;
}

std::vector<Settings> fuzz(int n) {
    using E = Settings::Event;
    std::vector<Settings> all;
    std::mt19937 rng(20261212);
    std::uniform_real_distribution<double> u(0.0, 1.0);
    const RangeFault faults[] = {RangeFault::None, RangeFault::None, RangeFault::None, RangeFault::Dead,
                                 RangeFault::DeadAfterLoss, RangeFault::StuckShort, RangeFault::StuckLong,
                                 RangeFault::Infinite, RangeFault::Spikes, RangeFault::Bias, RangeFault::Blind};
    const char *floors[] = {"plain", "plain", "pool", "rocks", "cables", "clutter", "mixed"};
    const E events[] = {E::RcLoss, E::RcLoss, E::RcLoss, E::GcsLoss, E::BothLoss, E::PilotGuided};
    for (int i = 0; i < n; ++i) {
        Settings s;
        s.seed = 1000 + i;
        s.start_alt = 0.8 + 4.5 * u(rng);
        s.ceiling = s.start_alt + 0.5 + 2.5 * u(rng);
        s.pilot_mode = u(rng) < 0.6 ? "LOITER" : (u(rng) < 0.5 ? "STABILIZE" : "ALT_HOLD");
        double speed = u(rng) < 0.5 ? 0.0 : 3.0 * u(rng);
        double angle = 2 * CV_PI * u(rng);
        s.cruise = cv::Vec2d(std::cos(angle), std::sin(angle)) * speed;
        s.climb_at_event = u(rng) < 0.2 ? 0.8 * u(rng) : 0.0;
        if (s.climb_at_event > 0) s.ceiling = std::max(s.ceiling, s.start_alt + 0.9);
        s.event = events[static_cast<int>(u(rng) * 6) % 6];
        s.range_fault = faults[static_cast<int>(u(rng) * 11) % 11];
        s.range_fault_value = s.range_fault == RangeFault::Bias ? (u(rng) - 0.5) * 2.0
                              : s.range_fault == RangeFault::StuckLong ? 7.4 : 0.28 + 1.5 * u(rng);
        s.floor = floors[static_cast<int>(u(rng) * 7) % 7];
        s.camera_dead = u(rng) < 0.08;
        s.position_ok = u(rng) > 0.08;
        if (!s.position_ok) s.pilot_mode = "ALT_HOLD";
        s.ekf_drift_z = u(rng) < 0.15 ? (u(rng) - 0.5) * 0.2 : 0.0;
        s.wind = u(rng) < 0.2 ? 1.5 * u(rng) : 0.0;
        s.mode_latency = 0.05 + 0.5 * u(rng) * u(rng);
        if (u(rng) < 0.25 && s.event != E::PilotGuided) {
            s.restore_after = 1.0 + 15.0 * u(rng);
            s.fight = {"STABILIZE", "LOITER", "RTL", "ALT_HOLD"};
        }
        s.expect_trip = s.event != E::PilotGuided;
        // a ground station back within the Pi's 2 s is not a loss: keep it away longer
        if (s.event == E::GcsLoss && s.restore_after > 0) s.restore_after = std::max(s.restore_after, 3.0);
        if (s.event == E::PilotGuided && !s.position_ok) s.event = E::RcLoss, s.expect_trip = true;
        char name[200];
        std::snprintf(name, sizeof name,
                      "fuzz %03d: %s at %.1f m (ceiling %.1f), %s, v %.1f, climb %.1f, range %d, floor %s%s%s",
                      i, s.event == E::PilotGuided ? "GUIDED hand-over" : s.event == E::GcsLoss ? "GCS lost"
                         : s.event == E::BothLoss ? "both lost" : "radio lost",
                      s.start_alt, s.ceiling, s.pilot_mode.c_str(), speed, s.climb_at_event,
                      static_cast<int>(s.range_fault), s.floor.c_str(), s.position_ok ? "" : ", no position",
                      s.restore_after > 0 ? ", link back + pilot fights" : "");
        s.name = name;
        all.push_back(s);
    }
    return all;
}

}  // namespace sim

int main(int argc, char **argv) {
    bool verbose = false;
    std::string filter;
    int fuzz_n = 0;
    bool only_fuzz = false;
    bool quick = false;   // one or two of each kind: what colcon test runs
    int shard = 0, shards = 1;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--frame" && i + 5 < argc) {   // --frame FLOOR X Y Z OUT
            sim::Settings s;
            s.floor = argv[i + 1];
            sim::Run r(s);
            r.dump(std::atof(argv[i + 2]), std::atof(argv[i + 3]), std::atof(argv[i + 4]), 0.3, argv[i + 5]);
            return 0;
        }
        if (a == "-v") verbose = true;
        else if (a == "-k" && i + 1 < argc) filter = argv[++i];
        else if (a == "--fuzz" && i + 1 < argc) fuzz_n = std::atoi(argv[++i]);
        else if (a == "--only-fuzz") only_fuzz = true;
        else if (a == "--quick") quick = true;
        else if (a == "--shard" && i + 2 < argc) { shard = std::atoi(argv[++i]); shards = std::atoi(argv[++i]); }
    }
    std::vector<sim::Settings> list;
    if (!only_fuzz) list = sim::scenarios();
    if (fuzz_n > 0) {
        auto more = sim::fuzz(fuzz_n);
        list.insert(list.end(), more.begin(), more.end());
    }
    // colcon test on the Pi runs these (LOOK is about 20 times slower there than on a PC)
    const std::vector<std::string> quick_set = {
        "radio lost, hover 3.0 m, STABILIZE", "radio lost, flying 3.0 m/s dir (1.0,0.0)",
        "pilot keeps selecting RTL", "rangefinder stuck at 0.30 m, radio lost at 3.5",
        "floor pool, radio lost at 3.0", "pilot hands over in GUIDED at 2.5 m, ceiling 3.3 m",
        "battery failsafe 6.0", "no link loss: never trips"};
    int run = 0, failed = 0, index = -1;
    for (auto &s : list) {
        ++index;
        if (index % shards != shard) continue;
        if (!filter.empty() && s.name.find(filter) == std::string::npos) continue;
        if (quick && std::none_of(quick_set.begin(), quick_set.end(), [&](const std::string &q) {
                return s.name.find(q) != std::string::npos; })) continue;
        ++run;
        sim::Run r(s);
        sim::Result result = r.go(verbose);
        bool ok = result.failures.empty();
        if (!ok) ++failed;
        std::printf("%s  %-100s latch %6.1f  take-over %5.2f m  max climb %+5.2f  landed %6.1f %s (%.1fs)\n",
                    ok ? "PASS" : "FAIL", result.name.c_str(), result.latch_t, result.takeover_z,
                    result.max_climb, result.landed_t, result.landed_how.c_str(), result.wall_s);
        for (auto &f : result.failures) std::printf("        !! %s\n", f.c_str());
        if (verbose) {
            for (auto &n : result.notes) std::printf("        .. %s\n", n.c_str());
            std::string states;
            for (auto &st : result.states) states += st + " ";
            std::printf("        states: %s\n", states.c_str());
        }
        std::fflush(stdout);
    }
    std::printf("\n%d scenarios, %d passed, %d failed\n", run, run - failed, failed);
    return failed == 0 ? 0 : 1;
}
