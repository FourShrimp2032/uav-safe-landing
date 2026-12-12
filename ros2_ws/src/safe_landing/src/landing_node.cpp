#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <cv_bridge/cv_bridge.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <mavros_msgs/msg/attitude_target.hpp>
#include <mavros_msgs/msg/extended_state.hpp>
#include <mavros_msgs/msg/mavlink.hpp>
#include <mavros_msgs/msg/status_text.hpp>
#include <mavros_msgs/msg/state.hpp>
#include <mavros_msgs/srv/command_bool.hpp>
#include <mavros_msgs/srv/command_long.hpp>
#include <mavros_msgs/srv/set_mode.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/string.hpp>

#include "safe_landing/feel.hpp"
#include "safe_landing/geometry.hpp"
#include "safe_landing/link_failsafe.hpp"
#include "safe_landing/look.hpp"
#include "safe_landing/motion.hpp"

namespace safe_landing {

namespace {

enum class State {
    WaitFcu, Takeoff, WaitOffboard, GotoMission, Look, Move, Confirm,
    Descend, Land, GoAround, Rtl, ForcedLand, Done,
    Brake,      // link lost: stop in LOITER first, then search from where it stopped
    NoPosLand   // link lost and no position estimate: GUIDED_NOGPS, keep off blue, descend
};

const char *state_name(State state) {
    switch (state) {
        case State::WaitFcu: return "WAIT_FCU";
        case State::Takeoff: return "TAKEOFF";
        case State::WaitOffboard: return "WAIT_OFFBOARD";
        case State::GotoMission: return "GOTO_MISSION";
        case State::Look: return "LOOK";
        case State::Move: return "MOVE";
        case State::Confirm: return "CONFIRM";
        case State::Descend: return "DESCEND";
        case State::Land: return "LAND";
        case State::GoAround: return "GO_AROUND";
        case State::Rtl: return "RTL";
        case State::ForcedLand: return "FORCED_LAND";
        case State::Done: return "DONE";
        case State::Brake: return "BRAKE";
        case State::NoPosLand: return "NOPOS_LAND";
    }
    return "UNKNOWN";
}

bool is_offboard_state(State state) {
    return state == State::GotoMission || state == State::Look ||
           state == State::Move || state == State::Confirm ||
           state == State::Descend || state == State::GoAround;
}

std::string fixed(double value, int places) {
    std::ostringstream output;
    output << std::fixed << std::setprecision(places) << value;
    return output.str();
}

std::string json_string(const std::string &value) {
    std::ostringstream output;
    output << '"';
    for (unsigned char character : value) {
        if (character == '"' || character == '\\') {
            output << '\\' << character;
        } else if (character == '\n') {
            output << "\\n";
        } else if (character == '\r') {
            output << "\\r";
        } else if (character == '\t') {
            output << "\\t";
        } else if (character < 0x20) {
            output << "\\u" << std::hex << std::setw(4) << std::setfill('0')
                   << static_cast<int>(character) << std::dec;
        } else {
            output << character;
        }
    }
    output << '"';
    return output.str();
}

std::string json_number(double value, int places) {
    if (!std::isfinite(value)) {
        return "null";
    }
    return fixed(value, places);
}

std::string expand_home(const std::string &path) {
    if (path.empty() || path[0] != '~') {
        return path;
    }
    const char *home = std::getenv("HOME");
    if (home == nullptr || (path.size() > 1 && path[1] != '/')) {
        return path;
    }
    return std::string(home) + path.substr(1);
}

std::string timestamp() {
    std::time_t now = std::time(nullptr);
    std::tm local_time = *std::localtime(&now);
    char buffer[32];
    std::strftime(buffer, sizeof(buffer), "%Y%m%d_%H%M%S", &local_time);
    return buffer;
}

struct WorldBlob {
    double x;
    double y;
    double radius;
};

struct SlopeHint {
    double x;
    double y;
    double uphill_x;
    double uphill_y;
};

struct Event {
    double time;
    std::string from;
    std::string to;
    std::string why;
};

struct ImagePose {
    Rotation rotation;
    Point3 position;
};

}

class SafeLandingNode : public rclcpp::Node {
public:
    SafeLandingNode();
    ~SafeLandingNode() override;

private:
    double now_seconds() const;
    double in_state() const;
    double yaw() const;
    double agl() const;
    double horizontal_distance(cv::Point2d point) const;
    bool camera_ok() const;
    bool ranges_ok() const;
    bool feeling() const;
    void change_state(State next, const std::string &why = "");
    void request_mode(const std::string &mode);
    void request_arm();
    std::optional<double> valid_range(const sensor_msgs::msg::LaserScan &message) const;

    void on_state(mavros_msgs::msg::State::ConstSharedPtr message);
    void on_extended(mavros_msgs::msg::ExtendedState::ConstSharedPtr message);
    void on_pose(geometry_msgs::msg::PoseStamped::ConstSharedPtr message);
    void on_down(sensor_msgs::msg::LaserScan::ConstSharedPtr message);
    void on_tilt(sensor_msgs::msg::LaserScan::ConstSharedPtr message);
    void on_image(sensor_msgs::msg::Image::ConstSharedPtr message);
    bool on_static_obstacle(cv::Point2d point) const;
    std::vector<cv::Point2d> static_obstacles() const;

    void step();
    void publish_setpoint();
    void wait_fcu();
    void takeoff();
    void wait_offboard();
    void goto_mission();
    void look();
    void move();
    void confirm();
    void descend();
    void land();
    void go_around_state();
    void rtl();
    void forced_land();
    void brake();
    void start_failsafe_plan(const std::string &why);
    void update_speed();
    void beep(bool on);
    void land_without_position(const std::string &why);
    void nopos_land();
    void on_imu(sensor_msgs::msg::Imu::ConstSharedPtr message);
    struct BlueCheck {
        bool fresh = false;      // a picture from the last second
        bool blocked = false;    // blue under the landing circle
        double fraction = 0.0;
        cv::Point2d away;        // unit vector in local ENU, away from the blue
    };
    BlueCheck check_blue(double height) const;
    double cap_z(double z) const;
    void send_mode(const std::string &mode, double now);
    void set_ceiling(const std::string &why);
    std::optional<cv::Point2d> search_viewpoint(const LookResult &result);
    void note_below(const LookResult &result);

    // --- link-loss failsafe ---
    // The watchdog runs on its own callback group and thread, so camera and LOOK
    // work in the default group can never delay it.
    void on_gcs_traffic(mavros_msgs::msg::Mavlink::ConstSharedPtr message);
    void on_joystick(sensor_msgs::msg::Joy::ConstSharedPtr message);
    void on_statustext(mavros_msgs::msg::StatusText::ConstSharedPtr message);
    void fast_tick();
    void engage_failsafe();
    void enforce_failsafe_mode();
    Phase current_phase() const;
    void abort_to_fallback(const std::string &why);
    bool touched_down() const;

    LookResult run_look(const LookParams *override_params = nullptr) const;
    std::vector<WorldBlob> recent_moving(double extra) const;
    void next_target(const std::string &why);
    void start_descent(const std::string &why,
                       std::vector<cv::Point2d> static_bad = {});
    void go_around(const std::string &why);
    void finish(const std::string &outcome);
    void log_row();
    void publish_debug(const LookResult *result,
                       const std::vector<Blob> &blobs = {},
                       std::optional<cv::Point2d> target_uv = std::nullopt);
    void publish_cloud();

    std::string world_;
    std::string log_dir_;
    std::string run_id_;
    bool auto_takeoff_;
    bool use_mission_;
    cv::Point2d mission_;
    cv::Point2d origin_world_;
    double look_alt_;
    double feel_start_agl_;
    double final_agl_;
    double land_commit_agl_;
    double fast_speed_;
    double slow_speed_;
    double yaw_rate_;
    int max_attempts_;
    int max_looks_;
    double final_hold_timeout_;
    double moving_buffer_;
    double static_margin_;
    double slope_block_radius_;
    double camera_timeout_;
    double takeoff_timeout_;
    double range_timeout_;
    Camera camera_;
    Point3 down_offset_;
    Point3 tilt_offset_;
    Point3 down_direction_;
    Point3 tilt_direction_;
    LookParams look_params_;
    FeelParams feel_params_;
    MotionDetector motion_;

    mavros_msgs::msg::State fcu_;
    unsigned char landed_state_ = 0;
    Rotation rotation_ = Rotation::eye();
    std::optional<Point3> position_;
    std::optional<double> home_z_;
    double ground_z_ = 0.0;
    std::optional<Point3> down_hit_;
    double last_down_ = -1e9;
    double last_tilt_ = -1e9;
    cv::Mat image_;
    double image_time_ = -1e9;
    std::optional<ImagePose> image_pose_;
    std::vector<WorldBlob> moving_world_;
    std::vector<cv::Point2d> static_bad_;
    double moving_time_ = -1e9;
    std::optional<cv::Vec4d> setpoint_;
    State state_ = State::WaitFcu;
    double state_time_ = 0.0;
    bool offboard_seen_ = false;
    double offboard_grace_until_ = -1e9;
    double last_request_ = -1e9;
    std::deque<cv::Point2d> queue_;
    std::optional<cv::Point2d> target_;
    std::vector<WorldBlob> bad_spots_;
    std::vector<SlopeHint> slope_hints_;
    std::unique_ptr<GroundFeel> feel_;
    std::optional<FeelResult> feel_result_;
    int attempts_ = 0;
    int looks_ = 0;
    std::optional<double> arrive_time_;
    std::optional<double> hold_time_;
    std::vector<Event> events_;
    std::vector<double> look_times_;
    std::vector<std::string> degraded_;
    bool result_written_ = false;
    int tick_ = 0;
    std::chrono::steady_clock::time_point start_wall_;
    std::ofstream csv_;

    // autopilot flavour and optional pieces
    std::string autopilot_;
    ModeNames modes_;
    bool feel_enabled_ = true;
    double active_look_alt_ = 10.0;   // look height in use; the failsafe may lower it
    double close_look_agl_ = 0.0;     // 0 = off. Else one more LOOK at this height during descent
    double close_rock_factor_ = 2.0;  // the close look only judges the spot below: be more sensitive
    bool close_checked_ = false;
    std::optional<double> close_hold_time_;

    // failsafe configuration
    bool failsafe_enabled_ = true;
    double min_look_agl_ = 4.0;
    double guided_timeout_ = 1.5;
    double engage_deadline_ = 2.0;
    double retry_period_ = 0.3;
    bool brake_first_ = true;          // link lost: LOITER to a stop before searching
    double brake_stop_speed_ = 0.3;    // m/s: counts as stopped
    double brake_max_s_ = 8.0;         // search anyway after this long in LOITER
    double stable_speed_ = 0.2;        // m/s: over the spot this still before descending
    double stable_time_ = 1.5;         // s, for this long
    bool beep_enabled_ = true;
    int beep_aux_function_ = 30;       // ArduPilot aux function: Lost Vehicle Sound
    rclcpp::Client<mavros_msgs::srv::CommandLong>::SharedPtr command_client_;
    bool beeping_ = false;             // fast group only
    std::optional<Point3> speed_ref_pos_;
    double speed_ref_time_ = -1e9;
    double speed_window_start_ = -1e9; // start of the window speed_ was measured over
    double speed_ = 1e9;               // m/s, over the last 0.5 s
    std::optional<double> loiter_since_;
    double brake_wanted_since_ = -1e9;
    std::string failsafe_why_;
    // Never climb above the height the algorithm took over at (pilot hand-over or link
    // loss). Every setpoint is clamped to this. Unset until the algorithm takes over.
    std::optional<double> z_cap_;
    // The same, measured by the rangefinder: if it reads higher above the floor than at the
    // take-over for 5 readings in a row (the height estimate drifted), the ceiling is
    // lowered by that much. Readings more than 3 m off are taken as sensor faults.
    std::optional<double> agl_cap_;
    std::optional<double> range_cap_;
    int range_excess_count_ = 0;
    // Landing radius in use: the configured one, or the fallback after "no spot" in a failsafe.
    double active_radius_ = 1.0;
    double fallback_radius_ = 0.45;
    // No spot in view: fly to another viewpoint at the same height (never higher), at most
    // search_moves_ times, each at most search_step_m_, all within search_radius_m_ of
    // where the search began. Then land on the most open floor seen.
    int max_search_moves_ = 4;
    double search_step_m_ = 1.0;
    double search_radius_m_ = 2.0;
    int search_moves_ = 0;
    std::optional<cv::Point2d> search_origin_;
    std::vector<cv::Point2d> visited_;
    std::optional<cv::Point2d> best_below_;    // most open floor seen in any picture
    double best_below_clearance_ = -1.0;
    double here_below_clearance_ = -1.0;
    bool land_after_goto_ = false;
    // Rangefinder against the height estimate: the local z the body had on the floor (last
    // time it was seen landed and disarmed) gives a second height. When the two disagree for
    // 5 readings in a row (a stuck ultrasonic, say), the rangefinder is not used until they
    // agree again for 5 readings.
    std::optional<double> floor_z_;
    bool range_trusted_ = true;
    int range_disagree_ = 0;
    int range_agree_ = 0;
    bool other_failsafe_handled_ = false;
    // --- link lost without a position estimate (indoors, no GPS / optical flow) ---
    // GUIDED_NOGPS with attitude targets; thrust is a climb rate (0.5 = hold height), and it
    // is never above 0.5, so the drone never climbs. Blue under the landing circle (the
    // pool) makes it hold height and tilt away, then level and look again.
    bool nopos_enabled_ = true;
    std::string nopos_mode_ = "GUIDED_NOGPS";
    double nopos_tilt_rad_ = 6.0 * CV_PI / 180.0;
    double nopos_push_s_ = 1.0;
    double nopos_brake_s_ = 0.6;
    double nopos_settle_s_ = 1.5;
    double nopos_descend_thrust_ = 0.35;
    double nopos_land_below_m_ = 0.8;
    int nopos_max_dodges_ = 6;
    double blue_fraction_ = 0.03;
    int blue_hue_min_ = 95;
    int blue_hue_max_ = 130;
    int blue_sat_min_ = 90;
    int blue_val_min_ = 60;
    enum class NoPosPhase { Check, Push, Brake, Settle, Descend };
    NoPosPhase nopos_phase_ = NoPosPhase::Check;
    double nopos_phase_until_ = 0.0;
    double nopos_check_after_ = 0.0;
    int nopos_dodges_ = 0;
    cv::Point2d nopos_push_dir_;
    double nopos_wanted_since_ = -1e9;
    std::optional<double> raw_range_;
    double raw_range_time_ = -1e9;
    std::optional<Rotation> imu_rotation_;
    double imu_time_ = -1e9;
    std::atomic<bool> have_position_{false};
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Publisher<mavros_msgs::msg::AttitudeTarget>::SharedPtr attitude_pub_;
    bool allow_rtl_ = true;            // false indoors: every fallback is LAND here
    bool never_climb_ = false;         // go-around looks again from the current height
    // The flight controller lands by itself on a lost link (FS_THR_ENABLE / FS_GCS_ENABLE
    // = Land). With this on, the Pi takes that over: LOITER to a stop, then the search.
    // Not after a failsafe of another kind (battery, EKF, ...): then it follows the LAND.
    bool take_over_fc_land_ = true;
    std::vector<std::string> follow_fc_patterns_;
    std::atomic<bool> fc_other_failsafe_{false};
    bool first_request_sent_ = false;  // fast group only
    bool follow_fc_land() const { return !take_over_fc_land_ || fc_other_failsafe_; }
    int sysid_gcs_ = 255;
    unsigned int joystick_msgid_ = 0;
    int ch_gcs_ = -1;
    int ch_joy_ = -1;
    int ch_mav_joy_ = -1;
    std::vector<std::string> failsafe_patterns_;
    std::vector<std::string> failsafe_ignore_;

    // Shared between the default callback group (control thread) and the fast group.
    // Everything else in this class belongs to the control thread alone.
    std::mutex fcu_mutex_;
    mavros_msgs::msg::State fcu_shared_;
    std::mutex mode_mutex_;          // guards the SetMode client and last_request_
    std::atomic<bool> armed_{false};
    std::atomic<bool> failsafe_latched_{false};
    std::atomic<bool> control_engaged_{false};   // control thread has taken over the failsafe
    std::mutex failsafe_info_mutex_;
    std::string failsafe_reason_;
    double failsafe_time_ = 0.0;
    std::unique_ptr<LinkWatchdog> watchdog_;     // fast group only
    double fast_last_request_ = -1e9;            // fast group only
    double armed_since_ = -1.0;                  // fast group only
    bool warned_unseen_ = false;                 // fast group only

    // Control thread's side of the failsafe.
    bool failsafe_engaged_ = false;
    double guided_wanted_since_ = -1e9;
    double enforce_last_request_ = -1e9;
    std::atomic<int> heard_after_latch_{0};

    rclcpp::CallbackGroup::SharedPtr fast_group_;
    rclcpp::TimerBase::SharedPtr fast_timer_;
    rclcpp::Subscription<mavros_msgs::msg::Mavlink>::SharedPtr mavlink_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
    rclcpp::Subscription<mavros_msgs::msg::StatusText>::SharedPtr statustext_sub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr failsafe_pub_;

    rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub_;
    rclcpp::Subscription<mavros_msgs::msg::ExtendedState>::SharedPtr extended_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr down_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr tilt_sub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr setpoint_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
    rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedPtr arm_client_;
    rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr mode_client_;
    rclcpp::TimerBase::SharedPtr timer_;
};

namespace {

Point3 parameter_point(const std::vector<double> &values, const std::string &name) {
    if (values.size() != 3) {
        throw std::invalid_argument(name + " must contain exactly three numbers");
    }
    return Point3(values[0], values[1], values[2]);
}

}

SafeLandingNode::SafeLandingNode()
    : rclcpp::Node("safe_landing"),
      camera_(intrinsics_from_fov(1280, 720, 102.0 * CV_PI / 180.0)),
      motion_(MotionParams()) {
    world_ = declare_parameter<std::string>("world", "unknown");
    auto_takeoff_ = declare_parameter<bool>("auto_takeoff", true);
    use_mission_ = declare_parameter<bool>("use_mission_point", true);
    mission_.x = declare_parameter<double>("mission_x", 0.0);
    mission_.y = declare_parameter<double>("mission_y", 0.0);
    origin_world_.x = declare_parameter<double>("spawn_x", 0.0);
    origin_world_.y = declare_parameter<double>("spawn_y", 0.0);
    look_alt_ = declare_parameter<double>("look_altitude_m", 10.0);
    feel_start_agl_ = declare_parameter<double>("feel_start_agl_m", 5.0);
    final_agl_ = declare_parameter<double>("final_agl_m", 1.5);
    land_commit_agl_ = declare_parameter<double>("land_commit_agl_m", 0.7);
    fast_speed_ = declare_parameter<double>("descent_speed_fast", 1.0);
    slow_speed_ = declare_parameter<double>("descent_speed_slow", 0.4);
    yaw_rate_ = declare_parameter<double>("yaw_rate_deg_s", 45.0) * CV_PI / 180.0;
    max_attempts_ = declare_parameter<int>("max_attempts", 3);
    max_looks_ = declare_parameter<int>("max_looks", 8);
    final_hold_timeout_ = declare_parameter<double>("final_hold_timeout_s", 10.0);
    moving_buffer_ = declare_parameter<double>("moving_buffer_m", 1.5);
    static_margin_ = declare_parameter<double>("static_margin_m", 0.5);
    slope_block_radius_ = declare_parameter<double>("slope_block_radius_m", 4.0);
    log_dir_ = expand_home(declare_parameter<std::string>("log_dir", "~/landing_logs"));

    int camera_width = declare_parameter<int>("camera_width", 1280);
    int camera_height = declare_parameter<int>("camera_height", 720);
    double camera_fov = declare_parameter<double>("camera_hfov_deg", 102.0);
    Point3 camera_offset = parameter_point(
        declare_parameter<std::vector<double>>("camera_offset", {0.05, 0.0, -0.06}),
        "camera_offset");
    camera_ = Camera(intrinsics_from_fov(camera_width, camera_height,
                                        camera_fov * CV_PI / 180.0), camera_offset);
    camera_timeout_ = declare_parameter<double>("camera_timeout_s", 5.0);
    takeoff_timeout_ = declare_parameter<double>("takeoff_timeout_s", 180.0);
    down_offset_ = parameter_point(
        declare_parameter<std::vector<double>>("range_down_offset", {-0.03, 0.0, -0.06}),
        "range_down_offset");
    tilt_offset_ = parameter_point(
        declare_parameter<std::vector<double>>("range_tilt_offset", {0.0, 0.0, -0.06}),
        "range_tilt_offset");
    down_direction_ = beam_direction(0.0);
    tilt_direction_ = beam_direction(declare_parameter<double>("range_tilt_deg", 15.0));
    range_timeout_ = declare_parameter<double>("range_timeout_s", 0.5);

    look_params_.required_radius_m = declare_parameter<double>("required_radius_m", 1.0);
    look_params_.clearance_credit_m = declare_parameter<double>("clearance_credit_m", 3.0);
    look_params_.edge_threshold = declare_parameter<double>("look_edge_threshold", 6.0);
    look_params_.bad_cell_fraction = declare_parameter<double>("look_bad_cell_fraction", 0.10);
    feel_params_.check_radius_m = declare_parameter<double>("feel_check_radius_m", 1.3);
    feel_params_.bump_radius_m = look_params_.required_radius_m;
    feel_params_.max_slope_deg = declare_parameter<double>("max_slope_deg", 10.0);
    feel_params_.bump_threshold_m = declare_parameter<double>("bump_threshold_m", 0.12);
    feel_params_.min_points = declare_parameter<int>("feel_min_points", 80);

    // --- autopilot flavour ---
    autopilot_ = declare_parameter<std::string>("autopilot", "px4");
    modes_ = mode_names(autopilot_);
    feel_enabled_ = declare_parameter<bool>("feel_enabled", true);
    close_look_agl_ = declare_parameter<double>("close_look_agl_m", 0.0);
    close_rock_factor_ = declare_parameter<double>("close_look_rock_texture_factor", 2.0);
    {
        // summer: the original green/brown rules. bare: dirt, concrete, indoor floors.
        // auto: summer when the view is mostly vegetation, else bare. See look_bare.cpp.
        std::string ground = declare_parameter<std::string>("look_ground", "summer");
        if (ground == "bare") {
            look_params_.ground = LookParams::Ground::Bare;
        } else if (ground == "auto") {
            look_params_.ground = LookParams::Ground::Auto;
        } else {
            if (ground != "summer") {
                RCLCPP_WARN(get_logger(), "look_ground '%s' unknown, using summer", ground.c_str());
            }
            look_params_.ground = LookParams::Ground::Summer;
        }
        look_params_.bare_min_object_m =
            declare_parameter<double>("bare_min_object_m", look_params_.bare_min_object_m);
        look_params_.bare_rock_min_m =
            declare_parameter<double>("bare_rock_min_m", look_params_.bare_rock_min_m);
        look_params_.bare_rock_texture_factor = declare_parameter<double>(
            "bare_rock_texture_factor", look_params_.bare_rock_texture_factor);
        look_params_.bare_cable_contrast =
            declare_parameter<double>("bare_cable_contrast", look_params_.bare_cable_contrast);
    }
    active_look_alt_ = look_alt_;
    active_radius_ = look_params_.required_radius_m;
    if (autopilot_ == "ardupilot" && auto_takeoff_) {
        RCLCPP_WARN(get_logger(), "auto_takeoff needs PX4 offboard arming; ignored for ArduPilot");
        auto_takeoff_ = false;
    }

    // --- link-loss failsafe ---
    failsafe_enabled_ = declare_parameter<bool>("failsafe_enabled", true);
    min_look_agl_ = declare_parameter<double>("failsafe_min_look_agl_m", 4.0);
    guided_timeout_ = declare_parameter<double>("failsafe_guided_timeout_s", 1.5);
    engage_deadline_ = declare_parameter<double>("failsafe_engage_deadline_s", 2.0);
    retry_period_ = declare_parameter<double>("failsafe_retry_s", 0.3);
    brake_first_ = declare_parameter<bool>("failsafe_brake_first", true);
    brake_stop_speed_ = declare_parameter<double>("failsafe_brake_stop_speed_mps", 0.3);
    brake_max_s_ = declare_parameter<double>("failsafe_brake_max_s", 8.0);
    stable_speed_ = declare_parameter<double>("target_stable_speed_mps", 0.2);
    stable_time_ = declare_parameter<double>("target_stable_s", 1.5);
    beep_enabled_ = declare_parameter<bool>("failsafe_beep", true);
    beep_aux_function_ = declare_parameter<int>("failsafe_beep_aux_function", 30);
    allow_rtl_ = declare_parameter<bool>("allow_rtl", true);
    never_climb_ = declare_parameter<bool>("never_climb", false);
    fallback_radius_ = declare_parameter<double>("failsafe_fallback_radius_m", 0.45);
    nopos_enabled_ = declare_parameter<bool>("nopos_enabled", true);
    nopos_mode_ = declare_parameter<std::string>("nopos_mode", "GUIDED_NOGPS");
    nopos_tilt_rad_ = declare_parameter<double>("nopos_tilt_deg", 6.0) * CV_PI / 180.0;
    nopos_push_s_ = declare_parameter<double>("nopos_push_s", 1.0);
    nopos_brake_s_ = declare_parameter<double>("nopos_brake_s", 0.6);
    nopos_settle_s_ = declare_parameter<double>("nopos_settle_s", 1.5);
    nopos_descend_thrust_ = std::min(0.5, declare_parameter<double>("nopos_descend_thrust", 0.35));
    nopos_land_below_m_ = declare_parameter<double>("nopos_land_below_m", 0.8);
    nopos_max_dodges_ = declare_parameter<int>("nopos_max_dodges", 6);
    blue_fraction_ = declare_parameter<double>("blue_fraction", 0.03);
    blue_hue_min_ = declare_parameter<int>("blue_hue_min", 95);
    blue_hue_max_ = declare_parameter<int>("blue_hue_max", 130);
    blue_sat_min_ = declare_parameter<int>("blue_sat_min", 90);
    blue_val_min_ = declare_parameter<int>("blue_val_min", 60);
    max_search_moves_ = declare_parameter<int>("search_moves", 4);
    search_step_m_ = declare_parameter<double>("search_step_m", 1.0);
    search_radius_m_ = declare_parameter<double>("search_radius_m", 2.0);
    take_over_fc_land_ = declare_parameter<bool>("failsafe_take_over_fc_land", true);
    follow_fc_patterns_ = declare_parameter<std::vector<std::string>>(
        "failsafe_follow_fc_patterns",
        {"Battery", "battery", "EKF", "Crash", "Vibration", "Fence", "Terrain"});
    sysid_gcs_ = declare_parameter<int>("failsafe_gcs_sysid", 255);
    double gcs_timeout = declare_parameter<double>("failsafe_gcs_timeout_s", 2.0);
    std::string joystick_topic = declare_parameter<std::string>("failsafe_joystick_topic", "");
    double joystick_timeout = declare_parameter<double>("failsafe_joystick_timeout_s", 1.0);
    int mav_joystick_msgid = declare_parameter<int>("failsafe_mavlink_joystick_msgid", 0);
    double mav_joystick_timeout =
        declare_parameter<double>("failsafe_mavlink_joystick_timeout_s", 1.0);
    std::string mavlink_topic =
        declare_parameter<std::string>("failsafe_mavlink_topic", "/mavros/mavlink_source");
    std::string statustext_topic =
        declare_parameter<std::string>("failsafe_statustext_topic", "/mavros/statustext/recv");
    failsafe_patterns_ = declare_parameter<std::vector<std::string>>(
        "failsafe_statustext_patterns", {"GCS Failsafe", "Radio Failsafe"});
    failsafe_ignore_ = declare_parameter<std::vector<std::string>>(
        "failsafe_statustext_ignore", {"Cleared", "Clear"});
    joystick_msgid_ = static_cast<unsigned int>(std::max(mav_joystick_msgid, 0));

    std::vector<LinkChannelConfig> channels;
    if (gcs_timeout > 0.0) {
        ch_gcs_ = static_cast<int>(channels.size());
        channels.push_back({"ground station heartbeat", gcs_timeout});
    }
    if (!joystick_topic.empty() && joystick_timeout > 0.0) {
        ch_joy_ = static_cast<int>(channels.size());
        channels.push_back({"joystick", joystick_timeout});
    }
    if (mav_joystick_msgid > 0 && mav_joystick_timeout > 0.0) {
        ch_mav_joy_ = static_cast<int>(channels.size());
        channels.push_back({"joystick (MAVLink)", mav_joystick_timeout});
    }
    watchdog_ = std::make_unique<LinkWatchdog>(channels);

    auto sensor_qos = rclcpp::SensorDataQoS();
    // Link watching runs on its own callback group. With the multi-threaded
    // executor in main(), a slow camera frame or LOOK search in the default
    // group cannot delay it.
    fast_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions fast_options;
    fast_options.callback_group = fast_group_;
    state_sub_ = create_subscription<mavros_msgs::msg::State>(
        "/mavros/state", sensor_qos,
        std::bind(&SafeLandingNode::on_state, this, std::placeholders::_1), fast_options);
    if (failsafe_enabled_) {
        if (ch_gcs_ >= 0 || ch_mav_joy_ >= 0) {
            mavlink_sub_ = create_subscription<mavros_msgs::msg::Mavlink>(
                mavlink_topic, sensor_qos,
                std::bind(&SafeLandingNode::on_gcs_traffic, this, std::placeholders::_1),
                fast_options);
        }
        if (ch_joy_ >= 0) {
            joy_sub_ = create_subscription<sensor_msgs::msg::Joy>(
                joystick_topic, sensor_qos,
                std::bind(&SafeLandingNode::on_joystick, this, std::placeholders::_1),
                fast_options);
        }
        // Best effort: MAVROS publishes STATUSTEXT best effort, and a reliable subscription
        // gets nothing from it ("incompatible QoS" in the log). Best effort also takes a
        // reliable publisher.
        statustext_sub_ = create_subscription<mavros_msgs::msg::StatusText>(
            statustext_topic, rclcpp::QoS(50).best_effort(),
            std::bind(&SafeLandingNode::on_statustext, this, std::placeholders::_1),
            fast_options);
        failsafe_pub_ = create_publisher<std_msgs::msg::String>(
            "/landing/failsafe", rclcpp::QoS(1).reliable().transient_local());
        fast_timer_ = create_timer(
            std::chrono::milliseconds(declare_parameter<int>("failsafe_period_ms", 10)),
            std::bind(&SafeLandingNode::fast_tick, this), fast_group_);
    }
    extended_sub_ = create_subscription<mavros_msgs::msg::ExtendedState>(
        "/mavros/extended_state", sensor_qos,
        std::bind(&SafeLandingNode::on_extended, this, std::placeholders::_1));
    pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/mavros/local_position/pose", sensor_qos,
        std::bind(&SafeLandingNode::on_pose, this, std::placeholders::_1));
    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
        "/landing/camera/image", sensor_qos,
        std::bind(&SafeLandingNode::on_image, this, std::placeholders::_1));
    down_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "/landing/range_down/scan", sensor_qos,
        std::bind(&SafeLandingNode::on_down, this, std::placeholders::_1));
    tilt_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "/landing/range_tilt/scan", sensor_qos,
        std::bind(&SafeLandingNode::on_tilt, this, std::placeholders::_1));
    setpoint_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
        "/mavros/setpoint_position/local", 10);
    status_pub_ = create_publisher<std_msgs::msg::String>("/landing/status", 10);
    debug_pub_ = create_publisher<sensor_msgs::msg::Image>("/landing/debug/look", 2);
    cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        "/landing/debug/feel_points", 2);
    arm_client_ = create_client<mavros_msgs::srv::CommandBool>("/mavros/cmd/arming");
    mode_client_ = create_client<mavros_msgs::srv::SetMode>("/mavros/set_mode");
    attitude_pub_ = create_publisher<mavros_msgs::msg::AttitudeTarget>(
        "/mavros/setpoint_raw/attitude", 10);
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        "/mavros/imu/data", rclcpp::SensorDataQoS(),
        std::bind(&SafeLandingNode::on_imu, this, std::placeholders::_1));
    command_client_ = create_client<mavros_msgs::srv::CommandLong>("/mavros/cmd/command");

    std::filesystem::create_directories(log_dir_);
    run_id_ = world_ + "_" + timestamp();
    csv_.open(std::filesystem::path(log_dir_) / (run_id_ + "_log.csv"));
    if (!csv_) {
        throw std::runtime_error("cannot open landing CSV log");
    }
    csv_ << "t,state,x,y,z,yaw,agl,target_x,target_y,feel_points,feel_sectors,"
            "slope_deg,bumps,moving,camera_ok,ranges_ok,mode,armed,failsafe\n";
    start_wall_ = std::chrono::steady_clock::now();
    state_time_ = now_seconds();
    timer_ = create_timer(std::chrono::milliseconds(50),
                          std::bind(&SafeLandingNode::step, this));
    RCLCPP_INFO(get_logger(), "safe_landing ready, world=%s, logs in %s",
                world_.c_str(), log_dir_.c_str());
}

SafeLandingNode::~SafeLandingNode() {
    csv_.close();
}

double SafeLandingNode::now_seconds() const {
    return get_clock()->now().seconds();
}

double SafeLandingNode::in_state() const {
    return now_seconds() - state_time_;
}

double SafeLandingNode::yaw() const {
    return rot_yaw(rotation_);
}

double SafeLandingNode::agl() const {
    if (!position_) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    if (range_trusted_ && down_hit_ && now_seconds() - last_down_ < range_timeout_) {
        return (*position_)[2] - (*down_hit_)[2];
    }
    if (floor_z_) {
        return (*position_)[2] - *floor_z_;
    }
    return (*position_)[2] - ground_z_;
}

double SafeLandingNode::horizontal_distance(cv::Point2d point) const {
    return std::hypot((*position_)[0] - point.x, (*position_)[1] - point.y);
}

bool SafeLandingNode::camera_ok() const {
    return !image_.empty() && now_seconds() - image_time_ < camera_timeout_;
}

bool SafeLandingNode::ranges_ok() const {
    return now_seconds() - last_down_ < range_timeout_ &&
           now_seconds() - last_tilt_ < range_timeout_;
}

bool SafeLandingNode::feeling() const {
    return feel_ && state_ == State::Descend &&
           agl() < feel_start_agl_ + 0.5;
}

void SafeLandingNode::change_state(State next, const std::string &why) {
    RCLCPP_INFO(get_logger(), "%s -> %s %s", state_name(state_), state_name(next), why.c_str());
    double time = now_seconds();
    events_.push_back({std::round(time * 100.0) / 100.0,
                       state_name(state_), state_name(next), why});
    state_ = next;
    state_time_ = time;
}

void SafeLandingNode::request_mode(const std::string &mode) {
    if (fcu_.mode == mode) {
        return;
    }
    std::lock_guard<std::mutex> lock(mode_mutex_);
    if (now_seconds() - last_request_ <= 1.0 || !mode_client_->service_is_ready()) {
        return;
    }
    auto request = std::make_shared<mavros_msgs::srv::SetMode::Request>();
    request->custom_mode = mode;
    mode_client_->async_send_request(request);
    last_request_ = now_seconds();
}

void SafeLandingNode::request_arm() {
    if (fcu_.armed) {
        return;
    }
    std::lock_guard<std::mutex> lock(mode_mutex_);
    if (now_seconds() - last_request_ <= 1.0 || !arm_client_->service_is_ready()) {
        return;
    }
    auto request = std::make_shared<mavros_msgs::srv::CommandBool::Request>();
    request->value = true;
    arm_client_->async_send_request(request);
    last_request_ = now_seconds();
}

std::optional<double> SafeLandingNode::valid_range(
    const sensor_msgs::msg::LaserScan &message) const {
    if (message.ranges.empty()) {
        return std::nullopt;
    }
    double range = message.ranges[0];
    if (!std::isfinite(range) || range < message.range_min || range > message.range_max) {
        return std::nullopt;
    }
    return range;
}

void SafeLandingNode::on_state(mavros_msgs::msg::State::ConstSharedPtr message) {
    // Runs on the fast callback group; the control thread copies it in step().
    armed_ = message->armed;
    std::lock_guard<std::mutex> lock(fcu_mutex_);
    fcu_shared_ = *message;
}

void SafeLandingNode::on_extended(
    mavros_msgs::msg::ExtendedState::ConstSharedPtr message) {
    landed_state_ = message->landed_state;
}

void SafeLandingNode::on_pose(geometry_msgs::msg::PoseStamped::ConstSharedPtr message) {
    const auto &position = message->pose.position;
    const auto &orientation = message->pose.orientation;
    position_ = Point3(position.x, position.y, position.z);
    rotation_ = quat_to_rot(orientation.x, orientation.y, orientation.z, orientation.w);
    have_position_ = true;
    if (!home_z_) {
        home_z_ = position.z;
        ground_z_ = position.z;
    }
    if (!armed_ && landed_state_ == 1) {
        floor_z_ = position.z;
    }
}

void SafeLandingNode::on_down(sensor_msgs::msg::LaserScan::ConstSharedPtr message) {
    last_down_ = now_seconds();
    std::optional<double> range = valid_range(*message);
    if (range) {
        raw_range_ = *range;   // straight down, also without a position estimate
        raw_range_time_ = now_seconds();
    }
    if (!range || !position_) {
        down_hit_.reset();
        return;
    }
    down_hit_ = beam_hit(*range, rotation_, *position_, down_offset_, down_direction_);
    if (floor_z_) {
        double by_range = (*position_)[2] - (*down_hit_)[2];
        double by_estimate = (*position_)[2] - *floor_z_;
        bool agree = std::abs(by_range - by_estimate) <= std::max(0.8, 0.25 * by_estimate);
        range_disagree_ = agree ? 0 : range_disagree_ + 1;
        range_agree_ = agree ? range_agree_ + 1 : 0;
        if (range_trusted_ && range_disagree_ >= 5) {
            range_trusted_ = false;
            RCLCPP_WARN(get_logger(), "rangefinder says %.2f m, height estimate %.2f m: not using "
                        "the rangefinder until they agree", by_range, by_estimate);
        } else if (!range_trusted_ && range_agree_ >= 5) {
            range_trusted_ = true;
            RCLCPP_INFO(get_logger(), "rangefinder agrees with the height estimate again");
        }
    }
    if (!range_trusted_) {
        return;
    }
    ground_z_ = 0.9 * ground_z_ + 0.1 * (*down_hit_)[2];
    if (agl_cap_) {
        double excess = ((*position_)[2] - (*down_hit_)[2]) - *agl_cap_;
        range_excess_count_ = (excess > 0.15 && excess < 3.0) ? range_excess_count_ + 1 : 0;
        if (range_excess_count_ >= 5) {
            double cap = (*position_)[2] - excess;
            if (!range_cap_ || cap < *range_cap_) {
                range_cap_ = cap;
                RCLCPP_WARN(get_logger(), "rangefinder: %.2f m higher above the floor than at the "
                            "take-over: lowering the ceiling to %.2f m (local z)", excess, cap);
            }
        }
    }
    if (feeling()) {
        feel_->add_point((*down_hit_)[0], (*down_hit_)[1], (*down_hit_)[2]);
    }
}

void SafeLandingNode::on_tilt(sensor_msgs::msg::LaserScan::ConstSharedPtr message) {
    last_tilt_ = now_seconds();
    std::optional<double> range = valid_range(*message);
    if (!range || !position_ || !feeling()) {
        return;
    }
    Point3 hit = beam_hit(*range, rotation_, *position_, tilt_offset_, tilt_direction_);
    feel_->add_point(hit[0], hit[1], hit[2]);
}

void SafeLandingNode::on_image(sensor_msgs::msg::Image::ConstSharedPtr message) {
    try {
        image_ = cv_bridge::toCvCopy(message, "bgr8")->image;
    } catch (const cv_bridge::Exception &error) {
        RCLCPP_WARN(get_logger(), "Camera conversion failed: %s", error.what());
        return;
    }
    image_time_ = now_seconds();
    if (!position_) {
        return;   // the blue check (no position) needs only the picture
    }
    image_pose_ = ImagePose{rotation_, *position_};
    double height = agl();
    bool watching = (is_offboard_state(state_) && height > final_agl_) ||
                    (state_ == State::Land && height > land_commit_agl_);
    if (!watching) {
        motion_.reset();
        return;
    }
    double gsd = camera_.gsd(height);
    bool descending = state_ == State::Descend || state_ == State::Land;
    std::optional<cv::Point2d> epipole;
    if (descending) {
        epipole = camera_.ground_to_pixel((*position_)[0], (*position_)[1],
                                           ground_z_, rotation_, *position_);
    }
    std::vector<Blob> blobs = motion_.update(image_, gsd, epipole, height);
    moving_world_.clear();
    for (const Blob &blob : blobs) {
        auto point = camera_.pixel_to_ground(blob.u, blob.v, rotation_,
                                              *position_, ground_z_);
        if (!point || (descending && on_static_obstacle(*point))) {
            continue;
        }
        moving_world_.push_back({point->x, point->y, blob.radius_px * gsd});
    }
    if (!moving_world_.empty()) {
        moving_time_ = now_seconds();
    }
    if (descending) {
        publish_debug(nullptr, blobs);
    }
}

bool SafeLandingNode::on_static_obstacle(cv::Point2d point) const {
    double reach = 0.71 * look_params_.cell_m + static_margin_;
    for (const cv::Point2d &obstacle : static_bad_) {
        if (cv::norm(obstacle - point) < reach) {
            return true;
        }
    }
    return false;
}

std::vector<cv::Point2d> SafeLandingNode::static_obstacles() const {
    std::vector<cv::Point2d> obstacles;
    if (!image_pose_ || image_.empty()) {
        return obstacles;
    }
    const ImagePose &pose = *image_pose_;
    double gsd = camera_.gsd(std::max(pose.position[2] - ground_z_, 1.0));
    LookResult result = find_spots(image_, gsd, std::nullopt, {}, look_params_);
    for (int row = 0; row < result.cell_bad.rows; ++row) {
        for (int col = 0; col < result.cell_bad.cols; ++col) {
            if (!result.cell_bad(row, col)) {
                continue;
            }
            double u = (col + 0.5) * result.cell_px;
            double v = (row + 0.5) * result.cell_px;
            auto point = camera_.pixel_to_ground(u, v, pose.rotation,
                                                  pose.position, ground_z_);
            if (point) {
                obstacles.push_back(*point);
            }
        }
    }
    return obstacles;
}

void SafeLandingNode::step() {
    ++tick_;
    {
        std::lock_guard<std::mutex> lock(fcu_mutex_);
        fcu_ = fcu_shared_;
    }
    if (failsafe_latched_ && !failsafe_engaged_) {
        engage_failsafe();
    }
    // A failsafe of another kind (battery, EKF, ...) on the flight controller: its LAND
    // wins, at once (its mode only shows with the next heartbeat).
    if (fc_other_failsafe_ && failsafe_engaged_ && !other_failsafe_handled_ &&
        state_ != State::Done) {
        other_failsafe_handled_ = true;
        if (state_ != State::ForcedLand) {
            change_state(State::ForcedLand, "autopilot failsafe of another kind: following its LAND");
        }
    }
    if (position_ && !setpoint_) {
        setpoint_ = cv::Vec4d((*position_)[0], (*position_)[1], (*position_)[2], yaw());
    }
    update_speed();
    // Once the link is lost the pilot does not get the vehicle back by switching
    // modes (even after reconnecting): enforce_failsafe_mode() overrides that.
    if (!failsafe_latched_ && offboard_seen_ && is_offboard_state(state_) &&
        fcu_.mode != modes_.guided && now_seconds() > offboard_grace_until_) {
        change_state(State::Done, "pilot took over (mode " + fcu_.mode + ")");
        finish("pilot_override");
    }
    switch (state_) {
        case State::WaitFcu: wait_fcu(); break;
        case State::Takeoff: takeoff(); break;
        case State::WaitOffboard: wait_offboard(); break;
        case State::GotoMission: goto_mission(); break;
        case State::Look: look(); break;
        case State::Move: move(); break;
        case State::Confirm: confirm(); break;
        case State::Descend: descend(); break;
        case State::Land: land(); break;
        case State::GoAround: go_around_state(); break;
        case State::Rtl: rtl(); break;
        case State::ForcedLand: forced_land(); break;
        case State::Brake: brake(); break;
        case State::NoPosLand: nopos_land(); break;
        case State::Done: break;
    }
    enforce_failsafe_mode();
    if (fcu_.mode == modes_.guided) {
        offboard_seen_ = true;
    }
    publish_setpoint();
    if (tick_ % 2 == 0) {
        log_row();
    }
}

void SafeLandingNode::publish_setpoint() {
    if (!setpoint_ || state_ == State::Rtl || state_ == State::ForcedLand ||
        state_ == State::Done) {
        return;
    }
    (*setpoint_)[2] = cap_z((*setpoint_)[2]);   // last line of defence: never climb
    geometry_msgs::msg::PoseStamped message;
    message.header.stamp = get_clock()->now();
    message.header.frame_id = "map";
    message.pose.position.x = (*setpoint_)[0];
    message.pose.position.y = (*setpoint_)[1];
    message.pose.position.z = (*setpoint_)[2];
    cv::Vec4d quaternion = yaw_to_quat((*setpoint_)[3]);
    message.pose.orientation.x = quaternion[0];
    message.pose.orientation.y = quaternion[1];
    message.pose.orientation.z = quaternion[2];
    message.pose.orientation.w = quaternion[3];
    setpoint_pub_->publish(message);
}

void SafeLandingNode::wait_fcu() {
    if (fcu_.connected && position_ && in_state() > 2.0) {
        change_state(auto_takeoff_ ? State::Takeoff : State::WaitOffboard);
    }
}

void SafeLandingNode::takeoff() {
    if (!setpoint_ || !home_z_ || !position_) {
        return;
    }
    (*setpoint_)[2] = *home_z_ + look_alt_;
    double wall = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - start_wall_).count();
    if (wall > takeoff_timeout_ && !fcu_.armed) {
        change_state(State::Done, "PX4 did not arm within " +
                     fixed(takeoff_timeout_, 0) + " s");
        finish("no_takeoff");
        return;
    }
    if (in_state() < 2.0) {
        return;
    }
    if (fcu_.mode != modes_.guided) {
        request_mode(modes_.guided);
    } else if (!fcu_.armed) {
        request_arm();
    } else if (std::abs((*position_)[2] - (*setpoint_)[2]) < 0.7) {
        change_state(State::GotoMission, "at " + fixed(look_alt_, 0) + " m");
    }
}

void SafeLandingNode::wait_offboard() {
    if (!position_) {
        return;
    }
    setpoint_ = cv::Vec4d((*position_)[0], (*position_)[1], (*position_)[2], yaw());
    if (fcu_.mode == modes_.guided && fcu_.armed) {
        // Look from the height the pilot handed over at, never higher: measured by the
        // rangefinder, or from the height estimate (see agl()); look altitude only if neither.
        double height = agl();
        if (!std::isfinite(height) || height < 0.3) {
            height = look_alt_;
        }
        home_z_ = (*position_)[2] - height;
        ground_z_ = *home_z_;
        active_look_alt_ = std::min(look_alt_, height);
        set_ceiling("pilot handed over");
        search_origin_ = cv::Point2d((*position_)[0], (*position_)[1]);
        if (!use_mission_) {
            mission_ = cv::Point2d((*position_)[0], (*position_)[1]);
        }
        change_state(State::GotoMission, "pilot handed over");
    }
}

void SafeLandingNode::goto_mission() {
    if (!position_ || !setpoint_) {
        return;
    }
    if (!use_mission_) {
        mission_ = cv::Point2d((*position_)[0], (*position_)[1]);
    }
    setpoint_ = cv::Vec4d(mission_.x, mission_.y, cap_z(ground_z_ + active_look_alt_),
                          (*setpoint_)[3]);
    if (horizontal_distance(mission_) < 0.5 &&
        std::abs((*position_)[2] - (*setpoint_)[2]) < 0.7) {
        if (land_after_goto_) {
            if (horizontal_distance(mission_) < 0.2) {
                abort_to_fallback("over the most open floor seen");
            }
            return;
        }
        change_state(State::Look, "over mission point");
    }
}

void SafeLandingNode::look() {
    if (!position_ || in_state() < 1.0) {
        return;
    }
    if (!camera_ok()) {
        if (in_state() < 1.0 + camera_timeout_) {
            return;
        }
        if (std::find(degraded_.begin(), degraded_.end(), "camera") == degraded_.end()) {
            degraded_.push_back("camera");
        }
        queue_.clear();
        queue_.emplace_back((*position_)[0], (*position_)[1]);
        next_target("DEGRADED: no camera, checking spot below with rangefinders only");
        return;
    }
    if (image_time_ < state_time_ + 1.0) {
        return;
    }
    ++looks_;
    if (looks_ > max_looks_) {
        abort_to_fallback("too many looks without a landing");
        return;
    }
    auto start = std::chrono::steady_clock::now();
    LookResult result = run_look();
    look_times_.push_back(std::chrono::duration<double>(
        std::chrono::steady_clock::now() - start).count());
    queue_.clear();
    for (const Candidate &candidate : result.candidates) {
        auto point = camera_.pixel_to_ground(candidate.u, candidate.v,
                                              image_pose_->rotation,
                                              image_pose_->position, ground_z_);
        if (point) {
            queue_.push_back(*point);
        }
    }
    publish_debug(&result);
    note_below(result);
    active_radius_ = look_params_.required_radius_m;
    std::string relaxed;
    if (queue_.empty() && (failsafe_latched_ || never_climb_) &&
        fallback_radius_ < look_params_.required_radius_m) {
        // No spot as wide as wanted. Landing straight down here may be on what was just
        // rejected, so take the widest gap that still fits the drone.
        LookParams narrow = look_params_;
        narrow.required_radius_m = fallback_radius_;
        LookResult second = run_look(&narrow);
        for (const Candidate &candidate : second.candidates) {
            auto point = camera_.pixel_to_ground(candidate.u, candidate.v,
                                                  image_pose_->rotation,
                                                  image_pose_->position, ground_z_);
            if (point) {
                queue_.push_back(*point);
            }
        }
        if (!queue_.empty()) {
            active_radius_ = fallback_radius_;
            relaxed = " (narrower: " + fixed(fallback_radius_, 2) + " m radius)";
        }
    }
    if (queue_.empty() && (failsafe_latched_ || never_climb_)) {
        if (search_moves_ < max_search_moves_) {
            if (auto viewpoint = search_viewpoint(result)) {
                ++search_moves_;
                visited_.emplace_back((*position_)[0], (*position_)[1]);
                mission_ = *viewpoint;
                use_mission_ = true;
                change_state(State::GotoMission, "no spot in view: searching, move " +
                             std::to_string(search_moves_) + " to (" + fixed(mission_.x, 1) +
                             ", " + fixed(mission_.y, 1) + ")");
                return;
            }
        }
        // Nothing found. Land on the most open floor seen rather than on whatever is
        // below now (the middle of the pool, say).
        if (best_below_ && best_below_clearance_ > here_below_clearance_ + 0.05 &&
            horizontal_distance(*best_below_) > 0.2) {
            mission_ = *best_below_;
            use_mission_ = true;
            land_after_goto_ = true;
            change_state(State::GotoMission, "no spot found: back to the most open floor seen (" +
                         fixed(best_below_clearance_, 2) + " m clear) to land there");
            return;
        }
    }
    if (queue_.empty()) {
        abort_to_fallback("FR-10: no safe zone in view");
        return;
    }
    next_target(std::to_string(queue_.size()) + " candidates" + relaxed + ", picked in " +
                fixed(look_times_.back() * 1000.0, 0) + " ms");
}

LookResult SafeLandingNode::run_look(const LookParams *override_params) const {
    const ImagePose &pose = *image_pose_;
    double gsd = camera_.gsd(std::max(pose.position[2] - ground_z_, 1.0));
    std::vector<BlockedCircle> blocked;
    std::vector<WorldBlob> all = bad_spots_;
    std::vector<WorldBlob> moving = recent_moving(moving_buffer_);
    all.insert(all.end(), moving.begin(), moving.end());
    for (const WorldBlob &spot : all) {
        auto uv = camera_.ground_to_pixel(spot.x, spot.y, ground_z_,
                                          pose.rotation, pose.position);
        if (uv) {
            blocked.push_back({uv->x, uv->y, spot.radius / gsd});
        }
    }
    std::vector<BlockedSide> sides;
    for (const SlopeHint &hint : slope_hints_) {
        auto a = camera_.ground_to_pixel(hint.x, hint.y, ground_z_,
                                         pose.rotation, pose.position);
        auto b = camera_.ground_to_pixel(hint.x + hint.uphill_x,
                                         hint.y + hint.uphill_y, ground_z_,
                                         pose.rotation, pose.position);
        if (a && b) {
            sides.push_back({a->x, a->y, b->x - a->x, b->y - a->y});
        }
    }
    auto center = camera_.ground_to_pixel(mission_.x, mission_.y, ground_z_,
                                          pose.rotation, pose.position);
    return find_spots(image_, gsd, center, blocked,
                      override_params ? *override_params : look_params_, sides);
}

std::vector<WorldBlob> SafeLandingNode::recent_moving(double extra) const {
    std::vector<WorldBlob> recent;
    if (now_seconds() - moving_time_ > 2.0) {
        return recent;
    }
    for (const WorldBlob &spot : moving_world_) {
        recent.push_back({spot.x, spot.y, spot.radius + extra});
    }
    return recent;
}

void SafeLandingNode::next_target(const std::string &why) {
    if (queue_.empty()) {
        return;
    }
    target_ = queue_.front();
    queue_.pop_front();
    arrive_time_.reset();
    change_state(State::Move, why);
}

void SafeLandingNode::move() {
    if (!position_ || !target_ || !setpoint_) {
        return;
    }
    setpoint_ = cv::Vec4d(target_->x, target_->y, cap_z(ground_z_ + active_look_alt_),
                          (*setpoint_)[3]);
    // Over the spot and holding still (not drifting) before the confirm and the
    // descent, which then only moves vertically.
    if (horizontal_distance(*target_) < 0.4 && speed_ < stable_speed_) {
        if (!arrive_time_) {
            arrive_time_ = now_seconds();
        }
        if (now_seconds() - *arrive_time_ > stable_time_) {
            change_state(State::Confirm, "over target and stable (" + fixed(target_->x, 1) +
                         ", " + fixed(target_->y, 1) + ")");
        }
    } else {
        arrive_time_.reset();
    }
}

void SafeLandingNode::confirm() {
    if (!target_) {
        return;
    }
    if (!camera_ok()) {
        start_descent("DEGRADED: no camera, skipping confirm");
        return;
    }
    if (image_time_ < state_time_ + 0.5) {
        return;
    }
    LookResult result = run_look();
    auto uv = camera_.ground_to_pixel(target_->x, target_->y, ground_z_,
                                      image_pose_->rotation, image_pose_->position);
    double clearance = uv ? result.clearance_at(uv->x, uv->y) : 0.0;
    publish_debug(&result, {}, uv);
    if (clearance >= 0.8 * active_radius_) {
        start_descent("confirmed, clearance " + fixed(clearance, 2) + " m",
                      static_obstacles());
        return;
    }
    bad_spots_.push_back({target_->x, target_->y, look_params_.required_radius_m});
    if (best_below_ && std::hypot(best_below_->x - target_->x, best_below_->y - target_->y) <
                           look_params_.required_radius_m) {
        best_below_.reset();
        best_below_clearance_ = -1.0;
    }
    if (!queue_.empty()) {
        next_target("spot no longer clear (" + fixed(clearance, 2) + " m), next candidate");
    } else {
        change_state(State::Look,
                     "spot no longer clear (" + fixed(clearance, 2) + " m), looking again");
    }
}

void SafeLandingNode::start_descent(const std::string &why,
                                    std::vector<cv::Point2d> static_bad) {
    static_bad_ = std::move(static_bad);
    motion_.reset();
    FeelParams params = feel_params_;
    if (!camera_ok() && home_z_) {
        params.takeoff_ground_z = *home_z_;
    }
    feel_ = std::make_unique<GroundFeel>(*target_, params);
    feel_result_.reset();
    hold_time_.reset();
    close_checked_ = false;
    close_hold_time_.reset();
    change_state(State::Descend, why);
}

void SafeLandingNode::descend() {
    if (!position_ || !target_ || !setpoint_ || !feel_) {
        return;
    }
    double height = agl();
    double z = (*setpoint_)[2];
    double heading = (*setpoint_)[3];
    if (feel_enabled_ && height < feel_start_agl_ + 1.0 && !ranges_ok()) {
        if (std::find(degraded_.begin(), degraded_.end(), "rangefinder") == degraded_.end()) {
            degraded_.push_back("rangefinder");
        }
        abort_to_fallback("FR-11: rangefinder stopped answering");
        return;
    }
    for (const WorldBlob &spot : recent_moving(0.0)) {
        if (std::hypot(spot.x - target_->x, spot.y - target_->y) <
            look_params_.required_radius_m + moving_buffer_ + spot.radius) {
            go_around("moving object at (" + fixed(spot.x, 1) +
                      ", " + fixed(spot.y, 1) + ")");
            return;
        }
    }
    if (feel_enabled_ && tick_ % 2 == 0) {
        feel_result_ = feel_->evaluate();
        if (tick_ % 10 == 0) {
            publish_cloud();
        }
    }
    if (feel_result_ && feel_result_->unsafe) {
        go_around(feel_result_->reason);
        return;
    }
    // Close look: from look altitude a rock half the size of a fist is only a few
    // pixels. Stop once at close_look_agl_m, look at the spot again, go around if
    // anything is there now.
    if (close_look_agl_ > 0.0 && !close_checked_ && camera_ok() && height <= close_look_agl_) {
        if (!close_hold_time_) {
            close_hold_time_ = now_seconds();
        }
        if (image_time_ > *close_hold_time_ + 0.7 && image_pose_) {
            close_checked_ = true;
            LookParams close_params = look_params_;
            close_params.bare_rock_texture_factor = close_rock_factor_;
            LookResult result = run_look(&close_params);
            auto uv = camera_.ground_to_pixel(target_->x, target_->y, ground_z_,
                                              image_pose_->rotation, image_pose_->position);
            double clearance = uv ? result.clearance_at(uv->x, uv->y) : 0.0;
            publish_debug(&result, {}, uv);
            if (clearance < 0.8 * active_radius_) {
                go_around("close look at " + fixed(height, 1) + " m: clearance only " +
                          fixed(clearance, 2) + " m");
                return;
            }
            RCLCPP_INFO(get_logger(), "close look at %.1f m: clear (%.2f m)", height, clearance);
        } else {
            setpoint_ = cv::Vec4d(target_->x, target_->y, z, heading);   // hold while looking
            return;
        }
    }
    if (height > final_agl_) {
        double speed = height > feel_start_agl_ + 0.5 ? fast_speed_ : slow_speed_;
        z = std::max(z - speed * 0.05, (*position_)[2] - 1.0);
    } else if (!feel_enabled_) {
        change_state(State::Land, "ground check disabled, camera-only landing");
        return;
    } else if (feel_result_ && feel_result_->safe) {
        change_state(State::Land, "ground OK: slope " +
                     fixed(feel_result_->slope_deg, 1) + " deg, " +
                     std::to_string(feel_result_->n_points) + " points");
        return;
    } else {
        if (!hold_time_) {
            hold_time_ = now_seconds();
        }
        if (now_seconds() - *hold_time_ > final_hold_timeout_) {
            go_around("ground check never completed");
            return;
        }
    }
    if (feel_enabled_ && height < feel_start_agl_ + 0.5) {
        heading += yaw_rate_ * 0.05;   // turn so the tilted beam sweeps the ground
    }
    setpoint_ = cv::Vec4d(target_->x, target_->y, z, heading);
}

void SafeLandingNode::go_around(const std::string &why) {
    if (!target_) {
        return;
    }
    bool slope = why.rfind("slope", 0) == 0;
    double radius = slope ? slope_block_radius_ : look_params_.required_radius_m + 0.5;
    bad_spots_.push_back({target_->x, target_->y, radius});
    if (best_below_ && std::hypot(best_below_->x - target_->x, best_below_->y - target_->y) < radius) {
        best_below_.reset();   // the most open floor seen was this spot: forget it
        best_below_clearance_ = -1.0;
    }
    if (slope && feel_result_ && cv::norm(feel_result_->uphill) > 1e-3) {
        cv::Point2d uphill = feel_result_->uphill / cv::norm(feel_result_->uphill);
        slope_hints_.push_back({target_->x, target_->y, uphill.x, uphill.y});
    }
    ++attempts_;
    feel_.reset();
    change_state(State::GoAround, "FR-10: " + why);
}

void SafeLandingNode::go_around_state() {
    if (!position_ || !setpoint_) {
        return;
    }
    request_mode(modes_.guided);
    if (never_climb_) {
        // No climbing back to look height: look again from here, or land if too low.
        double height = agl();
        if (!std::isfinite(height) || height < min_look_agl_) {
            abort_to_fallback("go-around at " + fixed(height, 1) + " m, not climbing");
            return;
        }
        active_look_alt_ = std::min(active_look_alt_, height);
    }
    setpoint_ = cv::Vec4d((*position_)[0], (*position_)[1],
                          cap_z(ground_z_ + active_look_alt_), (*setpoint_)[3]);
    if (std::abs((*position_)[2] - (*setpoint_)[2]) < 0.7) {
        if (attempts_ >= max_attempts_) {
            abort_to_fallback(std::to_string(attempts_) + " failed attempts");
        } else {
            change_state(State::Look, "attempt " + std::to_string(attempts_ + 1));
        }
    }
}

void SafeLandingNode::land() {
    if (!target_) {
        return;
    }
    if (agl() > land_commit_agl_) {
        for (const WorldBlob &spot : recent_moving(0.0)) {
            if (std::hypot(spot.x - target_->x, spot.y - target_->y) <
                look_params_.required_radius_m + moving_buffer_ + spot.radius) {
                offboard_grace_until_ = now_seconds() + 3.0;
                last_request_ = -1e9;
                go_around("moving object at (" + fixed(spot.x, 1) + ", " +
                          fixed(spot.y, 1) + ") during landing");
                return;
            }
        }
    }
    request_mode(modes_.land);
    if (touched_down() && in_state() > 2.0) {
        change_state(State::Done, "touchdown");
        finish(failsafe_latched_ ? "failsafe_landed" : "landed");
    }
}

void SafeLandingNode::rtl() {
    request_mode(modes_.rtl);
    if (touched_down() && in_state() > 5.0) {
        change_state(State::Done, "back home");
        finish("rtl");
    }
}

// ---------------------------------------------------------------- failsafe

bool SafeLandingNode::touched_down() const {
    // ArduPilot (and PX4) disarm by themselves after touchdown.
    return landed_state_ == 1 || !fcu_.armed;
}

void SafeLandingNode::on_gcs_traffic(mavros_msgs::msg::Mavlink::ConstSharedPtr message) {
    if (static_cast<int>(message->sysid) != sysid_gcs_) {
        return;
    }
    double now = now_seconds();
    if (ch_gcs_ >= 0 && message->msgid == 0) {   // HEARTBEAT
        watchdog_->feed(ch_gcs_, now);
    }
    if (ch_mav_joy_ >= 0 && message->msgid == joystick_msgid_) {
        watchdog_->feed(ch_mav_joy_, now);
    }
}

void SafeLandingNode::on_joystick(sensor_msgs::msg::Joy::ConstSharedPtr) {
    watchdog_->feed(ch_joy_, now_seconds());
}

void SafeLandingNode::on_statustext(mavros_msgs::msg::StatusText::ConstSharedPtr message) {
    // The autopilot's own verdict ("GCS Failsafe", "Radio Failsafe") trips at once.
    // Only while armed: a bench with no radio connected says it all the time.
    if (armed_ && statustext_is_failsafe(message->text, failsafe_patterns_, failsafe_ignore_)) {
        watchdog_->force_trip("autopilot reported: " + message->text, now_seconds());
    }
    // A failsafe of another kind (battery, EKF, ...): its LAND is not taken over.
    if (armed_ && statustext_is_failsafe(message->text, follow_fc_patterns_, {})) {
        if (!fc_other_failsafe_) {
            RCLCPP_WARN(get_logger(), "autopilot: '%s': its LAND will be followed, not taken over",
                        message->text.c_str());
        }
        fc_other_failsafe_ = true;
    }
}

void SafeLandingNode::fast_tick() {
    mavros_msgs::msg::State fcu;
    {
        std::lock_guard<std::mutex> lock(fcu_mutex_);
        fcu = fcu_shared_;
    }
    double now = now_seconds();
    watchdog_->update(now, fcu.connected && fcu.armed);
    heard_after_latch_ = watchdog_->heard_after_latch();

    if (!watchdog_->latched()) {
        if (!fcu.armed) {
            armed_since_ = -1.0;
        } else if (armed_since_ < 0.0) {
            armed_since_ = now;
        } else if (!warned_unseen_ && now - armed_since_ > 15.0) {
            warned_unseen_ = true;
            for (int channel = 0; channel < watchdog_->channel_count(); ++channel) {
                if (!watchdog_->seen(channel)) {
                    RCLCPP_WARN(get_logger(),
                                "failsafe: '%s' has not been heard since arming, so it is NOT "
                                "being watched. Check the topic and sysid parameters.",
                                watchdog_->name(channel).c_str());
                }
            }
        }
        return;
    }

    if (!failsafe_latched_) {
        {
            std::lock_guard<std::mutex> lock(failsafe_info_mutex_);
            failsafe_reason_ = watchdog_->reason();
            failsafe_time_ = watchdog_->latched_at();
        }
        failsafe_latched_ = true;
        beep(true);
        RCLCPP_ERROR(get_logger(), "LINK LOST: %s. Landing, and it stays that way even if "
                     "the link comes back.", watchdog_->reason().c_str());
        std_msgs::msg::String message;
        message.data = "{\"latched\": true, \"reason\": " + json_string(watchdog_->reason()) + "}";
        failsafe_pub_->publish(message);
    }

    // Until the control thread has taken over (it may be busy with a camera frame),
    // do the one thing that matters from here: get out of the pilot's mode. GUIDED
    // holds position on ArduPilot. If the control thread never answers, land.
    if (beeping_ && !fcu.armed) {
        beep(false);   // down and disarmed
    }
    if (control_engaged_ || !fcu.armed || (fcu.mode == modes_.land && follow_fc_land())) {
        return;
    }
    if (now - fast_last_request_ < retry_period_) {
        return;
    }
    bool overdue = now - watchdog_->latched_at() > engage_deadline_;
    const std::string &wanted =
        (overdue || fc_other_failsafe_)
            ? modes_.land
            : (!have_position_ && nopos_enabled_ && autopilot_ == "ardupilot")
                  ? nopos_mode_
                  : (brake_first_ ? modes_.loiter : modes_.guided);
    // The mode seen here comes with the 1 Hz heartbeat and may be a second old (the
    // flight controller may already have switched to LAND): ask once regardless.
    if (fcu.mode == wanted && first_request_sent_) {
        return;
    }
    std::lock_guard<std::mutex> lock(mode_mutex_);
    if (!mode_client_->service_is_ready()) {
        return;
    }
    auto request = std::make_shared<mavros_msgs::srv::SetMode::Request>();
    request->custom_mode = wanted;
    mode_client_->async_send_request(request);
    fast_last_request_ = now;
    first_request_sent_ = true;
}

Phase SafeLandingNode::current_phase() const {
    if (state_ == State::ForcedLand || state_ == State::Rtl) {
        return Phase::Terminal;
    }
    if (state_ == State::Land) {
        return Phase::Landing;
    }
    return Phase::Algorithm;
}

void SafeLandingNode::engage_failsafe() {
    if (!fcu_.armed) {
        return;   // nothing to land; engage as soon as it is armed
    }
    failsafe_engaged_ = true;
    std::string reason;
    double when = 0.0;
    {
        std::lock_guard<std::mutex> lock(failsafe_info_mutex_);
        reason = failsafe_reason_;
        when = failsafe_time_;
    }
    events_.push_back({std::round(when * 100.0) / 100.0, "LINK", "LATCHED", reason});
    guided_wanted_since_ = now_seconds();

    if ((state_ == State::Done && landed_state_ == 1) || state_ == State::Land ||
        state_ == State::ForcedLand) {
        control_engaged_ = true;   // already down, or already landing: leave it
        return;
    }
    if (state_ == State::Done) {
        result_written_ = false;   // pilot had taken over earlier; this run is not over
    }
    if (fcu_.mode == modes_.land && follow_fc_land()) {
        change_state(State::ForcedLand, "LINK LOST (" + reason + "): autopilot already landing");
        control_engaged_ = true;
        return;
    }
    failsafe_why_ = "LINK LOST (" + reason + ")";
    if (!position_) {
        land_without_position(failsafe_why_ + ": no position estimate");
        control_engaged_ = true;
        return;
    }
    if (brake_first_) {
        // Stop first: LOITER brakes the way the pilot is used to and holds where it
        // stops. The search starts from there (brake()).
        brake_wanted_since_ = now_seconds();
        loiter_since_.reset();
        if (position_) {
            setpoint_ = cv::Vec4d((*position_)[0], (*position_)[1], (*position_)[2], yaw());
        }
        set_ceiling("link lost");
        change_state(State::Brake, failsafe_why_ + ": stopping in " + modes_.loiter + " first");
        control_engaged_ = true;
        return;
    }
    start_failsafe_plan("");
    control_engaged_ = true;
}

void SafeLandingNode::update_speed() {
    if (!position_) {
        return;
    }
    double now = now_seconds();
    if (!speed_ref_pos_) {
        speed_ref_pos_ = *position_;
        speed_ref_time_ = now;
        return;
    }
    double dt = now - speed_ref_time_;
    if (dt >= 0.5) {
        const Point3 &a = *speed_ref_pos_;
        const Point3 &b = *position_;
        speed_ = std::hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]) / dt;
        speed_window_start_ = speed_ref_time_;
        speed_ref_pos_ = *position_;
        speed_ref_time_ = now;
    }
}

void SafeLandingNode::brake() {
    if (!position_) {
        land_without_position(failsafe_why_ + ": no position estimate");
        return;
    }
    setpoint_ = cv::Vec4d((*position_)[0], (*position_)[1], (*position_)[2], yaw());
    if (fcu_.mode != modes_.loiter) {
        loiter_since_.reset();   // enforce_failsafe_mode() asks for it
        return;
    }
    double now = now_seconds();
    if (!loiter_since_) {
        loiter_since_ = now;
    }
    double held = now - *loiter_since_;
    bool stopped = held > 1.0 && speed_window_start_ >= *loiter_since_ &&
                   speed_ < brake_stop_speed_;
    if (stopped) {
        start_failsafe_plan("stopped (" + fixed(speed_, 2) + " m/s) after " + fixed(held, 1) +
                            " s, ");
    } else if (held > brake_max_s_) {
        start_failsafe_plan("still moving " + fixed(speed_, 2) + " m/s after " +
                            fixed(held, 1) + " s, ");
    }
}

void SafeLandingNode::start_failsafe_plan(const std::string &why) {
    std::string reason = failsafe_why_;
    guided_wanted_since_ = now_seconds();
    set_ceiling("search starts");
    if (position_) {
        search_origin_ = cv::Point2d((*position_)[0], (*position_)[1]);
    }
    FailsafePlanInput input;
    input.position_known = position_.has_value();
    input.agl_m = agl();
    input.agl_valid = position_.has_value() && std::isfinite(input.agl_m);
    input.camera_ok = camera_ok();
    input.min_look_agl_m = min_look_agl_;
    input.max_look_alt_m = look_alt_;
    FailsafePlan plan = plan_failsafe_landing(input);

    if (plan.kind == FailsafePlan::Kind::ForceLand) {
        change_state(State::ForcedLand, reason + ": " + why + plan.why);
    } else {
        // Hold here, then run the normal look / confirm / descend sequence from
        // the current position. Never climbs.
        ground_z_ = (*position_)[2] - input.agl_m;
        active_look_alt_ = plan.look_alt_m;
        use_mission_ = false;
        looks_ = 0;
        queue_.clear();
        target_.reset();
        feel_.reset();
        static_bad_.clear();
        motion_.reset();
        setpoint_ = cv::Vec4d((*position_)[0], (*position_)[1], (*position_)[2], yaw());
        change_state(State::GotoMission, reason + ": " + why + plan.why);
    }
}

void SafeLandingNode::send_mode(const std::string &mode, double now) {
    std::lock_guard<std::mutex> lock(mode_mutex_);
    if (!mode_client_->service_is_ready()) {
        return;
    }
    auto request = std::make_shared<mavros_msgs::srv::SetMode::Request>();
    request->custom_mode = mode;
    mode_client_->async_send_request(request);
    enforce_last_request_ = now;
}

void SafeLandingNode::enforce_failsafe_mode() {
    if (!failsafe_engaged_ || state_ == State::Done || !fcu_.armed) {
        return;
    }
    double now = now_seconds();
    // The mode seen here comes with the 1 Hz heartbeat: a pilot who flips the mode switch
    // (to RTL, say, which climbs) would get up to a second before it shows. So the wanted
    // mode is asked for every retry_period_ even when it already looks right; asking for
    // the mode the vehicle is in changes nothing.
    std::string wanted;
    if (state_ == State::NoPosLand) {
        if (fcu_.mode == modes_.land && follow_fc_land()) {
            change_state(State::ForcedLand, "link lost and the vehicle is landing: following");
            return;
        }
        if (fcu_.mode == nopos_mode_) {
            nopos_wanted_since_ = now;
        } else if (now - nopos_wanted_since_ > guided_timeout_ + 1.0) {
            change_state(State::ForcedLand, nopos_mode_ + " was refused: landing straight down");
            return;
        }
        wanted = nopos_mode_;
    } else if (state_ == State::Brake) {
        if (fcu_.mode == modes_.land && follow_fc_land()) {
            change_state(State::ForcedLand, "link lost and the vehicle is landing: following");
            return;
        }
        if (fcu_.mode == modes_.loiter) {
            brake_wanted_since_ = now;
        } else if (now - brake_wanted_since_ > guided_timeout_) {
            land_without_position("link lost and " + modes_.loiter + " was refused for " +
                                  fixed(now - brake_wanted_since_, 1) + " s");
            return;
        }
        wanted = modes_.loiter;
    } else {
        Phase phase = current_phase();
        if (fcu_.mode == modes_.guided) {
            guided_wanted_since_ = now;
        }
        ModeDecision decision = enforce_mode(true, phase, fcu_.mode, modes_,
                                             now - guided_wanted_since_, guided_timeout_);
        switch (decision.kind) {
            case ModeDecision::Kind::None:
                wanted = phase == Phase::Algorithm ? modes_.guided : modes_.land;
                break;
            case ModeDecision::Kind::AcceptLand:
                change_state(State::ForcedLand, "link lost and the vehicle is landing: following");
                wanted = modes_.land;
                break;
            case ModeDecision::Kind::EscalateToLand:
                change_state(State::ForcedLand, "link lost and " + modes_.guided +
                             " was refused for " + fixed(now - guided_wanted_since_, 1) +
                             " s: landing here");
                wanted = modes_.land;
                break;
            case ModeDecision::Kind::Request:
                wanted = decision.mode;
                break;
        }
    }
    if (now - enforce_last_request_ >= retry_period_) {
        send_mode(wanted, now);
    }
}

void SafeLandingNode::note_below(const LookResult &result) {
    if (!image_pose_ || result.cell_bad.empty() || result.cell_px <= 0) {
        return;
    }
    // the floor straight below the drone when the picture was taken
    auto uv = camera_.ground_to_pixel(image_pose_->position[0], image_pose_->position[1],
                                      ground_z_, image_pose_->rotation, image_pose_->position);
    if (!uv) {
        return;
    }
    here_below_clearance_ = result.clearance_at(uv->x, uv->y);
    // and the most open cell of the whole picture
    for (int row = 0; row < result.clearance_m.rows; ++row) {
        for (int col = 0; col < result.clearance_m.cols; ++col) {
            double clearance = result.clearance_m(row, col);
            if (clearance <= best_below_clearance_) {
                continue;
            }
            auto point = camera_.pixel_to_ground((col + 0.5) * result.cell_px,
                                                  (row + 0.5) * result.cell_px,
                                                  image_pose_->rotation, image_pose_->position,
                                                  ground_z_);
            bool rejected = false;   // not where a closer look already found something
            for (const WorldBlob &spot : bad_spots_) {
                if (point && std::hypot(point->x - spot.x, point->y - spot.y) < spot.radius) {
                    rejected = true;
                }
            }
            if (point && !rejected) {
                best_below_clearance_ = clearance;
                best_below_ = *point;
            }
        }
    }
}

std::optional<cv::Point2d> SafeLandingNode::search_viewpoint(const LookResult &result) {
    if (!image_pose_ || !position_ || result.cell_bad.empty() || result.cell_px <= 0) {
        return std::nullopt;
    }
    cv::Point2d here((*position_)[0], (*position_)[1]);
    cv::Point2d origin = search_origin_.value_or(here);
    // Toward the open floor in this picture: the mean of the cells that are clear,
    // weighted by how clear. A wall or a pool at the edge of the picture pulls nothing.
    cv::Point2d sum(0.0, 0.0);
    double weight = 0.0;
    for (int row = 0; row < result.cell_bad.rows; ++row) {
        for (int col = 0; col < result.cell_bad.cols; ++col) {
            if (result.cell_bad(row, col)) {
                continue;
            }
            double w = 0.05 + result.clearance_m(row, col);
            auto point = camera_.pixel_to_ground((col + 0.5) * result.cell_px,
                                                  (row + 0.5) * result.cell_px,
                                                  image_pose_->rotation, image_pose_->position,
                                                  ground_z_);
            if (point) {
                sum += *point * w;
                weight += w;
            }
        }
    }
    double view = 2.0 * std::max(agl(), 1.0) * 0.4;   // about half the picture's width
    double step = std::clamp(view, 0.5, search_step_m_);
    std::vector<cv::Point2d> directions;
    if (weight > 0.0) {
        cv::Point2d toward = sum / weight - here;
        if (cv::norm(toward) > 0.15) {
            directions.push_back(toward / cv::norm(toward));
        }
    }
    // then a fixed pattern around the start of the search
    for (int k = 0; k < 8; ++k) {
        double angle = k * CV_PI / 4.0;
        directions.emplace_back(std::cos(angle), std::sin(angle));
    }
    for (const cv::Point2d &direction : directions) {
        cv::Point2d target = here + direction * step;
        cv::Point2d from_origin = target - origin;
        if (cv::norm(from_origin) > search_radius_m_) {
            target = origin + from_origin * (search_radius_m_ / cv::norm(from_origin));
        }
        if (cv::norm(target - here) < 0.3) {
            continue;
        }
        bool seen = false;
        for (const cv::Point2d &point : visited_) {
            if (cv::norm(point - target) < 0.5) {
                seen = true;
            }
        }
        if (!seen) {
            return target;
        }
    }
    return std::nullopt;
}

double SafeLandingNode::cap_z(double z) const {
    if (z_cap_) {
        z = std::min(z, *z_cap_);
    }
    if (range_cap_) {
        z = std::min(z, *range_cap_);
    }
    return z;
}

void SafeLandingNode::set_ceiling(const std::string &why) {
    if (!position_) {
        return;
    }
    double here = (*position_)[2];
    if (range_trusted_ && down_hit_ && now_seconds() - last_down_ < range_timeout_) {
        double measured = here - (*down_hit_)[2];
        if (!agl_cap_ || measured < *agl_cap_) {
            agl_cap_ = measured;
        }
    }
    if (!z_cap_ || here < *z_cap_) {
        z_cap_ = here;
        RCLCPP_INFO(get_logger(), "never above %.2f m (local z) from now: %s", here, why.c_str());
    }
}

void SafeLandingNode::on_imu(sensor_msgs::msg::Imu::ConstSharedPtr message) {
    const auto &q = message->orientation;
    imu_rotation_ = quat_to_rot(q.x, q.y, q.z, q.w);
    imu_time_ = now_seconds();
}

void SafeLandingNode::land_without_position(const std::string &why) {
    if (!nopos_enabled_ || autopilot_ != "ardupilot") {
        change_state(State::ForcedLand, why + ", landing here");
        return;
    }
    nopos_phase_ = NoPosPhase::Check;
    nopos_check_after_ = now_seconds() + 0.5;
    nopos_dodges_ = 0;
    nopos_wanted_since_ = now_seconds();
    change_state(State::NoPosLand, why + ": " + nopos_mode_ +
                 ", hold height, keep off blue, then straight down");
}

SafeLandingNode::BlueCheck SafeLandingNode::check_blue(double height) const {
    BlueCheck out;
    if (image_.empty() || now_seconds() - image_time_ > 1.0) {
        return out;
    }
    out.fresh = true;
    Rotation rotation = imu_rotation_ ? *imu_rotation_ : Rotation::eye();
    Point3 above(0.0, 0.0, std::isfinite(height) ? height : 2.0);
    // the floor straight below, and the landing circle around it, in the picture
    cv::Point2d below(image_.cols / 2.0, image_.rows / 2.0);
    if (auto uv = camera_.ground_to_pixel(0.0, 0.0, 0.0, rotation, above)) {
        below = *uv;
    }
    double radius_px = std::isfinite(height)
                           ? look_params_.required_radius_m / camera_.gsd(std::max(height, 0.3))
                           : 0.25 * image_.cols;
    radius_px = std::clamp(radius_px, 8.0, 0.45 * std::min(image_.cols, image_.rows));
    cv::Mat hsv;
    cv::cvtColor(image_, hsv, cv::COLOR_BGR2HSV);
    cv::Mat1b blue;
    cv::inRange(hsv, cv::Scalar(blue_hue_min_, blue_sat_min_, blue_val_min_),
                cv::Scalar(blue_hue_max_, 255, 255), blue);
    cv::Mat1b circle = cv::Mat1b::zeros(blue.size());
    cv::circle(circle, below, static_cast<int>(radius_px), cv::Scalar(255), -1);
    int area = cv::countNonZero(circle);
    cv::Mat1b inside;
    cv::bitwise_and(blue, circle, inside);
    out.fraction = area > 0 ? static_cast<double>(cv::countNonZero(inside)) / area : 0.0;
    out.blocked = out.fraction > blue_fraction_;
    if (!out.blocked) {
        return out;
    }
    // which way is away: from the middle of the blue near the circle, through the drone
    cv::Mat1b near = cv::Mat1b::zeros(blue.size());
    cv::circle(near, below, static_cast<int>(2.0 * radius_px), cv::Scalar(255), -1);
    cv::bitwise_and(blue, near, near);
    cv::Moments m = cv::moments(near, true);
    cv::Point2d away(1.0, 0.0);
    if (m.m00 > 0.0) {
        cv::Point2d centre(m.m10 / m.m00, m.m01 / m.m00);
        auto ground = camera_.pixel_to_ground(centre.x, centre.y, rotation, above, 0.0);
        if (ground && cv::norm(*ground) > 1e-3) {
            away = -*ground / cv::norm(*ground);
        }
    }
    out.away = away;
    return out;
}

void SafeLandingNode::nopos_land() {
    double now = now_seconds();
    if (!imu_rotation_ || now - imu_time_ > 1.0) {
        change_state(State::ForcedLand, "no attitude from the flight controller: landing straight down");
        return;
    }
    double height = (raw_range_ && now - raw_range_time_ < range_timeout_)
                        ? *raw_range_ : std::numeric_limits<double>::quiet_NaN();
    double heading = rot_yaw(*imu_rotation_);
    cv::Point2d tilt_dir(0.0, 0.0);   // local ENU, unit or zero
    double tilt = 0.0;
    double thrust = 0.5;              // climb rate: 0.5 = hold height, below = descend
    BlueCheck blue;
    switch (nopos_phase_) {
        case NoPosPhase::Check:
            if (now < nopos_check_after_) {
                break;
            }
            blue = check_blue(height);
            if (!blue.fresh) {
                if (now - nopos_check_after_ > 2.0) {
                    RCLCPP_WARN(get_logger(), "no picture from the camera: going down without the blue check");
                    nopos_phase_ = NoPosPhase::Descend;
                }
                break;   // wait for a picture, holding height
            }
            if (blue.blocked && nopos_dodges_ < nopos_max_dodges_) {
                ++nopos_dodges_;
                nopos_push_dir_ = blue.away;
                nopos_phase_ = NoPosPhase::Push;
                nopos_phase_until_ = now + nopos_push_s_;
                RCLCPP_WARN(get_logger(), "blue under the landing circle (%.0f %%): moving away "
                            "(%.2f, %.2f), try %d", 100.0 * blue.fraction, blue.away.x,
                            blue.away.y, nopos_dodges_);
            } else {
                if (blue.blocked) {
                    RCLCPP_WARN(get_logger(), "still blue after %d tries: going down anyway",
                                nopos_dodges_);
                }
                nopos_phase_ = NoPosPhase::Descend;
            }
            break;
        case NoPosPhase::Push:
            tilt_dir = nopos_push_dir_;
            tilt = nopos_tilt_rad_;
            if (now >= nopos_phase_until_) {
                nopos_phase_ = NoPosPhase::Brake;
                nopos_phase_until_ = now + nopos_brake_s_;
            }
            break;
        case NoPosPhase::Brake:
            tilt_dir = -nopos_push_dir_;   // the same tilt the other way, shorter: stops most of it
            tilt = nopos_tilt_rad_;
            if (now >= nopos_phase_until_) {
                nopos_phase_ = NoPosPhase::Settle;
                nopos_phase_until_ = now + nopos_settle_s_;
            }
            break;
        case NoPosPhase::Settle:
            if (now >= nopos_phase_until_) {
                nopos_phase_ = NoPosPhase::Check;
                nopos_check_after_ = now;
            }
            break;
        case NoPosPhase::Descend:
            blue = check_blue(height);
            if (blue.fresh && blue.blocked && nopos_dodges_ < nopos_max_dodges_ &&
                !(std::isfinite(height) && height < nopos_land_below_m_ + 0.4)) {
                nopos_phase_ = NoPosPhase::Check;   // blue came into the circle: stop and look
                nopos_check_after_ = now + 0.3;
                break;
            }
            thrust = nopos_descend_thrust_;
            if (!std::isfinite(height) || height < nopos_land_below_m_) {
                // the last part (or without a rangefinder, all of it) in LAND
                change_state(State::ForcedLand, std::isfinite(height)
                                                    ? "low: LAND for the touchdown"
                                                    : "no rangefinder: LAND from here");
                return;
            }
            break;
    }
    // attitude: level, or tilted toward tilt_dir; yaw kept
    double forward = tilt_dir.x * std::cos(heading) + tilt_dir.y * std::sin(heading);
    double left = -tilt_dir.x * std::sin(heading) + tilt_dir.y * std::cos(heading);
    double pitch = tilt * forward;   // FLU: positive pitch = nose down = forward
    double roll = -tilt * left;      // FLU: negative roll = left side down = left
    double cr = std::cos(roll / 2), sr = std::sin(roll / 2);
    double cp = std::cos(pitch / 2), sp = std::sin(pitch / 2);
    double cy = std::cos(heading / 2), sy = std::sin(heading / 2);
    mavros_msgs::msg::AttitudeTarget target;
    target.header.stamp = get_clock()->now();
    target.header.frame_id = "base_link";
    target.type_mask = mavros_msgs::msg::AttitudeTarget::IGNORE_ROLL_RATE |
                       mavros_msgs::msg::AttitudeTarget::IGNORE_PITCH_RATE |
                       mavros_msgs::msg::AttitudeTarget::IGNORE_YAW_RATE;
    target.orientation.w = cr * cp * cy + sr * sp * sy;
    target.orientation.x = sr * cp * cy - cr * sp * sy;
    target.orientation.y = cr * sp * cy + sr * cp * sy;
    target.orientation.z = cr * cp * sy - sr * sp * cy;
    target.thrust = static_cast<float>(std::min(thrust, 0.5));   // never a climb
    attitude_pub_->publish(target);
}

void SafeLandingNode::beep(bool on) {
    // ArduPilot aux function 30 (Lost Vehicle Sound) through MAV_CMD_DO_AUX_FUNCTION
    // (218): switch high = loud repeating tone on the flight controller's buzzer, low = off.
    if (!beep_enabled_ || !command_client_->service_is_ready()) {
        return;
    }
    auto request = std::make_shared<mavros_msgs::srv::CommandLong::Request>();
    request->command = 218;
    request->param1 = static_cast<float>(beep_aux_function_);
    request->param2 = on ? 2.0f : 0.0f;
    command_client_->async_send_request(request);
    beeping_ = on;
}

void SafeLandingNode::abort_to_fallback(const std::string &why) {
    if (failsafe_latched_) {
        // No RTL without a link: land where we are.
        change_state(State::ForcedLand, "LINK LOST: " + why);
    } else if (!allow_rtl_) {
        // Indoors RTL climbs to RTL_ALT, into the ceiling: land where we are.
        change_state(State::ForcedLand, why + " (RTL off here: landing)");
    } else {
        change_state(State::Rtl, why);
    }
}

void SafeLandingNode::forced_land() {
    request_mode(modes_.land);
    if (touched_down() && in_state() > 2.0) {
        change_state(State::Done, "touchdown");
        finish(failsafe_latched_ ? "failsafe_landed" : "landed");
    }
}

void SafeLandingNode::finish(const std::string &outcome) {
    if (result_written_) {
        return;
    }
    result_written_ = true;
    std::filesystem::path path = std::filesystem::path(log_dir_) / (run_id_ + "_result.json");
    std::ofstream output(path);
    if (!output) {
        RCLCPP_ERROR(get_logger(), "Cannot write result to %s", path.c_str());
        return;
    }
    auto point_json = [](cv::Point2d point) {
        return "[" + json_number(point.x, 3) + ", " + json_number(point.y, 3) + "]";
    };
    output << "{\n  \"world\": " << json_string(world_)
           << ",\n  \"outcome\": " << json_string(outcome)
           << ",\n  \"target_xy\": "
           << (target_ ? point_json(*target_) : "null")
           << ",\n  \"landed_xy\": ";
    if (position_) {
        output << point_json(cv::Point2d((*position_)[0], (*position_)[1]));
    } else {
        output << "null";
    }
    output << ",\n  \"target_world_xy\": ";
    if (target_) {
        output << point_json(*target_ + origin_world_);
    } else {
        output << "null";
    }
    output << ",\n  \"landed_world_xy\": ";
    if (position_) {
        output << point_json(cv::Point2d((*position_)[0], (*position_)[1]) + origin_world_);
    } else {
        output << "null";
    }
    output << ",\n  \"landing_error_m\": ";
    if (target_ && position_ && outcome == "landed") {
        output << json_number(horizontal_distance(*target_), 3);
    } else {
        output << "null";
    }
    output << ",\n  \"attempts\": " << attempts_
           << ",\n  \"looks\": " << looks_
           << ",\n  \"look_compute_s\": [";
    for (size_t index = 0; index < look_times_.size(); ++index) {
        if (index > 0) {
            output << ", ";
        }
        output << json_number(look_times_[index], 6);
    }
    output << "],\n  \"degraded\": [";
    for (size_t index = 0; index < degraded_.size(); ++index) {
        if (index > 0) {
            output << ", ";
        }
        output << json_string(degraded_[index]);
    }
    output << "],\n  \"feel\": ";
    if (feel_result_) {
        const FeelResult &result = *feel_result_;
        output << "{\"points\": " << result.n_points
               << ", \"sectors\": " << result.sectors_covered
               << ", \"slope_deg\": " << json_number(result.slope_deg, 2)
               << ", \"bumps\": " << result.bump_points
               << ", \"max_residual_m\": " << json_number(result.max_residual_m, 3)
               << "}";
    } else {
        output << "null";
    }
    output << ",\n  \"bad_spots\": [";
    for (size_t index = 0; index < bad_spots_.size(); ++index) {
        if (index > 0) {
            output << ", ";
        }
        const WorldBlob &spot = bad_spots_[index];
        output << "[" << json_number(spot.x, 3) << ", " << json_number(spot.y, 3)
               << ", " << json_number(spot.radius, 3) << "]";
    }
    output << "],\n  \"slope_hints\": [";
    for (size_t index = 0; index < slope_hints_.size(); ++index) {
        if (index > 0) {
            output << ", ";
        }
        const SlopeHint &hint = slope_hints_[index];
        output << "[" << json_number(hint.x, 3) << ", " << json_number(hint.y, 3)
               << ", " << json_number(hint.uphill_x, 3) << ", "
               << json_number(hint.uphill_y, 3) << "]";
    }
    output << "],\n  \"events\": [";
    for (size_t index = 0; index < events_.size(); ++index) {
        if (index > 0) {
            output << ", ";
        }
        const Event &event = events_[index];
        output << "{\"t\": " << json_number(event.time, 2)
               << ", \"from\": " << json_string(event.from)
               << ", \"to\": " << json_string(event.to)
               << ", \"why\": " << json_string(event.why) << "}";
    }
    double wall = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - start_wall_).count();
    std::string failsafe_reason;
    double failsafe_when = 0.0;
    {
        std::lock_guard<std::mutex> lock(failsafe_info_mutex_);
        failsafe_reason = failsafe_reason_;
        failsafe_when = failsafe_time_;
    }
    output << "],\n  \"failsafe\": {\"latched\": " << (failsafe_latched_ ? "true" : "false")
           << ", \"reason\": " << json_string(failsafe_reason)
           << ", \"t\": " << json_number(failsafe_when, 2)
           << ", \"heard_after_latch\": " << heard_after_latch_.load() << "}"
           << ",\n  \"sim_time_s\": " << json_number(now_seconds(), 1)
           << ",\n  \"wall_time_s\": " << json_number(wall, 1) << "\n}\n";
    csv_.flush();
    RCLCPP_INFO(get_logger(), "RESULT %s -> %s", outcome.c_str(), path.c_str());
}

void SafeLandingNode::log_row() {
    if (!position_) {
        // no position estimate: the status still goes out, the CSV gets the state
        csv_ << fixed(now_seconds(), 2) << ',' << state_name(state_)
             << ",nan,nan,nan,nan," << (raw_range_ ? fixed(*raw_range_, 2) : "nan")
             << ",nan,nan,,,,," << moving_world_.size() << ',' << camera_ok() << ",0,"
             << fcu_.mode << ',' << fcu_.armed << ',' << failsafe_latched_.load() << '\n';
        std_msgs::msg::String status;
        status.data = "{\"state\": " + json_string(state_name(state_)) +
                      ", \"agl\": null, \"failsafe\": " +
                      (failsafe_latched_ ? "true" : "false") + "}";
        status_pub_->publish(status);
        return;
    }
    const FeelResult *result = state_ == State::Descend && feel_result_
                                   ? &*feel_result_ : nullptr;
    csv_ << fixed(now_seconds(), 2) << ',' << state_name(state_);
    for (int axis = 0; axis < 3; ++axis) {
        csv_ << ',' << fixed((*position_)[axis], 3);
    }
    csv_ << ',' << fixed(yaw(), 3) << ',' << fixed(agl(), 2) << ',';
    if (target_) {
        csv_ << fixed(target_->x, 2) << ',' << fixed(target_->y, 2);
    } else {
        csv_ << "nan,nan";
    }
    csv_ << ',';
    if (result) {
        csv_ << result->n_points;
    }
    csv_ << ',';
    if (result) {
        csv_ << result->sectors_covered;
    }
    csv_ << ',';
    if (result) {
        csv_ << fixed(result->slope_deg, 2);
    }
    csv_ << ',';
    if (result) {
        csv_ << result->bump_points;
    }
    csv_ << ',' << moving_world_.size() << ',' << camera_ok() << ',' << ranges_ok()
         << ',' << fcu_.mode << ',' << fcu_.armed << ','
         << failsafe_latched_.load() << '\n';

    std_msgs::msg::String status;
    std::ostringstream data;
    data << "{\"state\": " << json_string(state_name(state_))
         << ", \"agl\": " << json_number(agl(), 2)
         << ", \"target\": ";
    if (target_) {
        data << "[" << json_number(target_->x, 2) << ", "
             << json_number(target_->y, 2) << "]";
    } else {
        data << "null";
    }
    data << ", \"attempts\": " << attempts_ << ", \"feel\": "
         << (result ? json_string(result->reason) : "null")
         << ", \"moving\": " << moving_world_.size()
         << ", \"failsafe\": " << (failsafe_latched_ ? "true" : "false") << "}";
    status.data = data.str();
    status_pub_->publish(status);
}

void SafeLandingNode::publish_debug(const LookResult *result,
                                     const std::vector<Blob> &blobs,
                                     std::optional<cv::Point2d> target_uv) {
    if (debug_pub_->get_subscription_count() == 0 || image_.empty()) {
        return;
    }
    cv::Mat picture;
    if (result) {
        std::vector<BlockedCircle> moving;
        for (const Blob &blob : blobs) {
            moving.push_back({blob.u, blob.v, blob.radius_px});
        }
        picture = draw_debug(image_, *result, target_uv, moving);
    } else {
        picture = image_.clone();
        for (const Blob &blob : blobs) {
            cv::circle(picture, cv::Point(static_cast<int>(blob.u),
                                          static_cast<int>(blob.v)),
                       static_cast<int>(std::max(blob.radius_px, 8.0)),
                       cv::Scalar(255, 0, 255), 2);
        }
    }
    std_msgs::msg::Header header;
    header.stamp = get_clock()->now();
    auto message = cv_bridge::CvImage(header, "bgr8", picture).toImageMsg();
    debug_pub_->publish(*message);
}

void SafeLandingNode::publish_cloud() {
    if (!feel_ || cloud_pub_->get_subscription_count() == 0) {
        return;
    }
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.stamp = get_clock()->now();
    cloud.header.frame_id = "map";
    cloud.height = 1;
    cloud.width = feel_->points().size();
    cloud.is_dense = true;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(feel_->points().size());
    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> y(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> z(cloud, "z");
    for (const Point3 &point : feel_->points()) {
        *x = static_cast<float>(point[0]);
        *y = static_cast<float>(point[1]);
        *z = static_cast<float>(point[2]);
        ++x;
        ++y;
        ++z;
    }
    cloud_pub_->publish(cloud);
}

}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    try {
        // Two threads: the default callback group (control, camera, LOOK) is
        // mutually exclusive and runs on one of them; the link-loss watchdog has its
        // own group and always has a free thread.
        auto node = std::make_shared<safe_landing::SafeLandingNode>();
        rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
        executor.add_node(node);
        executor.spin();
    } catch (const std::exception &error) {
        RCLCPP_ERROR(rclcpp::get_logger("safe_landing"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
