// Link-loss failsafe: pure logic, no ROS and no OpenCV, so it can be unit-tested
// in isolation and run on a thread that vision work can never block.
//
//   LinkWatchdog     one timeout per watched link (ground-station heartbeat,
//                    joystick, ...). A link is only watched after it has been
//                    heard once, so a link that was never connected cannot trip it.
//                    Tripping is a ONE-WAY LATCH: reconnecting never clears it.
//   enforce_mode()   what flight mode to ask the autopilot for while latched.
//   plan_failsafe_landing()  what to do at the moment of the latch, given height.
//   mode_names()     GUIDED / LAND / RTL for ArduPilot, OFFBOARD / AUTO.LAND / AUTO.RTL for PX4.
#pragma once

#include <optional>
#include <string>
#include <vector>

namespace safe_landing {

// ---------------------------------------------------------------- watchdog

struct LinkChannelConfig {
    std::string name;
    double timeout_s;   // silence longer than this trips the failsafe
};

class LinkWatchdog {
public:
    explicit LinkWatchdog(std::vector<LinkChannelConfig> channels);

    // A message from this link arrived at time `now` (seconds).
    void feed(int channel, double now);

    // Trip at once for an external reason, e.g. the autopilot itself reported
    // "GCS Failsafe". Does nothing if already latched.
    void force_trip(const std::string &reason, double now);

    // Call often. `monitoring` is false while the vehicle is disarmed: nothing
    // trips then, and when monitoring starts every link gets a fresh timeout
    // so a link that went quiet on the ground cannot trip the moment of arming.
    void update(double now, bool monitoring);

    bool latched() const { return latched_; }
    const std::string &reason() const { return reason_; }
    double latched_at() const { return latched_at_; }
    // Messages heard from any link after the latch. Only for logging: it never un-latches.
    int heard_after_latch() const { return heard_after_latch_; }
    int channel_count() const { return static_cast<int>(channels_.size()); }
    bool seen(int channel) const;
    const std::string &name(int channel) const;
    double silence(int channel, double now) const;

private:
    struct Channel {
        LinkChannelConfig config;
        bool seen = false;
        double last = 0.0;
    };
    std::vector<Channel> channels_;
    bool latched_ = false;
    std::string reason_;
    double latched_at_ = 0.0;
    bool was_monitoring_ = false;
    int heard_after_latch_ = 0;
};

// --------------------------------------------------------------- flight modes

struct ModeNames {
    std::string guided;   // the mode that accepts position setpoints
    std::string land;
    std::string rtl;
    std::string loiter;   // brakes to a stop and holds there
};

// "ardupilot" -> GUIDED / LAND / RTL; anything else -> PX4's names.
ModeNames mode_names(const std::string &autopilot);

// What the landing state machine is doing, as far as mode enforcement cares.
enum class Phase {
    Algorithm,   // look / move / confirm / descend: wants the guided mode
    Landing,     // the algorithm's own LAND request (can still abort before touchdown)
    Terminal     // forced landing: wants LAND and nothing else
};

struct ModeDecision {
    enum class Kind {
        None,             // nothing to do
        Request,          // ask for `mode`
        AcceptLand,       // autopilot is already landing (its own failsafe, or the pilot): follow it
        EscalateToLand    // guided mode was refused for too long: give up on the algorithm, land
    };
    Kind kind = Kind::None;
    std::string mode;
};

// While latched the pilot can never hand the vehicle back by switching modes:
// any mode other than the expected one is overridden. Not latched -> None.
//   seconds_wanting_guided: how long guided has been wanted without being granted
//   (ArduPilot refuses GUIDED without a position estimate).
ModeDecision enforce_mode(bool latched, Phase phase, const std::string &current_mode,
                          const ModeNames &names, double seconds_wanting_guided,
                          double guided_timeout_s);

// ----------------------------------------------------------- landing plan

struct FailsafePlanInput {
    bool position_known = false;
    double agl_m = 0.0;            // height above ground, metres
    bool agl_valid = false;
    bool camera_ok = false;
    double min_look_agl_m = 4.0;   // lower than this there is nothing to look at
    double max_look_alt_m = 10.0;  // higher than this, come down to here first
};

struct FailsafePlan {
    enum class Kind {
        ForceLand,   // just land here
        LookNow,     // look from the current height
        DescendThenLook
    };
    Kind kind = Kind::ForceLand;
    double look_alt_m = 0.0;
    std::string why;
};

// Never climbs: a drone that lost its link near obstacles must not go up.
FailsafePlan plan_failsafe_landing(const FailsafePlanInput &in);

// Does an autopilot STATUSTEXT announce a failsafe? Case-sensitive substring
// match against `patterns`, unless it also contains one of `ignore`
// (e.g. "Cleared").
bool statustext_is_failsafe(const std::string &text,
                            const std::vector<std::string> &patterns,
                            const std::vector<std::string> &ignore);

// ---------------------------------------------------------------------------
// The flight controller's own failsafe settings (ArduCopter). The Pi acts first;
// these make the flight controller land too, as a backstop if the Pi dies, and keep
// it from fighting the Pi. Values checked against the ArduCopter GCS failsafe page.

struct FcParamWrite {
    std::string name;
    double value = 0.0;
};

struct FcFailsafeCheck {
    std::vector<FcParamWrite> writes;    // what has to change
    std::vector<std::string> missing;    // not reported by the flight controller
};

// FS_OPTIONS bits (value = 1 << bit).
constexpr long kFsOptContinueAutoOnRc = 1;       // bit 0
constexpr long kFsOptContinueAutoOnGcs = 2;      // bit 1
constexpr long kFsOptContinueGuidedOnRc = 4;     // bit 2
constexpr long kFsOptContinueLanding = 8;        // bit 3
constexpr long kFsOptContinuePilotOnGcs = 16;    // bit 4

// FS_GCS_ENABLE = 5 (always Land), FS_GCS_TIMEOUT = gcs_timeout_s,
// FS_THR_ENABLE = 3 (always Land), FS_OPTIONS: bits 2 and 3 set; bits 0, 1 and 4 cleared
// (each would let a failsafe carry on without landing); any other bit kept.
// `current` holds what the flight controller reported; absent names go to `missing`.
// gcs_failsafe = false: FS_GCS_ENABLE = 0 instead (for a ground station whose link only
// goes down to the app: the flight controller never hears it and would refuse to arm).
FcFailsafeCheck check_fc_failsafe(const std::vector<std::pair<std::string, double>> &current,
                                  double gcs_timeout_s, bool gcs_failsafe = true);

}  // namespace safe_landing
