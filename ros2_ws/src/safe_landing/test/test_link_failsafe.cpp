#include <iostream>
#include <string>
#include <vector>

#include "safe_landing/link_failsafe.hpp"

namespace {

using namespace safe_landing;
int failures = 0;

void check(bool condition, const std::string &name) {
    if (!condition) {
        std::cerr << "FAIL: " << name << '\n';
        ++failures;
    }
}

LinkWatchdog make() {
    return LinkWatchdog({{"gcs", 2.0}, {"joystick", 1.0}});
}

void test_never_connected_never_trips() {
    LinkWatchdog dog = make();
    for (double t = 0; t < 60.0; t += 0.01) {
        dog.update(t, true);
    }
    check(!dog.latched(), "a link that was never heard cannot trip the failsafe");
}

void test_trips_after_timeout() {
    LinkWatchdog dog = make();
    dog.update(0.0, true);
    for (double t = 0.0; t <= 5.0; t += 0.1) {
        dog.feed(0, t);
        dog.feed(1, t);
        dog.update(t, true);
    }
    check(!dog.latched(), "healthy links do not trip");
    // The joystick goes quiet at t = 5.0; its timeout is 1.0 s.
    for (double t = 5.0; t < 6.0; t += 0.01) {
        dog.feed(0, t);
        dog.update(t, true);
    }
    check(!dog.latched(), "not tripped before the timeout");
    dog.update(6.05, true);
    check(dog.latched(), "tripped just after the joystick timeout");
    check(dog.reason().find("joystick") != std::string::npos, "reason names the link");
}

void test_gcs_loss_trips() {
    LinkWatchdog dog = make();
    dog.update(0.0, true);
    dog.feed(0, 0.0);
    dog.update(1.9, true);
    check(!dog.latched(), "1.9 s of GCS silence is within the 2 s limit");
    dog.update(2.1, true);
    check(dog.latched() && dog.reason().find("gcs") != std::string::npos,
          "GCS silence beyond the limit trips");
}

void test_latch_survives_reconnect() {
    LinkWatchdog dog = make();
    dog.update(0.0, true);
    dog.feed(0, 0.0);
    dog.feed(1, 0.0);
    dog.update(3.0, true);
    check(dog.latched(), "tripped");
    std::string reason = dog.reason();
    double when = dog.latched_at();
    // Both links come back and stay healthy for a long time.
    for (double t = 3.0; t < 60.0; t += 0.05) {
        dog.feed(0, t);
        dog.feed(1, t);
        dog.update(t, true);
    }
    check(dog.latched(), "reconnecting does NOT clear the latch");
    check(dog.reason() == reason && dog.latched_at() == when,
          "latch reason and time are not overwritten");
    check(dog.heard_after_latch() > 0, "reconnection is counted for the log");
    dog.update(100.0, false);
    check(dog.latched(), "even disarming does not clear the latch");
}

void test_no_trip_while_disarmed_and_fresh_start_on_arming() {
    LinkWatchdog dog = make();
    dog.feed(0, 0.0);
    dog.feed(1, 0.0);
    // Link went quiet on the ground for 100 s while disarmed: no trip.
    for (double t = 0.0; t < 100.0; t += 0.5) {
        dog.update(t, false);
    }
    check(!dog.latched(), "nothing trips while disarmed");
    dog.update(100.0, true);   // arming: fresh timeout
    check(!dog.latched(), "stale link does not trip at the moment of arming");
    dog.update(100.5, true);
    check(!dog.latched(), "still within the fresh timeout");
    dog.update(101.2, true);
    check(dog.latched(), "a link that stays dead after arming does trip");
}

void test_force_trip() {
    LinkWatchdog dog = make();
    dog.force_trip("autopilot: GCS Failsafe", 7.0);
    check(dog.latched() && dog.latched_at() == 7.0, "force_trip latches");
    dog.force_trip("something else", 9.0);
    check(dog.reason() == "autopilot: GCS Failsafe", "first reason is kept");
}

void test_disabled_channel() {
    LinkWatchdog dog({{"gcs", 0.0}});
    dog.feed(0, 0.0);
    dog.update(0.0, true);
    dog.update(500.0, true);
    check(!dog.latched(), "timeout 0 disables a channel");
    dog.feed(-1, 1.0);
    dog.feed(7, 1.0);
}

void test_mode_names() {
    ModeNames ardu = mode_names("ardupilot");
    check(ardu.guided == "GUIDED" && ardu.land == "LAND" && ardu.rtl == "RTL" &&
              ardu.loiter == "LOITER",
          "ArduPilot mode names");
    ModeNames px4 = mode_names("px4");
    check(px4.guided == "OFFBOARD" && px4.land == "AUTO.LAND" && px4.rtl == "AUTO.RTL",
          "PX4 mode names");
}

void test_enforce_mode() {
    ModeNames n = mode_names("ardupilot");
    using Kind = ModeDecision::Kind;
    check(enforce_mode(false, Phase::Algorithm, "STABILIZE", n, 0, 1.5).kind == Kind::None,
          "not latched: leave the pilot alone");

    ModeDecision d = enforce_mode(true, Phase::Algorithm, "LOITER", n, 0.2, 1.5);
    check(d.kind == Kind::Request && d.mode == "GUIDED", "latched, pilot mode: take GUIDED");
    check(enforce_mode(true, Phase::Algorithm, "GUIDED", n, 0, 1.5).kind == Kind::None,
          "already GUIDED: nothing to do");

    // Autopilot or pilot switched to LAND while the algorithm was still looking.
    d = enforce_mode(true, Phase::Algorithm, "LAND", n, 0, 1.5);
    check(d.kind == Kind::AcceptLand, "LAND during the algorithm is followed, not fought");

    // GUIDED refused for too long (no position estimate): land instead.
    d = enforce_mode(true, Phase::Algorithm, "STABILIZE", n, 2.0, 1.5);
    check(d.kind == Kind::EscalateToLand && d.mode == "LAND", "GUIDED refused: escalate to LAND");

    // Terminal: the pilot reconnects and tries to take over.
    for (const char *mode : {"STABILIZE", "LOITER", "ALT_HOLD", "RTL", "GUIDED", "AUTO"}) {
        d = enforce_mode(true, Phase::Terminal, mode, n, 0, 1.5);
        check(d.kind == Kind::Request && d.mode == "LAND",
              std::string("terminal landing overrides pilot mode ") + mode);
    }
    check(enforce_mode(true, Phase::Terminal, "LAND", n, 0, 1.5).kind == Kind::None,
          "terminal and already LAND: nothing to do");
    d = enforce_mode(true, Phase::Landing, "LOITER", n, 0, 1.5);
    check(d.kind == Kind::Request && d.mode == "LAND", "landing phase keeps LAND");
}

void test_plan() {
    using Kind = FailsafePlan::Kind;
    FailsafePlanInput in;
    in.position_known = true;
    in.agl_valid = true;
    in.camera_ok = true;
    in.min_look_agl_m = 4.0;
    in.max_look_alt_m = 10.0;

    in.agl_m = 8.0;
    FailsafePlan p = plan_failsafe_landing(in);
    check(p.kind == Kind::LookNow && p.look_alt_m == 8.0, "8 m: look from where we are");

    in.agl_m = 10.5;
    p = plan_failsafe_landing(in);
    check(p.kind == Kind::LookNow, "within 1 m above look height: look now");

    in.agl_m = 40.0;
    p = plan_failsafe_landing(in);
    check(p.kind == Kind::DescendThenLook && p.look_alt_m == 10.0, "40 m: come down to 10 m first");

    in.agl_m = 2.0;
    check(plan_failsafe_landing(in).kind == Kind::ForceLand, "2 m: just land");

    in.agl_m = 8.0;
    in.camera_ok = false;
    check(plan_failsafe_landing(in).kind == Kind::ForceLand, "no camera: just land");
    in.camera_ok = true;
    in.agl_valid = false;
    check(plan_failsafe_landing(in).kind == Kind::ForceLand, "no height: just land");
    in.agl_valid = true;
    in.position_known = false;
    check(plan_failsafe_landing(in).kind == Kind::ForceLand, "no position: just land");

    // Never climbs: the plan's look height is never above the current height
    // unless the drone is below look height, where it stays where it is.
    in.position_known = true;
    for (double agl = 4.0; agl <= 60.0; agl += 0.5) {
        in.agl_m = agl;
        p = plan_failsafe_landing(in);
        check(p.kind == Kind::ForceLand || p.look_alt_m <= agl + 1e-9, "plan never climbs");
    }
}

void test_statustext() {
    std::vector<std::string> patterns = {"GCS Failsafe", "Radio Failsafe"};
    std::vector<std::string> ignore = {"Cleared"};
    check(statustext_is_failsafe("GCS Failsafe", patterns, ignore), "GCS failsafe text");
    check(statustext_is_failsafe("Radio Failsafe", patterns, ignore), "radio failsafe text");
    check(!statustext_is_failsafe("Radio Failsafe Cleared", patterns, ignore), "cleared is ignored");
    check(!statustext_is_failsafe("EKF3 IMU0 is using GPS", patterns, ignore), "unrelated text");
    check(!statustext_is_failsafe("anything", {}, {}), "no patterns, no trips");
}

double write_of(const FcFailsafeCheck &c, const std::string &name, double none = -1.0) {
    for (const FcParamWrite &w : c.writes) {
        if (w.name == name) {
            return w.value;
        }
    }
    return none;
}

void test_fc_failsafe_params() {
    // ArduCopter defaults: GCS failsafe off, radio failsafe RTL, FS_OPTIONS 0.
    FcFailsafeCheck c = check_fc_failsafe(
        {{"FS_GCS_ENABLE", 0}, {"FS_GCS_TIMEOUT", 5}, {"FS_THR_ENABLE", 1}, {"FS_OPTIONS", 0}}, 40.0);
    check(c.missing.empty(), "defaults: nothing missing");
    check(c.writes.size() == 4, "defaults: all four change");
    check(write_of(c, "FS_GCS_ENABLE") == 5.0, "GCS failsafe -> Land");
    check(write_of(c, "FS_GCS_TIMEOUT") == 40.0, "GCS timeout -> 40 s");
    check(write_of(c, "FS_THR_ENABLE") == 3.0, "radio failsafe -> Land");
    check(write_of(c, "FS_OPTIONS") == 12.0, "FS_OPTIONS -> 12");

    // Already right: nothing to write (no writes on every boot).
    c = check_fc_failsafe(
        {{"FS_GCS_ENABLE", 5}, {"FS_GCS_TIMEOUT", 40.0000001}, {"FS_THR_ENABLE", 3}, {"FS_OPTIONS", 12}},
        40.0);
    check(c.writes.empty() && c.missing.empty(), "already set: no writes");

    // Unrelated bits are kept (gripper = 32); the ones that skip landing are cleared.
    c = check_fc_failsafe(
        {{"FS_GCS_ENABLE", 5}, {"FS_GCS_TIMEOUT", 40}, {"FS_THR_ENABLE", 3},
         {"FS_OPTIONS", 1 + 2 + 16 + 32}}, 40.0);
    check(c.writes.size() == 1 && write_of(c, "FS_OPTIONS") == 32 + 12,
          "FS_OPTIONS keeps bit 5, clears 0/1/4, sets 2/3");

    // A parameter the firmware does not report is listed, not invented.
    c = check_fc_failsafe({{"FS_GCS_ENABLE", 5}, {"FS_THR_ENABLE", 3}}, 40.0);
    check(c.missing.size() == 2, "missing parameters are reported");
    check(c.writes.empty(), "nothing written for missing parameters");

    // Ground-station failsafe switched off: FS_GCS_ENABLE 0, timeout left alone.
    c = check_fc_failsafe(
        {{"FS_GCS_ENABLE", 5}, {"FS_GCS_TIMEOUT", 40}, {"FS_THR_ENABLE", 3}, {"FS_OPTIONS", 12}},
        40.0, false);
    check(c.writes.size() == 1 && write_of(c, "FS_GCS_ENABLE") == 0.0, "gcs off: FS_GCS_ENABLE -> 0");
    c = check_fc_failsafe(
        {{"FS_GCS_ENABLE", 0}, {"FS_GCS_TIMEOUT", 5}, {"FS_THR_ENABLE", 3}, {"FS_OPTIONS", 12}},
        40.0, false);
    check(c.writes.empty(), "gcs off: timeout not touched");

    // GUID_OPTIONS: bit 3 (raw thrust) is cleared, others kept; absent is not "missing".
    c = check_fc_failsafe({{"FS_GCS_ENABLE", 5}, {"FS_GCS_TIMEOUT", 40}, {"FS_THR_ENABLE", 3},
                           {"FS_OPTIONS", 12}, {"GUID_OPTIONS", 8 + 1}}, 40.0);
    check(c.writes.size() == 1 && write_of(c, "GUID_OPTIONS") == 1.0, "GUID_OPTIONS bit 3 cleared");
    check(c.missing.empty(), "GUID_OPTIONS absent or present is never missing");
}

}  // namespace

int main() {
    test_never_connected_never_trips();
    test_trips_after_timeout();
    test_gcs_loss_trips();
    test_latch_survives_reconnect();
    test_no_trip_while_disarmed_and_fresh_start_on_arming();
    test_force_trip();
    test_disabled_channel();
    test_mode_names();
    test_enforce_mode();
    test_plan();
    test_statustext();
    test_fc_failsafe_params();
    if (failures == 0) {
        std::cout << "All link failsafe tests passed\n";
    }
    return failures == 0 ? 0 : 1;
}
