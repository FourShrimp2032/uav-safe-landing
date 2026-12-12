#include "safe_landing/link_failsafe.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <utility>
#include <map>

namespace safe_landing {

LinkWatchdog::LinkWatchdog(std::vector<LinkChannelConfig> channels) {
    for (LinkChannelConfig &config : channels) {
        Channel channel;
        channel.config = std::move(config);
        channels_.push_back(std::move(channel));
    }
}

void LinkWatchdog::feed(int channel, double now) {
    if (channel < 0 || channel >= channel_count()) {
        return;
    }
    Channel &c = channels_[channel];
    c.seen = true;
    c.last = now;
    if (latched_) {
        ++heard_after_latch_;   // counted for the log, never acted on
    }
}

void LinkWatchdog::force_trip(const std::string &reason, double now) {
    if (latched_) {
        return;
    }
    latched_ = true;
    reason_ = reason;
    latched_at_ = now;
}

void LinkWatchdog::update(double now, bool monitoring) {
    if (latched_) {
        return;   // one-way
    }
    if (!monitoring) {
        was_monitoring_ = false;
        return;
    }
    if (!was_monitoring_) {
        was_monitoring_ = true;
        for (Channel &c : channels_) {
            if (c.seen) {
                c.last = std::max(c.last, now);   // fresh timeout from the moment of arming
            }
        }
        return;
    }
    for (const Channel &c : channels_) {
        if (!c.seen || c.config.timeout_s <= 0.0) {
            continue;
        }
        double quiet = now - c.last;
        if (quiet > c.config.timeout_s) {
            latched_ = true;
            latched_at_ = now;
            std::ostringstream text;
            text << c.config.name << " silent for " << std::fixed << std::setprecision(1)
                 << quiet << " s";
            reason_ = text.str();
            return;
        }
    }
}

bool LinkWatchdog::seen(int channel) const {
    return channel >= 0 && channel < channel_count() && channels_[channel].seen;
}

const std::string &LinkWatchdog::name(int channel) const {
    static const std::string none;
    return channel >= 0 && channel < channel_count() ? channels_[channel].config.name : none;
}

double LinkWatchdog::silence(int channel, double now) const {
    if (!seen(channel)) {
        return 0.0;
    }
    return now - channels_[channel].last;
}

ModeNames mode_names(const std::string &autopilot) {
    if (autopilot == "ardupilot") {
        return {"GUIDED", "LAND", "RTL", "LOITER"};
    }
    return {"OFFBOARD", "AUTO.LAND", "AUTO.RTL", "AUTO.LOITER"};
}

ModeDecision enforce_mode(bool latched, Phase phase, const std::string &current_mode,
                          const ModeNames &names, double seconds_wanting_guided,
                          double guided_timeout_s) {
    using Kind = ModeDecision::Kind;
    if (!latched) {
        return {};
    }
    if (phase == Phase::Terminal) {
        if (current_mode != names.land) {
            return {Kind::Request, names.land};
        }
        return {};
    }
    if (phase == Phase::Landing) {
        if (current_mode != names.land) {
            return {Kind::Request, names.land};
        }
        return {};
    }
    // Algorithm phase.
    if (current_mode == names.land) {
        return {Kind::AcceptLand, names.land};
    }
    if (current_mode != names.guided) {
        if (seconds_wanting_guided > guided_timeout_s) {
            return {Kind::EscalateToLand, names.land};
        }
        return {Kind::Request, names.guided};
    }
    return {};
}

FailsafePlan plan_failsafe_landing(const FailsafePlanInput &in) {
    using Kind = FailsafePlan::Kind;
    if (!in.position_known || !in.agl_valid || !std::isfinite(in.agl_m)) {
        return {Kind::ForceLand, 0.0, "no height estimate, landing straight down"};
    }
    if (!in.camera_ok) {
        return {Kind::ForceLand, 0.0, "no camera, landing straight down"};
    }
    if (in.agl_m < in.min_look_agl_m) {
        return {Kind::ForceLand, 0.0, "already low, landing straight down"};
    }
    if (in.agl_m > in.max_look_alt_m + 1.0) {
        return {Kind::DescendThenLook, in.max_look_alt_m,
                "descending to look height before choosing a spot"};
    }
    return {Kind::LookNow, in.agl_m, "looking for a spot from the current height"};
}

bool statustext_is_failsafe(const std::string &text,
                            const std::vector<std::string> &patterns,
                            const std::vector<std::string> &ignore) {
    for (const std::string &word : ignore) {
        if (!word.empty() && text.find(word) != std::string::npos) {
            return false;
        }
    }
    for (const std::string &word : patterns) {
        if (!word.empty() && text.find(word) != std::string::npos) {
            return true;
        }
    }
    return false;
}

FcFailsafeCheck check_fc_failsafe(const std::vector<std::pair<std::string, double>> &current,
                                  double gcs_timeout_s, bool gcs_failsafe) {
    std::map<std::string, double> have(current.begin(), current.end());
    FcFailsafeCheck out;
    auto want = [&](const std::string &name, double value, double tolerance) {
        auto found = have.find(name);
        if (found == have.end()) {
            out.missing.push_back(name);
        } else if (std::abs(found->second - value) > tolerance) {
            out.writes.push_back({name, value});
        }
    };
    if (gcs_failsafe) {
        want("FS_GCS_ENABLE", 5.0, 0.01);
        want("FS_GCS_TIMEOUT", gcs_timeout_s, 0.05);
    } else {
        want("FS_GCS_ENABLE", 0.0, 0.01);
    }
    want("FS_THR_ENABLE", 3.0, 0.01);
    // GUID_OPTIONS bit 3 (8) makes the GUIDED_NOGPS thrust a raw throttle; the no-position
    // landing needs it as a climb rate (0.5 = hold height), so the bit is cleared.
    auto guided = have.find("GUID_OPTIONS");
    if (guided != have.end()) {
        long bits = std::lround(guided->second);
        if (bits & 8) {
            out.writes.push_back({"GUID_OPTIONS", static_cast<double>(bits & ~8L)});
        }
    }
    auto options = have.find("FS_OPTIONS");
    if (options == have.end()) {
        out.missing.push_back("FS_OPTIONS");
    } else {
        long bits = std::lround(options->second);
        long wanted = (bits | kFsOptContinueGuidedOnRc | kFsOptContinueLanding) &
                      ~(kFsOptContinueAutoOnRc | kFsOptContinueAutoOnGcs |
                        kFsOptContinuePilotOnGcs);
        if (wanted != bits) {
            out.writes.push_back({"FS_OPTIONS", static_cast<double>(wanted)});
        }
    }
    return out;
}

}  // namespace safe_landing
