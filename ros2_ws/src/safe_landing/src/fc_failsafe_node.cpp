// Makes the flight controller's own failsafes land (ArduCopter), so the drone lands on a
// lost link even if the Pi or this software dies. Runs at boot next to the landing node:
//   1. waits for MAVROS to connect to the flight controller,
//   2. reads FS_GCS_ENABLE, FS_GCS_TIMEOUT, FS_THR_ENABLE, FS_OPTIONS,
//   3. writes only the ones that differ (see check_fc_failsafe), never while armed,
//   4. reads them back and reports. It checks again whenever the flight controller reconnects.
// apply:=false only reports. Output: the log and /landing/fc_failsafe (latched).
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <mavros_msgs/msg/state.hpp>
#include <mavros_msgs/srv/param_pull.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "safe_landing/link_failsafe.hpp"

namespace {

using safe_landing::FcFailsafeCheck;
using safe_landing::check_fc_failsafe;

const std::vector<std::string> kNames = {"FS_GCS_ENABLE", "FS_GCS_TIMEOUT", "FS_THR_ENABLE",
                                         "FS_OPTIONS", "GUID_OPTIONS"};

std::string format_value(double value) {
    std::ostringstream out;
    if (std::abs(value - std::round(value)) < 1e-6) {
        out << static_cast<long>(std::lround(value));
    } else {
        out << value;
    }
    return out.str();
}

class FcFailsafeNode : public rclcpp::Node {
public:
    FcFailsafeNode() : Node("fc_failsafe") {
        apply_ = declare_parameter<bool>("apply", true);
        gcs_timeout_ = declare_parameter<double>("gcs_timeout_s", 40.0);
        gcs_failsafe_ = declare_parameter<bool>("gcs_failsafe", true);
        std::string param_node = declare_parameter<std::string>("param_node", "/mavros/param");
        std::string pull_service =
            declare_parameter<std::string>("pull_service", "/mavros/param/pull");
        std::string state_topic = declare_parameter<std::string>("state_topic", "/mavros/state");

        params_ = std::make_shared<rclcpp::AsyncParametersClient>(this, param_node);
        pull_client_ = create_client<mavros_msgs::srv::ParamPull>(pull_service);
        status_pub_ = create_publisher<std_msgs::msg::String>(
            "/landing/fc_failsafe", rclcpp::QoS(1).transient_local());
        state_sub_ = create_subscription<mavros_msgs::msg::State>(
            state_topic, 10, [this](mavros_msgs::msg::State::ConstSharedPtr message) {
                if (connected_ && !message->connected) {
                    report("flight controller disconnected; will check again on reconnect", false);
                    stage_ = Stage::WaitFcu;
                }
                connected_ = message->connected;
                armed_ = message->armed;
            });
        timer_ = create_wall_timer(std::chrono::seconds(1), [this] { tick(); });
        RCLCPP_INFO(get_logger(), "fc_failsafe: %s FS_* on the flight controller (GCS failsafe %s)",
                    apply_ ? "checking and setting" : "only checking",
                    gcs_failsafe_ ? ("Land after " + std::to_string(static_cast<int>(gcs_timeout_)) +
                                     " s").c_str() : "off");
    }

private:
    enum class Stage { WaitFcu, Pull, Read, Write, Verify, Done };

    void tick() {
        if (busy_) {
            if (now() - busy_since_ > 30.0) {
                busy_ = false;   // a request never answered: try that step again
                RCLCPP_WARN(get_logger(), "fc_failsafe: no answer from MAVROS in 30 s, retrying");
            }
            return;
        }
        switch (stage_) {
            case Stage::WaitFcu:
                if (connected_) {
                    stage_ = Stage::Pull;
                    stage_since_ = now();
                    attempts_ = 0;
                }
                break;
            case Stage::Pull: pull(); break;
            case Stage::Read: read(); break;
            case Stage::Write: write(); break;
            case Stage::Verify:
                if (now() - stage_since_ > 2.0) {
                    read();
                }
                break;
            case Stage::Done: break;
        }
    }

    // Ask MAVROS for the flight controller's parameter list. If the service is not
    // there, reading still works once MAVROS has fetched the list by itself.
    void pull() {
        if (!pull_client_->service_is_ready()) {
            if (now() - stage_since_ > 10.0) {
                go(Stage::Read);
            }
            return;
        }
        auto request = std::make_shared<mavros_msgs::srv::ParamPull::Request>();
        request->force_pull = false;
        start_busy();
        pull_client_->async_send_request(
            request, [this](rclcpp::Client<mavros_msgs::srv::ParamPull>::SharedFuture future) {
                busy_ = false;
                auto response = future.get();
                RCLCPP_INFO(get_logger(), "fc_failsafe: parameter list %s (%u received)",
                            response->success ? "fetched" : "not fetched yet",
                            response->param_received);
                go(Stage::Read);
            });
    }

    void read() {
        if (!params_->service_is_ready()) {
            if (now() - stage_since_ > 30.0 && !warned_service_) {
                warned_service_ = true;
                report("cannot reach the MAVROS parameter services (" +
                       std::string("check: ros2 service list | grep param)"), true);
            }
            return;
        }
        start_busy();
        params_->get_parameters(
            kNames, [this](std::shared_future<std::vector<rclcpp::Parameter>> future) {
                busy_ = false;
                on_read(future.get());
            });
    }

    void on_read(const std::vector<rclcpp::Parameter> &values) {
        std::vector<std::pair<std::string, double>> current;
        for (const rclcpp::Parameter &parameter : values) {
            if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
                current.emplace_back(parameter.get_name(),
                                     static_cast<double>(parameter.as_int()));
                integer_[parameter.get_name()] = true;
            } else if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
                current.emplace_back(parameter.get_name(), parameter.as_double());
                integer_[parameter.get_name()] = false;
            }
        }
        current_ = current;
        check_ = check_fc_failsafe(current, gcs_timeout_, gcs_failsafe_);

        // Right after boot MAVROS may still be fetching the list and hold only some of the
        // four: keep reading for up to 2 min before calling any of them missing.
        bool waiting = now() - stage_since_ < 120.0;
        if (current.empty() || (!check_.missing.empty() && waiting)) {
            if (!waiting && !warned_missing_) {
                warned_missing_ = true;
                report("flight controller parameters still not available after 2 min", true);
            }
            stage_ = Stage::Read;
            return;
        }
        if (check_.writes.empty()) {
            std::string text = "flight controller failsafe OK: " + describe();
            if (!check_.missing.empty()) {
                text += "; NOT reported by the firmware: " + join(check_.missing);
            }
            report(text, !check_.missing.empty());
            go(Stage::Done);
            return;
        }
        if (stage_ == Stage::Verify) {
            if (++attempts_ >= 3) {
                report("flight controller did not take: " + describe_writes() +
                       ". Set them by hand in Mission Planner / QGroundControl.", true);
                go(Stage::Done);
                return;
            }
        }
        if (!apply_) {
            report("flight controller failsafe NOT set (apply is off). Needed: " +
                   describe_writes(), true);
            go(Stage::Done);
            return;
        }
        go(Stage::Write);
    }

    void write() {
        if (armed_) {
            if (!warned_armed_) {
                warned_armed_ = true;
                RCLCPP_WARN(get_logger(), "fc_failsafe: armed; will write %s after disarming",
                            describe_writes().c_str());
            }
            return;
        }
        warned_armed_ = false;
        std::vector<rclcpp::Parameter> parameters;
        for (const auto &write : check_.writes) {
            // Write with the type the flight controller reported.
            if (integer_[write.name]) {
                parameters.emplace_back(write.name,
                                        static_cast<int64_t>(std::lround(write.value)));
            } else {
                parameters.emplace_back(write.name, write.value);
            }
        }
        RCLCPP_WARN(get_logger(), "fc_failsafe: writing %s", describe_writes().c_str());
        start_busy();
        params_->set_parameters(
            parameters,
            [this](std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> future) {
                busy_ = false;
                for (const auto &result : future.get()) {
                    if (!result.successful) {
                        RCLCPP_WARN(get_logger(), "fc_failsafe: a write was refused: %s",
                                    result.reason.c_str());
                    }
                }
                go(Stage::Verify);
            });
    }

    std::string describe() const {
        std::string text;
        for (const auto &[name, value] : current_) {
            text += (text.empty() ? "" : ", ") + name + "=" + format_value(value);
        }
        return text;
    }

    std::string describe_writes() const {
        std::string text;
        for (const auto &write : check_.writes) {
            double from = 0.0;
            for (const auto &[name, value] : current_) {
                if (name == write.name) {
                    from = value;
                }
            }
            text += (text.empty() ? "" : ", ") + write.name + " " + format_value(from) +
                    " -> " + format_value(write.value);
        }
        return text;
    }

    static std::string join(const std::vector<std::string> &items) {
        std::string text;
        for (const std::string &item : items) {
            text += (text.empty() ? "" : ", ") + item;
        }
        return text;
    }

    void report(const std::string &text, bool problem) {
        if (problem) {
            RCLCPP_ERROR(get_logger(), "fc_failsafe: %s", text.c_str());
        } else {
            RCLCPP_INFO(get_logger(), "fc_failsafe: %s", text.c_str());
        }
        std_msgs::msg::String message;
        message.data = text;
        status_pub_->publish(message);
    }

    void go(Stage next) {
        stage_ = next;
        stage_since_ = now();
    }
    void start_busy() {
        busy_ = true;
        busy_since_ = now();
    }
    double now() const {
        return std::chrono::duration<double>(
                   std::chrono::steady_clock::now().time_since_epoch()).count();
    }

    bool apply_ = true;
    double gcs_timeout_ = 40.0;
    bool gcs_failsafe_ = true;
    std::shared_ptr<rclcpp::AsyncParametersClient> params_;
    rclcpp::Client<mavros_msgs::srv::ParamPull>::SharedPtr pull_client_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
    rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub_;
    rclcpp::TimerBase::SharedPtr timer_;

    Stage stage_ = Stage::WaitFcu;
    double stage_since_ = 0.0;
    bool busy_ = false;
    double busy_since_ = 0.0;
    int attempts_ = 0;
    bool connected_ = false;
    bool armed_ = false;
    bool warned_service_ = false;
    bool warned_missing_ = false;
    bool warned_armed_ = false;
    std::vector<std::pair<std::string, double>> current_;
    std::map<std::string, bool> integer_;
    FcFailsafeCheck check_;
};

}  // namespace

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<FcFailsafeNode>());
    rclcpp::shutdown();
    return 0;
}
