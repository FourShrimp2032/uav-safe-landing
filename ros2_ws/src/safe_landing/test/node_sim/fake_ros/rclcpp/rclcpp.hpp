#pragma once
// A stand-in for rclcpp, for test/node_sim only. It is NOT ROS: one thread, simulated
// time, every topic and service inside one process, and only the parts of the API that
// landing_node.cpp uses. It lets the real landing node run against a simulated
// flight controller, rangefinder and camera, step by step and repeatably.
#include <algorithm>
#include <chrono>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"

namespace fakeros {

struct Timer {
    double period = 0.0;
    double next = 0.0;
    std::function<void()> callback;
    bool alive = true;
    bool node_default_group = false;   // the node's control thread (step, LOOK)
};

struct World {
    double now = 0.0;
    std::map<std::string, std::vector<std::function<void(const void *)>>> subscribers;
    std::vector<std::shared_ptr<Timer>> timers;
    std::map<std::string, std::function<void(const void *)>> services;
    std::map<std::string, bool> service_down;
    std::map<std::string, std::string> parameters;
    std::vector<std::string> log;
    bool echo = false;
    // > 0: a slow computer. A callback on the node's default group that takes w seconds of
    // wall time here holds that thread for w * cpu_factor of simulated time (its next tick
    // comes no earlier). The watchdog's own group is not held, as on the real executor.
    double cpu_factor = 0.0;
};

inline World &world() {
    static World instance;
    return instance;
}

inline void reset() {
    World &w = world();
    for (auto &timer : w.timers) {
        timer->alive = false;
    }
    w = World();
}

inline void logf(const char *level, const char *format, ...) {
    char buffer[2048];
    va_list args;
    va_start(args, format);
    std::vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);
    char line[2200];
    std::snprintf(line, sizeof(line), "[%8.2f] %s %s", world().now, level, buffer);
    world().log.emplace_back(line);
    if (world().echo) {
        std::printf("%s\n", line);
    }
}

// Deliver a message to every subscriber of `topic` (the node's and the harness's).
template <typename M>
void publish(const std::string &topic, const M &message) {
    auto found = world().subscribers.find(topic);
    if (found == world().subscribers.end()) {
        return;
    }
    auto callbacks = found->second;   // a callback may subscribe more
    for (auto &callback : callbacks) {
        callback(&message);
    }
}

template <typename M>
void subscribe(const std::string &topic, std::function<void(const M &)> callback) {
    world().subscribers[topic].push_back(
        [callback](const void *message) { callback(*static_cast<const M *>(message)); });
}

inline std::shared_ptr<Timer> add_timer(double period, std::function<void()> callback) {
    auto timer = std::make_shared<Timer>();
    timer->period = period;
    timer->next = world().now + period;
    timer->callback = std::move(callback);
    world().timers.push_back(timer);
    return timer;
}

// Run every timer that falls due up to time `until`, in time order.
inline void run_until(double until) {
    World &w = world();
    while (true) {
        std::shared_ptr<Timer> earliest;
        for (auto &timer : w.timers) {
            if (timer->alive && (!earliest || timer->next < earliest->next)) {
                earliest = timer;
            }
        }
        if (!earliest || earliest->next > until + 1e-9) {
            break;
        }
        w.now = earliest->next;
        earliest->next += earliest->period;
        if (earliest->node_default_group && w.cpu_factor > 0.0) {
            auto start = std::chrono::steady_clock::now();
            earliest->callback();
            double busy = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() *
                          w.cpu_factor;
            earliest->next = std::max(earliest->next, w.now + busy);
        } else {
            earliest->callback();
        }
    }
    w.now = until;
}

template <typename T>
T parse_parameter(const std::string &text);

template <>
inline double parse_parameter<double>(const std::string &text) { return std::stod(text); }
template <>
inline int parse_parameter<int>(const std::string &text) { return std::stoi(text); }
template <>
inline bool parse_parameter<bool>(const std::string &text) {
    if (text == "true" || text == "True") return true;
    if (text == "false" || text == "False") return false;
    throw std::invalid_argument("not a bool: " + text);
}
template <>
inline std::string parse_parameter<std::string>(const std::string &text) {
    if (text.size() >= 2 && (text.front() == '"' || text.front() == '\'')) {
        return text.substr(1, text.size() - 2);
    }
    return text;
}
inline std::vector<std::string> split_list(const std::string &text) {
    std::vector<std::string> items;
    std::string body = text;
    if (!body.empty() && body.front() == '[') body = body.substr(1);
    if (!body.empty() && body.back() == ']') body.pop_back();
    std::stringstream stream(body);
    std::string item;
    while (std::getline(stream, item, ',')) {
        size_t a = item.find_first_not_of(" \t");
        size_t b = item.find_last_not_of(" \t");
        if (a != std::string::npos) items.push_back(item.substr(a, b - a + 1));
    }
    return items;
}
template <>
inline std::vector<double> parse_parameter<std::vector<double>>(const std::string &text) {
    std::vector<double> out;
    for (auto &item : split_list(text)) out.push_back(std::stod(item));
    return out;
}
template <>
inline std::vector<std::string> parse_parameter<std::vector<std::string>>(
    const std::string &text) {
    std::vector<std::string> out;
    for (auto &item : split_list(text)) out.push_back(parse_parameter<std::string>(item));
    return out;
}

}  // namespace fakeros

#define RCLCPP_DEBUG(logger, ...) do { (void)(logger); } while (0)
#define RCLCPP_INFO(logger, ...) do { (void)(logger); ::fakeros::logf("INFO", __VA_ARGS__); } while (0)
#define RCLCPP_WARN(logger, ...) do { (void)(logger); ::fakeros::logf("WARN", __VA_ARGS__); } while (0)
#define RCLCPP_ERROR(logger, ...) do { (void)(logger); ::fakeros::logf("ERROR", __VA_ARGS__); } while (0)
#define RCLCPP_WARN_THROTTLE(logger, clock, ms, ...) \
    do { (void)(clock); (void)(ms); RCLCPP_WARN(logger, __VA_ARGS__); } while (0)

namespace rclcpp {

struct Time {
    double s = 0.0;
    double seconds() const { return s; }
    int64_t nanoseconds() const { return static_cast<int64_t>(s * 1e9); }
    operator builtin_interfaces::msg::Time() const {
        builtin_interfaces::msg::Time t;
        t.sec = static_cast<int32_t>(s);
        t.nanosec = static_cast<uint32_t>((s - t.sec) * 1e9);
        return t;
    }
};

struct Clock {
    Time now() const { return Time{::fakeros::world().now}; }
};

struct Logger {};
inline Logger get_logger(const std::string &) { return {}; }

struct QoS {
    QoS(size_t = 10) {}
    QoS &reliable() { return *this; }
    QoS &best_effort() { return *this; }
    QoS &transient_local() { return *this; }
};
struct SensorDataQoS : QoS {};

enum class CallbackGroupType { MutuallyExclusive, Reentrant };
struct CallbackGroup {
    using SharedPtr = std::shared_ptr<CallbackGroup>;
};
struct SubscriptionOptions {
    CallbackGroup::SharedPtr callback_group;
};

struct TimerBase {
    using SharedPtr = std::shared_ptr<TimerBase>;
    std::shared_ptr<::fakeros::Timer> timer;
    ~TimerBase() {
        if (timer) timer->alive = false;
    }
};

template <typename M>
struct Subscription {
    using SharedPtr = std::shared_ptr<Subscription>;
};

template <typename M>
struct Publisher {
    using SharedPtr = std::shared_ptr<Publisher>;
    std::string topic;
    void publish(const M &message) { ::fakeros::publish(topic, message); }
    size_t get_subscription_count() const {
        auto found = ::fakeros::world().subscribers.find(topic);
        return found == ::fakeros::world().subscribers.end() ? 0 : found->second.size();
    }
};

template <typename S>
struct Client {
    using SharedPtr = std::shared_ptr<Client>;
    std::string name;
    bool service_is_ready() const {
        auto &w = ::fakeros::world();
        return w.services.count(name) > 0 && !w.service_down[name];
    }
    // The real call is asynchronous and returns a future; landing_node ignores it.
    void async_send_request(std::shared_ptr<typename S::Request> request) {
        auto &w = ::fakeros::world();
        auto found = w.services.find(name);
        if (found != w.services.end() && !w.service_down[name]) {
            found->second(request.get());
        }
    }
};

class Node {
public:
    explicit Node(const std::string &) {}
    virtual ~Node() = default;

    template <typename T>
    T declare_parameter(const std::string &name, const T &fallback) {
        auto &parameters = ::fakeros::world().parameters;
        auto found = parameters.find(name);
        if (found == parameters.end()) {
            return fallback;
        }
        try {
            return ::fakeros::parse_parameter<T>(found->second);
        } catch (const std::exception &) {
            throw std::runtime_error("parameter " + name + ": cannot parse '" + found->second + "'");
        }
    }

    Clock *get_clock() const {
        static Clock clock;
        return &clock;
    }
    Time now() const { return get_clock()->now(); }
    Logger get_logger() const { return {}; }

    template <typename M, typename F>
    typename Subscription<M>::SharedPtr create_subscription(const std::string &topic,
                                                            const QoS &, F callback,
                                                            const SubscriptionOptions & = {}) {
        std::function<void(std::shared_ptr<const M>)> call = callback;
        ::fakeros::world().subscribers[topic].push_back([call](const void *message) {
            call(std::make_shared<const M>(*static_cast<const M *>(message)));
        });
        return std::make_shared<Subscription<M>>();
    }

    template <typename M>
    typename Publisher<M>::SharedPtr create_publisher(const std::string &topic, const QoS &) {
        auto publisher = std::make_shared<Publisher<M>>();
        publisher->topic = topic;
        return publisher;
    }

    template <typename S>
    typename Client<S>::SharedPtr create_client(const std::string &name) {
        auto client = std::make_shared<Client<S>>();
        client->name = name;
        return client;
    }

    template <typename R, typename P, typename F>
    TimerBase::SharedPtr create_timer(std::chrono::duration<R, P> period, F callback,
                                      CallbackGroup::SharedPtr group = nullptr) {
        auto base = std::make_shared<TimerBase>();
        base->timer = ::fakeros::add_timer(
            std::chrono::duration<double>(period).count(), std::function<void()>(callback));
        base->timer->node_default_group = group == nullptr;
        return base;
    }
    template <typename R, typename P, typename F>
    TimerBase::SharedPtr create_wall_timer(std::chrono::duration<R, P> period, F callback,
                                           CallbackGroup::SharedPtr group = nullptr) {
        return create_timer(period, callback, group);
    }

    CallbackGroup::SharedPtr create_callback_group(CallbackGroupType) {
        return std::make_shared<CallbackGroup>();
    }
};

struct ExecutorOptions {};
namespace executors {
struct MultiThreadedExecutor {
    MultiThreadedExecutor(const ExecutorOptions &, size_t) {}
    void add_node(std::shared_ptr<Node>) {}
    void spin() {}
};
}  // namespace executors
template <typename N>
void spin(std::shared_ptr<N>) {}
inline void init(int, char **) {}
inline void shutdown() {}
inline bool ok() { return true; }

}  // namespace rclcpp
