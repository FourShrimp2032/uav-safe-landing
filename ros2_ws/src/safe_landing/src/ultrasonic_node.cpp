// ROS 2 driver for the UART ultrasonic rangefinder on the Pi (CP2102, /dev/ttyUSB0).
//
// Publishes every reading as
//   sensor_msgs/Range      on /landing/range_down/range   (for people and recordings)
//   sensor_msgs/LaserScan  on /landing/range_down/scan    (one beam: what landing_node reads)
// The serial port is reopened by itself if it disappears (cable unplugged, adapter reset).
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/range.hpp>

#include "safe_landing/ultrasonic.hpp"

namespace safe_landing {

namespace {

speed_t baud_constant(int baud) {
    switch (baud) {
        case 9600: return B9600;
        case 19200: return B19200;
        case 38400: return B38400;
        case 57600: return B57600;
        case 115200: return B115200;
        default: return 0;
    }
}

}  // namespace

class UltrasonicNode : public rclcpp::Node {
public:
    UltrasonicNode() : rclcpp::Node("ultrasonic") {
        port_ = declare_parameter<std::string>("port", "/dev/ttyUSB0");
        baud_ = declare_parameter<int>("baud", 9600);
        frame_id_ = declare_parameter<std::string>("frame_id", "range_down");
        min_range_ = declare_parameter<double>("min_range_m", 0.03);
        max_range_ = declare_parameter<double>("max_range_m", 7.5);
        field_of_view_ = declare_parameter<double>("field_of_view_rad", 0.35);
        auto range_topic = declare_parameter<std::string>("range_topic", "/landing/range_down/range");
        auto scan_topic = declare_parameter<std::string>("scan_topic", "/landing/range_down/scan");
        if (baud_constant(baud_) == 0) {
            throw std::invalid_argument("baud must be 9600, 19200, 38400, 57600 or 115200");
        }
        range_pub_ = create_publisher<sensor_msgs::msg::Range>(range_topic, rclcpp::SensorDataQoS());
        scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>(scan_topic, rclcpp::SensorDataQoS());
        last_good_ = now().seconds();
        timer_ = create_wall_timer(std::chrono::milliseconds(20), [this] { tick(); });
        RCLCPP_INFO(get_logger(), "ultrasonic on %s at %d baud -> %s, %s", port_.c_str(), baud_,
                    range_topic.c_str(), scan_topic.c_str());
    }

    ~UltrasonicNode() override { close_port(); }

private:
    bool open_port() {
        fd_ = ::open(port_.c_str(), O_RDONLY | O_NOCTTY | O_NONBLOCK);
        if (fd_ < 0) {
            return false;
        }
        termios tty{};
        if (tcgetattr(fd_, &tty) != 0) {
            close_port();
            return false;
        }
        cfmakeraw(&tty);
        cfsetispeed(&tty, baud_constant(baud_));
        cfsetospeed(&tty, baud_constant(baud_));
        tty.c_cflag |= CLOCAL | CREAD;
        tty.c_cflag &= ~(PARENB | CSTOPB | CRTSCTS);
        tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
        tty.c_cc[VMIN] = 0;
        tty.c_cc[VTIME] = 0;
        if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
            close_port();
            return false;
        }
        tcflush(fd_, TCIFLUSH);
        RCLCPP_INFO(get_logger(), "opened %s", port_.c_str());
        return true;
    }

    void close_port() {
        if (fd_ >= 0) {
            ::close(fd_);
            fd_ = -1;
        }
    }

    void tick() {
        double t = now().seconds();
        if (fd_ < 0) {
            if (t - last_open_try_ < 2.0) {
                return;
            }
            last_open_try_ = t;
            if (!open_port()) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "cannot open %s: %s",
                                     port_.c_str(), std::strerror(errno));
                return;
            }
        }
        std::uint8_t buffer[256];
        while (true) {
            ssize_t n = ::read(fd_, buffer, sizeof(buffer));
            if (n > 0) {
                bytes_ += n;
                for (int mm : parser_.feed(buffer, static_cast<std::size_t>(n))) {
                    publish(mm);
                }
                continue;
            }
            if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
                break;   // nothing more for now
            }
            // n == 0 on a tty with VMIN=0 just means no data; any other error = port gone.
            if (n == 0) {
                break;
            }
            RCLCPP_WARN(get_logger(), "%s read failed (%s), reopening", port_.c_str(),
                        std::strerror(errno));
            close_port();
            return;
        }
        if (t - last_good_ > 2.0) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                 "no valid reading for %.0f s (%ld bytes, %ld bad frames so far): "
                                 "check wiring, baud and that the sensor is the 0xFF-frame type",
                                 t - last_good_, bytes_, parser_.bad_frames());
        }
    }

    void publish(int mm) {
        if (mm <= 0) {
            return;   // 0 = no echo on some firmware: not a distance
        }
        last_good_ = now().seconds();
        float metres = static_cast<float>(mm) / 1000.0f;
        auto stamp = now();

        sensor_msgs::msg::Range range;
        range.header.stamp = stamp;
        range.header.frame_id = frame_id_;
        range.radiation_type = sensor_msgs::msg::Range::ULTRASOUND;
        range.field_of_view = static_cast<float>(field_of_view_);
        range.min_range = static_cast<float>(min_range_);
        range.max_range = static_cast<float>(max_range_);
        range.range = metres;
        range_pub_->publish(range);

        sensor_msgs::msg::LaserScan scan;
        scan.header = range.header;
        scan.angle_min = 0.0f;
        scan.angle_max = 0.0f;
        scan.angle_increment = 0.0f;
        scan.range_min = range.min_range;
        scan.range_max = range.max_range;
        scan.ranges = {metres};   // landing_node ignores it if outside [range_min, range_max]
        scan_pub_->publish(scan);
    }

    std::string port_;
    int baud_ = 9600;
    std::string frame_id_;
    double min_range_ = 0.03;
    double max_range_ = 7.5;
    double field_of_view_ = 0.35;
    int fd_ = -1;
    double last_open_try_ = -1e9;
    double last_good_ = 0.0;
    long bytes_ = 0;
    UltrasonicParser parser_;
    rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr range_pub_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace safe_landing

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<safe_landing::UltrasonicNode>());
    } catch (const std::exception &error) {
        RCLCPP_ERROR(rclcpp::get_logger("ultrasonic"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
