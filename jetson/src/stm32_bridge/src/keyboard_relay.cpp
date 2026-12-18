#include <algorithm>
#include <charconv>
#include <utility>
#include <vector>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>

#include <poll.h>
#include <unistd.h>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Targets = std_msgs::msg::Int32MultiArray;
enum class DriveMode { Pwm, Rpm };
using Text = std_msgs::msg::String;

class KeyboardRelay : public rclcpp::Node
{
public:
  KeyboardRelay() : Node("keyboard_relay")
  {
    auto qos = rclcpp::QoS(1);
    qos.lifespan(150ms);
    pwm_drive_ = create_publisher<Targets>("/stm32/pwm", qos);
    rpm_drive_ = create_publisher<Targets>("/stm32/rpm", qos);
    reply_ = create_subscription<Text>("/stm32/reply", 10, [this](Text::ConstSharedPtr message) {
      if (message->data.rfind("ERR ", 0) == 0 && active_) {
        stop(true);
      }
      send(message->data);
    });
    telemetry_ = create_subscription<Text>(
      "/stm32/telemetry", 10, [](Text::ConstSharedPtr message) {send(message->data);});
  }

  void run(rclcpp::executors::SingleThreadedExecutor & executor)
  {
    const auto discovery_deadline = Clock::now() + 8s;
    while (rclcpp::ok() && (!pwm_drive_->get_subscription_count() || !reply_->get_publisher_count())) {
      if (Clock::now() >= discovery_deadline) {
        throw std::runtime_error("Start serial_bridge on the Jetson first.");
      }
      executor.spin_some();
      rclcpp::sleep_for(20ms);
    }
    if (!rclcpp::ok()) { return; }
    send("READY");
    while (rclcpp::ok()) {
      executor.spin_some();
      if (active_ && Clock::now() >= expires_) {
        stop(true);
        send("ERR KEYBOARD INPUT TIMEOUT");
      }
      pollfd stdin_poll{STDIN_FILENO, POLLIN, 0};
      const int ready = ::poll(&stdin_poll, 1, 10);
      if (ready < 0 && errno == EINTR) { continue; }
      if (ready < 0 || (stdin_poll.revents & (POLLERR | POLLNVAL))) { break; }
      if (ready > 0) {
        char buffer[256];
        const auto count = ::read(STDIN_FILENO, buffer, sizeof(buffer));
        if (count <= 0) { break; }
        for (ssize_t i = 0; i < count; ++i) {
          const char byte = buffer[i];
          if (byte == '\n') {
            if (!discard_) { handle_line(); }
            line_.clear();
            discard_ = false;
          } else if (line_.size() == 64) {
            discard_ = true;
          } else if (!discard_) {
            line_ += byte;
          }
        }
      }
    }
    if (active_ && rclcpp::ok()) { stop(false); }
  }

private:
  static void send(const std::string & text)
  {
    std::cout << text << '\n' << std::flush;
  }

  void publish_target()
  {
    Targets message;
    message.data = target_;
    (mode_ == DriveMode::Rpm ? rpm_drive_ : pwm_drive_)->publish(message);
  }

  void stop(bool require_stop)
  {
    active_ = false;
    require_stop_ = require_stop;
    target_ = {0, 0, 0, 0};
    publish_target();
  }

  void handle_line()
  {
    if (!line_.empty() && line_.back() == '\r') { line_.pop_back(); }
    if (line_ == "STOP") {
      stop(false);
      return;
    }
    const auto now = Clock::now();
    if (active_ && now >= expires_) {
      stop(true);
      send("ERR KEYBOARD INPUT TIMEOUT");
    }
    if (require_stop_) { return; }
    if (line_ == "HOLD" && active_) {
      expires_ = now + 220ms;
      publish_target();
      return;
    }
    const bool rpm = line_.rfind("RPM ", 0) == 0;
    if (!rpm && line_.rfind("PWM ", 0) != 0) { return; }
    const auto mode = rpm ? DriveMode::Rpm : DriveMode::Pwm;
    const int limit = rpm ? 150 : 1000;
    std::istringstream input(line_.substr(sizeof("PWM ") - 1));
    std::vector<int32_t> values;
    std::string token;
    while (input >> token) {
      int32_t value;
      const auto end = token.data() + token.size();
      const auto result = std::from_chars(token.data(), end, value);
      if (result.ec != std::errc{} || result.ptr != end || value < -limit || value > limit ||
        values.size() == 4)
      {
        stop(true);
        send(rpm ? "ERR KEYBOARD RPM RANGE" : "ERR KEYBOARD PWM RANGE");
        return;
      }
      values.push_back(value);
    }
    if (values.size() != 4) {
      stop(true);
      send(rpm ? "ERR KEYBOARD RPM COUNT" : "ERR KEYBOARD PWM COUNT");
      return;
    }
    const bool moving = std::any_of(values.begin(), values.end(), [](int32_t value) {return value != 0;});
    if (!moving) {
      stop(false);
      return;
    }
    if (active_ && mode != mode_) {
      stop(true);
      send("ERR MODE SWITCH REQUIRES STOP");
      return;
    }
    if (rpm && !rpm_drive_->get_subscription_count()) {
      stop(true);
      send("ERR RPM BRIDGE UNAVAILABLE");
      return;
    }
    mode_ = mode;
    active_ = true;
    target_ = std::move(values);
    expires_ = now + 220ms;
    publish_target();
  }

  rclcpp::Publisher<Targets>::SharedPtr pwm_drive_, rpm_drive_;
  DriveMode mode_ = DriveMode::Pwm;
  rclcpp::Subscription<Text>::SharedPtr reply_, telemetry_;
  std::vector<int32_t> target_;
  Clock::time_point expires_{};
  std::string line_;
  bool active_ = false;
  bool require_stop_ = false;
  bool discard_ = false;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    auto node = std::make_shared<KeyboardRelay>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    node->run(executor);
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
