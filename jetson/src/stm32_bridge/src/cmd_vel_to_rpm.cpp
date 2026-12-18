#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"
#include "std_msgs/msg/string.hpp"

namespace
{
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Twist = geometry_msgs::msg::Twist;
using Targets = std_msgs::msg::Int32MultiArray;
using Text = std_msgs::msg::String;

constexpr double wheel_radius = 0.04;
constexpr double half_wheelbase = 0.10;
constexpr double half_track = 0.105;
constexpr double max_rpm = 35.0;
constexpr double pi = 3.14159265358979323846;
constexpr auto command_timeout = 200ms;
constexpr auto publish_period = 50ms;

// Wheel order and positive directions match the STM32 and keyboard controls.
bool calculate_targets(const Twist & velocity, std::array<int32_t, 4> & targets)
{
  const double vx = velocity.linear.x;
  const double vy = velocity.linear.y;
  const double yaw = velocity.angular.z;
  if (!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(yaw) ||
    velocity.linear.z != 0.0 || velocity.angular.x != 0.0 || velocity.angular.y != 0.0)
  {
    return false;
  }

  const double turn = (half_wheelbase + half_track) * yaw;
  const std::array<double, 4> wheel_speeds{
    vx - vy - turn,
    vx + vy + turn,
    vx + vy - turn,
    vx - vy + turn,
  };
  double peak = 0.0;
  for (double speed : wheel_speeds) {
    if (!std::isfinite(speed)) { return false; }
    peak = std::max(peak, std::abs(speed));
  }

  const double max_wheel_speed = max_rpm * (2.0 * pi * wheel_radius) / 60.0;
  const double scale = peak > max_wheel_speed ? max_wheel_speed / peak : 1.0;
  const double speed_to_rpm_tenths = 600.0 / (2.0 * pi * wheel_radius);
  for (size_t i = 0; i < targets.size(); ++i) {
    // Scale every wheel equally to preserve the requested motion direction.
    const double rpm_tenths = wheel_speeds[i] * scale * speed_to_rpm_tenths;
    targets[i] = static_cast<int32_t>(std::lround(rpm_tenths));
  }
  return true;
}

class CmdVelToRpm : public rclcpp::Node
{
public:
  CmdVelToRpm() : Node("cmd_vel_to_rpm")
  {
    auto qos = rclcpp::QoS(1);
    qos.lifespan(150ms);
    output_ = create_publisher<Targets>("/stm32/auto_rpm", qos);
    velocity_ = create_subscription<Twist>(
      "/cmd_vel", rclcpp::QoS(1), [this](Twist::ConstSharedPtr message) {on_velocity(*message);});
    reply_ = create_subscription<Text>("/stm32/reply", 10, [this](Text::ConstSharedPtr message) {
      if (link_ready_ && message->data.rfind("ERR ", 0) == 0) {
        latch_stop(message->data.c_str());
      }
    });
    request_ = create_subscription<Text>("/stm32/request", 10, [this](Text::ConstSharedPtr message) {
      if (message->data == "STOP") { latch_stop("STOP requested"); }
    });
    timer_ = create_wall_timer(publish_period, [this]() {update();});
  }

private:
  void publish_targets()
  {
    Targets message;
    message.data.assign(targets_.begin(), targets_.end());
    output_->publish(message);
  }

  void stop(bool force = false)
  {
    const bool send_zero = active_ || force;
    active_ = false;
    targets_.fill(0);
    if (send_zero && link_ready_) { publish_targets(); }
  }

  void latch_stop(const char * reason)
  {
    if (!require_zero_) {
      RCLCPP_WARN(get_logger(), "%s; waiting for a zero cmd_vel before resuming", reason);
      require_zero_ = true;
      stop(true);
    }
  }

  void on_velocity(const Twist & message)
  {
    if (!link_ready_) { return; }
    std::array<int32_t, 4> next{};
    if (!calculate_targets(message, next)) {
      latch_stop("Invalid planar velocity command");
      return;
    }
    if (message.linear.x == 0.0 && message.linear.y == 0.0 && message.angular.z == 0.0) {
      stop(require_zero_);
      require_zero_ = false;
      return;
    }
    if (require_zero_) { return; }
    if (std::all_of(next.begin(), next.end(), [](int32_t value) {return value == 0;})) {
      stop();
      return;
    }
    targets_ = next;
    last_command_ = Clock::now();
    active_ = true;
  }

  void update()
  {
    if (output_->get_subscription_count() == 0) {
      link_ready_ = false;
      stop();
      return;
    }
    if (!link_ready_) {
      link_ready_ = true;
      stop(true);
      return;
    }
    if (!active_) { return; }
    if (Clock::now() - last_command_ >= command_timeout) {
      RCLCPP_WARN(get_logger(), "cmd_vel timed out; stopping wheels");
      stop();
      return;
    }
    publish_targets();
  }

  rclcpp::Publisher<Targets>::SharedPtr output_;
  rclcpp::Subscription<Twist>::SharedPtr velocity_;
  rclcpp::Subscription<Text>::SharedPtr reply_, request_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::array<int32_t, 4> targets_{};
  Clock::time_point last_command_{};
  bool active_ = false;
  bool link_ready_ = false;
  bool require_zero_ = false;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CmdVelToRpm>());
  rclcpp::shutdown();
  return 0;
}
