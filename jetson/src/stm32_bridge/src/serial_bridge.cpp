#include <algorithm>
#include <vector>
#include <cerrno>
#include <chrono>
#include <memory>
#include <string>
#include <stdexcept>
#include <system_error>

#include <fcntl.h>
#include <poll.h>
#include <sys/file.h>
#include <termios.h>
#include <unistd.h>

#include "rclcpp/rclcpp.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"
#include "std_msgs/msg/string.hpp"

namespace
{
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Message = std_msgs::msg::String;
enum class DriveMode { Pwm, Rpm };

const char * mode_name(DriveMode mode)
{
  return mode == DriveMode::Rpm ? "RPM" : "PWM";
}

class SerialPort
{
public:
  explicit SerialPort(const std::string & path)
  {
    fd_ = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0) {
      throw std::system_error(errno, std::generic_category(), "open " + path);
    }
    if (::flock(fd_, LOCK_EX | LOCK_NB) < 0) {
      const int error = errno;
      ::close(fd_);
      throw std::system_error(error, std::generic_category(), "serial port already locked: " + path);
    }
    if (tcgetattr(fd_, &original_) == 0) {
      termios settings = original_;
      cfmakeraw(&settings);
      settings.c_cflag |= CLOCAL | CREAD;
      settings.c_cflag &= ~CRTSCTS;
      if (cfsetispeed(&settings, B115200) == 0 &&
        cfsetospeed(&settings, B115200) == 0 &&
        tcsetattr(fd_, TCSAFLUSH, &settings) == 0)
      {
        return;
      }
    }
    const int error = errno;
    ::close(fd_);
    throw std::system_error(error, std::generic_category(), "configure " + path);
  }

  ~SerialPort()
  {
    tcsetattr(fd_, TCSANOW, &original_);
    ::close(fd_);
  }

  SerialPort(const SerialPort &) = delete;
  SerialPort & operator=(const SerialPort &) = delete;

  bool send(const std::string & command) const
  {
    const auto line = command + "\r\n";
    const auto deadline = Clock::now() + 20ms;
    size_t sent = 0;
    while (sent < line.size() && Clock::now() < deadline) {
      const auto count = ::write(fd_, line.data() + sent, line.size() - sent);
      if (count > 0) {
        sent += static_cast<size_t>(count);
        continue;
      }
      if (count < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
        return false;
      }
      pollfd writable{fd_, POLLOUT, 0};
      const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now());
      if (remaining <= 0ms) { break; }
      const auto ready = ::poll(&writable, 1, static_cast<int>(remaining.count()));
      if (ready < 0 && errno == EINTR) { continue; }
      if (ready <= 0 || (writable.revents & (POLLERR | POLLHUP | POLLNVAL))) { break; }
    }
    return sent == line.size();
  }

  ssize_t read(char * buffer, size_t size) const
  {
    return ::read(fd_, buffer, size);
  }

private:
  int fd_;
  termios original_{};
};

class SerialBridge : public rclcpp::Node
{
public:
  ~SerialBridge() override
  {
    if (driving_) { port_.send("STOP"); }
  }

  SerialBridge()
  : Node("serial_bridge"),
    port_(declare_parameter<std::string>("port", "/dev/ttyACM0"))
  {
    rcl_interfaces::msg::ParameterDescriptor source_descriptor;
    source_descriptor.description = "manual or cmd_vel; selected for the lifetime of this bridge";
    source_descriptor.read_only = true;
    const auto source = declare_parameter<std::string>("control_source", "manual", source_descriptor);
    if (source != "manual" && source != "cmd_vel") {
      throw std::invalid_argument("control_source must be manual or cmd_vel");
    }
    autonomous_ = source == "cmd_vel";
    replies_ = create_publisher<Message>("/stm32/reply", 10);
    telemetry_ = create_publisher<Message>("/stm32/telemetry", 10);
    requests_ = create_subscription<Message>(
      "/stm32/request", 10, [this](Message::ConstSharedPtr message) {
        if (message->data == "STOP") {
          stop(autonomous_);
          return;
        }
        if (message->data != "PING") {
          RCLCPP_WARN(get_logger(), "Expected PING or STOP");
          return;
        }
        if (awaiting_reply_) {
          RCLCPP_WARN(get_logger(), "Already waiting for PONG");
          return;
        }
        if (!port_.send("PING")) {
          publish("ERR SERIAL WRITE");
          return;
        }
        deadline_ = Clock::now() + 750ms;
        attempts_ = 1;
        awaiting_reply_ = true;
      });
    auto qos = rclcpp::QoS(1);
    qos.lifespan(200ms);
    if (autonomous_) {
      rpm_drive_ = create_subscription<Targets>(
        "/stm32/auto_rpm", qos, [this](Targets::ConstSharedPtr message) {on_drive(*message, DriveMode::Rpm);});
    } else {
      pwm_drive_ = create_subscription<Targets>(
        "/stm32/pwm", qos, [this](Targets::ConstSharedPtr message) {on_drive(*message, DriveMode::Pwm);});
      rpm_drive_ = create_subscription<Targets>(
        "/stm32/rpm", qos, [this](Targets::ConstSharedPtr message) {on_drive(*message, DriveMode::Rpm);});
    }
    timer_ = create_wall_timer(10ms, [this]() {poll_serial();});
    RCLCPP_INFO(get_logger(), "Control source: %s; listening for PING/STOP on /stm32/request", source.c_str());
  }

private:
  using Targets = std_msgs::msg::Int32MultiArray;

  void stop(bool require_zero)
  {
    driving_ = false;
    waiting_for_ack_ = false;
    require_zero_ = require_zero;
    if (!port_.send("STOP")) { publish("ERR SERIAL WRITE"); }
  }

  void on_drive(const Targets & message, DriveMode mode)
  {
    const auto & values = message.data;
    const int limit = mode == DriveMode::Rpm ? 350 : 1000;
    if (values.size() != 4 ||
      std::any_of(values.begin(), values.end(), [limit](int32_t value) {
        return value < -limit || value > limit;
      }))
    {
      stop(true);
      publish(std::string("ERR ") + mode_name(mode) + " RANGE");
      return;
    }
    if (std::all_of(values.begin(), values.end(), [](int32_t value) {return value == 0;})) {
      stop(false);
      return;
    }
    if (require_zero_) { return; }
    if (driving_ && mode != mode_) {
      stop(true);
      publish("ERR MODE SWITCH REQUIRES STOP");
      return;
    }
    const auto now = Clock::now();
    if (driving_ && now >= drive_expires_) {
      stop(true);
      publish(std::string("ERR ") + mode_name(mode_) + " INPUT TIMEOUT");
      return;
    }
    drive_expires_ = now + 250ms;
    if (driving_ && values == target_) { return; }
    if (waiting_for_ack_) { return; }
    mode_ = mode;
    target_ = values;
    driving_ = true;
    waiting_for_ack_ = true;
    ack_deadline_ = now + 180ms;
    next_hold_ = now + 100ms;
    // Four values follow the STM32 order: front-left, front-right, rear-left, rear-right.
    std::string command = mode_name(mode_);
    for (const auto value : target_) {
      command += " " + std::to_string(value);
    }
    if (!port_.send(command)) {
      stop(true);
      publish(std::string("ERR ") + mode_name(mode_) + " WRITE");
      return;
    }
    RCLCPP_INFO(get_logger(), "%s", command.c_str());
  }

  void update_drive()
  {
    if (!driving_) { return; }
    const auto now = Clock::now();
    if (now >= drive_expires_) {
      stop(true);
      publish(std::string("ERR ") + mode_name(mode_) + " INPUT TIMEOUT");
    } else if (waiting_for_ack_ && now >= ack_deadline_) {
      stop(true);
      publish(std::string("ERR ") + mode_name(mode_) + " ACK TIMEOUT");
    } else if (!waiting_for_ack_ && now >= next_hold_) {
      if (!port_.send("HOLD")) {
        stop(true);
        publish("ERR HOLD WRITE");
        return;
      }
      next_hold_ = now + 100ms;
    }
  }

  void publish(const std::string & text)
  {
    Message message;
    message.data = text;
    replies_->publish(message);
  }

  void poll_serial()
  {
    char buffer[4096];
    const auto count = port_.read(buffer, sizeof(buffer));
    if (count < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
      throw std::system_error(errno, std::generic_category(), "read serial port");
    }

    for (ssize_t i = 0; i < count; ++i) {
      const char byte = buffer[i];
      if (byte == '\r' || byte == '\n') {
        if (awaiting_reply_ && !discard_line_ && line_ == "PONG") {
          awaiting_reply_ = false;
          publish("PONG");
        } else if (!discard_line_ && driving_ &&
          line_ == (mode_ == DriveMode::Rpm ? "OK RPM" : "OK PWM"))
        {
          waiting_for_ack_ = false;
          publish(line_);
        } else if (!discard_line_ && line_ == "OK STOP") {
          publish("OK STOP");
        } else if (!discard_line_ && driving_ && line_.rfind("ERR ", 0) == 0) {
          stop(true);
          publish(line_);
        } else if (!discard_line_ && line_.rfind(">", 0) == 0 &&
          (line_.find("_control_rpm:") != std::string::npos ||
           line_.find("_pwm_pct:") != std::string::npos))
        {
          Message sample;
          sample.data = line_;
          telemetry_->publish(sample);
        }
        line_.clear();
        discard_line_ = false;
      } else if (line_.size() == 64) {
        discard_line_ = true;
      } else if (!discard_line_) {
        line_ += byte;
      }
    }

    update_drive();
    if (awaiting_reply_ && Clock::now() >= deadline_) {
      // USB serial occasionally drops a request. PING is safe to retry.
      if (attempts_ == 3) {
        awaiting_reply_ = false;
        publish("ERR PONG TIMEOUT");
      } else if (!port_.send("PING")) {
        awaiting_reply_ = false;
        publish("ERR SERIAL WRITE");
      } else {
        ++attempts_;
        deadline_ = Clock::now() + 750ms;
      }
    }
  }

  SerialPort port_;
  rclcpp::Publisher<Message>::SharedPtr replies_, telemetry_;
  rclcpp::Subscription<Message>::SharedPtr requests_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Subscription<Targets>::SharedPtr pwm_drive_, rpm_drive_;
  DriveMode mode_ = DriveMode::Pwm;
  std::vector<int32_t> target_;
  Clock::time_point drive_expires_{}, ack_deadline_{}, next_hold_{};
  bool autonomous_ = false;
  bool driving_ = false;
  bool waiting_for_ack_ = false;
  bool require_zero_ = false;
  std::string line_;
  Clock::time_point deadline_;
  int attempts_ = 0;
  bool awaiting_reply_ = false;
  bool discard_line_ = false;
};
}  // namespace

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  int status = 0;
  try {
    rclcpp::spin(std::make_shared<SerialBridge>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("serial_bridge"), "%s", error.what());
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
