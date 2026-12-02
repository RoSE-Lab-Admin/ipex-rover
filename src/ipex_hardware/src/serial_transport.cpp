#include "ipex_hardware/serial_transport.hpp"

#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

namespace ipex_hardware
{

SerialTransport::SerialTransport(
  const rclcpp::Node::SharedPtr & node,
  const std::string & device,
  int baud_rate)
: node_(node),
  device_(device),
  baud_rate_(baud_rate)
{
  rx_buffer_.reserve(256);

  back_left_voltage_pub_ =
    node_->create_publisher<std_msgs::msg::Float32>("/rover/back_left/voltage", 10);
  back_right_voltage_pub_ =
    node_->create_publisher<std_msgs::msg::Float32>("/rover/back_right/voltage", 10);
  front_right_voltage_pub_ =
    node_->create_publisher<std_msgs::msg::Float32>("/rover/front_right/voltage", 10);
  front_left_voltage_pub_ =
    node_->create_publisher<std_msgs::msg::Float32>("/rover/front_left/voltage", 10);

  back_left_current_pub_ =
    node_->create_publisher<std_msgs::msg::Float32>("/rover/back_left/current", 10);
  back_right_current_pub_ =
    node_->create_publisher<std_msgs::msg::Float32>("/rover/back_right/current", 10);
  front_right_current_pub_ =
    node_->create_publisher<std_msgs::msg::Float32>("/rover/front_right/current", 10);
  front_left_current_pub_ =
    node_->create_publisher<std_msgs::msg::Float32>("/rover/front_left/current", 10);

  // Arm power sensors: /rover/<arm>/<part>/{current,voltage}
  const char * arm_prefixes[4] = {
    "/rover/rear_arm/drum",
    "/rover/rear_arm/shoulder",
    "/rover/front_arm/drum",
    "/rover/front_arm/shoulder",
  };
  for (size_t i = 0; i < 4; ++i) {
    arm_current_pubs_[i] = node_->create_publisher<std_msgs::msg::Float32>(
      std::string(arm_prefixes[i]) + "/current", 10);
    arm_voltage_pubs_[i] = node_->create_publisher<std_msgs::msg::Float32>(
      std::string(arm_prefixes[i]) + "/voltage", 10);
  }

  const char * wheel_names[4] = {"back_left", "back_right", "front_right", "front_left"};
  for (size_t i = 0; i < 4; ++i) {
    roboclaw_current_pubs_[i] = node_->create_publisher<std_msgs::msg::Float32>(
      std::string("/rover/") + wheel_names[i] + "/roboclaw_current", 10);
    wheel_speed_pubs_[i] = node_->create_publisher<std_msgs::msg::Float32>(
      std::string("/rover/") + wheel_names[i] + "/speed", 10);
  }

  battery_voltage_pub_ = node_->create_publisher<std_msgs::msg::Float32>(
    "/rover/battery/voltage", 10);

  const char * strain_arms[2] = {"front_arm", "rear_arm"};
  for (size_t i = 0; i < 2; ++i) {
    strain_pin_v_pubs_[i] = node_->create_publisher<std_msgs::msg::Float32>(
      std::string("/rover/") + strain_arms[i] + "/strain/pin_voltage", 10);
    strain_pin_sd_pubs_[i] = node_->create_publisher<std_msgs::msg::Float32>(
      std::string("/rover/") + strain_arms[i] + "/strain/pin_voltage_sd", 10);
  }

  reply_pub_ = node_->create_publisher<std_msgs::msg::String>("/ipex/drivetrain/reply", 10);

  open_port();
}


SerialTransport::~SerialTransport()
{
  if (fd_ >= 0)
  {
    const char stop_command[] = "DRIVE 0.000 0.000\n";
    ::write(fd_, stop_command, sizeof(stop_command) - 1);
  }

  close_port();
}


bool SerialTransport::open_port()
{
  fd_ = ::open(
    device_.c_str(),
    O_RDWR | O_NOCTTY | O_NONBLOCK);

  if (fd_ < 0)
  {
    std::fprintf(
      stderr,
      "Failed to open serial device %s: %s\n",
      device_.c_str(),
      std::strerror(errno));

    return false;
  }

  termios tty{};

  if (tcgetattr(fd_, &tty) != 0)
  {
    std::fprintf(
      stderr,
      "Failed to read serial settings for %s: %s\n",
      device_.c_str(),
      std::strerror(errno));

    close_port();
    return false;
  }

  speed_t speed;

  switch (baud_rate_)
  {
    case 115200:
      speed = B115200;
      break;

    default:
      std::fprintf(
        stderr,
        "Unsupported serial baud rate: %d\n",
        baud_rate_);

      close_port();
      return false;
  }

  cfsetispeed(&tty, speed);
  cfsetospeed(&tty, speed);

  tty.c_cflag |= CLOCAL | CREAD;
  tty.c_cflag &= ~CSIZE;
  tty.c_cflag |= CS8;

  tty.c_cflag &= ~PARENB;
  tty.c_cflag &= ~CSTOPB;
  tty.c_cflag &= ~CRTSCTS;

  tty.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);

  tty.c_iflag &=
    ~(IXON | IXOFF | IXANY | ICRNL | INLCR);

  tty.c_oflag &= ~OPOST;

  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;

  if (tcsetattr(fd_, TCSANOW, &tty) != 0)
  {
    std::fprintf(
      stderr,
      "Failed to configure serial device %s: %s\n",
      device_.c_str(),
      std::strerror(errno));

    close_port();
    return false;
  }

  tcflush(fd_, TCIOFLUSH);
  return true;
}


void SerialTransport::close_port()
{
  if (fd_ >= 0)
  {
    ::close(fd_);
    fd_ = -1;
  }
}


void SerialTransport::publish_voltages(
  float back_left,
  float back_right,
  float front_right,
  float front_left)
{
  std_msgs::msg::Float32 msg;

  msg.data = back_left;
  back_left_voltage_pub_->publish(msg);

  msg.data = back_right;
  back_right_voltage_pub_->publish(msg);

  msg.data = front_right;
  front_right_voltage_pub_->publish(msg);

  msg.data = front_left;
  front_left_voltage_pub_->publish(msg);
}

void SerialTransport::publish_currents(
  float back_left,
  float back_right,
  float front_right,
  float front_left)
{
  std_msgs::msg::Float32 msg;

  msg.data = back_left;
  back_left_current_pub_->publish(msg);

  msg.data = back_right;
  back_right_current_pub_->publish(msg);

  msg.data = front_right;
  front_right_current_pub_->publish(msg);

  msg.data = front_left;
  front_left_current_pub_->publish(msg);
}


void SerialTransport::publish_arm_values(
  const std::array<rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr, 4> & pubs,
  const float values[4])
{
  std_msgs::msg::Float32 msg;
  for (size_t i = 0; i < 4; ++i) {
    msg.data = values[i];
    pubs[i]->publish(msg);
  }
}


void SerialTransport::handle_line(const std::string & line)
{
  // Calibration replies (CAL_CURRENT / CAL_ARM_CURRENT / CAL_SHOW, and the
  // "# CAL ..." zeros printed at Teensy boot): pass through for `roxey cal`.
  if (line.rfind("CAL_", 0) == 0 || line.rfind("# CAL", 0) == 0) {
    std_msgs::msg::String msg;
    msg.data = line;
    reply_pub_->publish(msg);
    return;
  }

  // Arm power sensors: rear drum, rear shoulder, front drum, front shoulder.
  {
    float arm[4] = {0.0f, 0.0f, 0.0f, 0.0f};

    if (std::sscanf(
        line.c_str(), "ARM_CURR %f %f %f %f",
        &arm[0], &arm[1], &arm[2], &arm[3]) == 4)
    {
      publish_arm_values(arm_current_pubs_, arm);
      return;
    }

    if (std::sscanf(
        line.c_str(), "ARM_VOLT %f %f %f %f",
        &arm[0], &arm[1], &arm[2], &arm[3]) == 4)
    {
      publish_arm_values(arm_voltage_pubs_, arm);

      // Battery voltage = mean of the arm supply channels (same parallel-pack
      // bus, measured before the drivers).
      std_msgs::msg::Float32 msg;
      msg.data = (arm[0] + arm[1] + arm[2] + arm[3]) / 4.0f;
      battery_voltage_pub_->publish(msg);
      return;
    }

    // RoboClaw-measured motor currents: back left, back right, front right,
    // front left ("nan" if a RoboClaw did not answer).
    if (std::sscanf(
        line.c_str(), "RC_CURR %f %f %f %f",
        &arm[0], &arm[1], &arm[2], &arm[3]) == 4)
    {
      publish_arm_values(roboclaw_current_pubs_, arm);
      return;
    }

    // Measured wheel speed (rad/s) and position (rad) from the RoboClaw
    // encoders: back left, back right, front right, front left.
    if (std::sscanf(
        line.c_str(), "SPEED %f %f %f %f",
        &arm[0], &arm[1], &arm[2], &arm[3]) == 4)
    {
      for (size_t i = 0; i < 4; ++i) {
        wheel_feedback_.speed_rad_s[i] = arm[i];
      }
      wheel_feedback_.speed_stamp = std::chrono::steady_clock::now();
      wheel_feedback_.has_speed = true;
      publish_arm_values(wheel_speed_pubs_, arm);
      return;
    }

    if (std::sscanf(
        line.c_str(), "ENC %f %f %f %f",
        &arm[0], &arm[1], &arm[2], &arm[3]) == 4)
    {
      for (size_t i = 0; i < 4; ++i) {
        wheel_feedback_.position_rad[i] = arm[i];
      }
      wheel_feedback_.position_stamp = std::chrono::steady_clock::now();
      wheel_feedback_.has_position = true;
      return;
    }
  }

  // Arm strain gauges (pin volts): front mean, rear mean, front sd, rear sd.
  // A "nan" frame (no samples) is dropped.
  {
    float strain[4] = {0.0f, 0.0f, 0.0f, 0.0f};

    if (std::sscanf(
        line.c_str(), "STRAIN %f %f %f %f",
        &strain[0], &strain[1], &strain[2], &strain[3]) == 4)
    {
      std_msgs::msg::Float32 msg;
      for (size_t i = 0; i < 2; ++i) {
        if (std::isfinite(strain[i]) && std::isfinite(strain[i + 2])) {
          msg.data = strain[i];
          strain_pin_v_pubs_[i]->publish(msg);
          msg.data = strain[i + 2];
          strain_pin_sd_pubs_[i]->publish(msg);
        }
      }
      return;
    }
  }

  float back_left = 0.0f;
  float back_right = 0.0f;
  float front_right = 0.0f;
  float front_left = 0.0f;

  if (std::sscanf(
      line.c_str(),
      "VOLT %f %f %f %f",
      &back_left,
      &back_right,
      &front_right,
      &front_left) == 4)
  {
    publish_voltages(
      back_left,
      back_right,
      front_right,
      front_left);
   return;
  }

  if (std::sscanf(
      line.c_str(),
      "CURR %f %f %f %f",
      &back_left,
      &back_right,
      &front_right,
      &front_left) == 4)
  {
    publish_currents(
      back_left,
      back_right,
      front_right,
      front_left);
    return;
  }

}


void SerialTransport::read_available()
{
  if (fd_ < 0)
  {
    return;
  }

  char buffer[256];

  while (true)
  {
    const ssize_t bytes_read = ::read(fd_, buffer, sizeof(buffer));

    if (bytes_read > 0)
    {
      for (ssize_t i = 0; i < bytes_read; ++i)
      {
        const char c = buffer[i];

        if (c == '\r')
        {
          continue;
        }

        if (c == '\n')
        {
          if (!rx_buffer_.empty())
          {
            handle_line(rx_buffer_);
            rx_buffer_.clear();
          }
          continue;
        }

        if (rx_buffer_.size() < 255)
        {
          rx_buffer_.push_back(c);
        }
        else
        {
          // Discard an oversized/malformed telemetry line.
          rx_buffer_.clear();
        }
      }

      continue;
    }

    if (bytes_read == 0)
    {
      break;
    }

    if (errno == EAGAIN || errno == EWOULDBLOCK)
    {
      break;
    }

    std::fprintf(
      stderr,
      "Failed to read serial device %s: %s\n",
      device_.c_str(),
      std::strerror(errno));
    break;
  }
}


bool SerialTransport::write(
  double left_wheel_rad_s,
  double right_wheel_rad_s)
{
  if (fd_ < 0)
  {
    return false;
  }

  // Drain telemetry every ros2_control cycle so the Teensy's TX buffer does
  // not fill, and republish any complete VOLT lines into ROS.
  read_available();

  char buffer[128];

  const int length = std::snprintf(
    buffer,
    sizeof(buffer),
    "DRIVE %.4f %.4f\n",
    left_wheel_rad_s,
    right_wheel_rad_s);

  if (length <= 0)
  {
    return false;
  }

  const ssize_t bytes_written =
    ::write(fd_, buffer, static_cast<size_t>(length));

  read_available();

  return bytes_written == length;
}


bool SerialTransport::stop()
{
  if (fd_ < 0)
  {
    return false;
  }

  const char stop_command[] = "STOP\n";
  const ssize_t bytes_written =
    ::write(fd_, stop_command, sizeof(stop_command) - 1);

  read_available();

  return bytes_written == static_cast<ssize_t>(sizeof(stop_command) - 1);
}


bool SerialTransport::send_raw(const std::string & command)
{
  if (fd_ < 0)
  {
    return false;
  }

  const std::string line = command + "\n";
  const ssize_t bytes_written = ::write(fd_, line.data(), line.size());

  read_available();

  return bytes_written == static_cast<ssize_t>(line.size());
}

}  // namespace ipex_hardware
