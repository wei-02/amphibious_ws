#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include <boost/asio.hpp>
#include <geometry_msgs/Twist.h>
#include <ros/ros.h>
#include <std_msgs/String.h>
#include <std_msgs/UInt8.h>

#include "rc_monitor.h"

namespace
{
double clamp(double value, double min_value, double max_value)
{
  return std::max(min_value, std::min(max_value, value));
}

int16_t clampToInt16(double value)
{
  return static_cast<int16_t>(clamp(std::round(value), -32768.0, 32767.0));
}
}  // namespace

class GroundCtrl
{
public:
  GroundCtrl()
      : nh_(),
        pnh_("~"),
        io_(),
        serial_(io_),
        have_cmd_(false),
        emergency_stop_(false),
        serial_ready_(false)
  {
    pnh_.param<std::string>("input_topic", input_topic_, "/vel_cmd");
    pnh_.param<std::string>("emergency_stop_topic", emergency_stop_topic_, "/emergency_stop");
    pnh_.param<std::string>("port", port_, "/dev/dji_a_board");
    pnh_.param("baud_rate", baud_rate_, 115200);
    pnh_.param("serial_enabled", serial_enabled_, true);
    pnh_.param("require_serial", require_serial_, true);
    pnh_.param<std::string>("protocol", protocol_, "dji_a_board");
    pnh_.param<std::string>("parity", parity_, "none");

    pnh_.param("control_rate", control_rate_, 50.0);
    pnh_.param("cmd_timeout", cmd_timeout_, 0.3);
    pnh_.param("max_linear_x", max_linear_x_, 0.5);
    pnh_.param("max_angular_z", max_angular_z_, 1.0);
    pnh_.param("min_linear_x", min_linear_x_, 0.0);
    pnh_.param("min_angular_z", min_angular_z_, 0.0);
    pnh_.param("linear_scale", linear_scale_, 1.0);
    pnh_.param("angular_scale", angular_scale_, 1.0);
    pnh_.param("invert_linear", invert_linear_, false);
    pnh_.param("invert_angular", invert_angular_, false);
    pnh_.param("linear_deadband", linear_deadband_, 0.0);
    pnh_.param("angular_deadband", angular_deadband_, 0.0);

    limited_pub_ = nh_.advertise<geometry_msgs::Twist>("ground_ctrl/limited_cmd", 10);
    serial_text_pub_ = nh_.advertise<std_msgs::String>("ground_ctrl/serial_text", 10);
    cmd_sub_ = nh_.subscribe(input_topic_, 10, &GroundCtrl::cmdCallback, this);
    emergency_stop_sub_ =
        nh_.subscribe(emergency_stop_topic_, 10, &GroundCtrl::emergencyStopCallback, this);
    rc_monitor_.init(nh_, pnh_);

    openSerial();

    const double rate = std::max(1.0, control_rate_);
    timer_ = nh_.createTimer(ros::Duration(1.0 / rate), &GroundCtrl::timerCallback, this);

    ROS_INFO_STREAM("[ground_ctrl] listening on " << input_topic_
                    << ", protocol=" << protocol_
                    << ", serial=" << (serial_enabled_ ? port_ : "disabled"));
  }

  ~GroundCtrl()
  {
    geometry_msgs::Twist stop_cmd;
    for (int i = 0; i < 3; ++i)
    {
      sendCommand(stop_cmd);
      ros::Duration(0.02).sleep();
    }

    if (serial_.is_open())
    {
      boost::system::error_code ec;
      serial_.close(ec);
    }
  }

private:
  void openSerial()
  {
    if (!serial_enabled_)
    {
      return;
    }

    boost::system::error_code ec;
    serial_.open(port_, ec);
    if (ec)
    {
      ROS_ERROR_STREAM("[ground_ctrl] failed to open " << port_ << ": " << ec.message());
      if (require_serial_)
      {
        ros::shutdown();
      }
      return;
    }

    serial_.set_option(boost::asio::serial_port_base::baud_rate(baud_rate_));
    serial_.set_option(boost::asio::serial_port_base::character_size(8));
    serial_.set_option(boost::asio::serial_port_base::parity(toParity(parity_)));
    serial_.set_option(boost::asio::serial_port_base::stop_bits(
        boost::asio::serial_port_base::stop_bits::one));
    serial_.set_option(boost::asio::serial_port_base::flow_control(
        boost::asio::serial_port_base::flow_control::none));

    serial_ready_ = true;
    ROS_INFO_STREAM("[ground_ctrl] opened " << port_ << " at " << baud_rate_ << " baud");
  }

  boost::asio::serial_port_base::parity toParity(const std::string &parity) const
  {
    if (parity == "even")
    {
      return boost::asio::serial_port_base::parity(
          boost::asio::serial_port_base::parity::even);
    }
    if (parity == "odd")
    {
      return boost::asio::serial_port_base::parity(
          boost::asio::serial_port_base::parity::odd);
    }
    return boost::asio::serial_port_base::parity(
        boost::asio::serial_port_base::parity::none);
  }

  void cmdCallback(const geometry_msgs::TwistConstPtr &msg)
  {
    latest_cmd_ = *msg;
    latest_stamp_ = ros::Time::now();
    have_cmd_ = true;
  }

  void emergencyStopCallback(const std_msgs::UInt8ConstPtr &msg)
  {
    emergency_stop_ = (msg->data != 0);
  }

  void timerCallback(const ros::TimerEvent &)
  {
    geometry_msgs::Twist cmd;
    if (!emergencyStopActive() &&
        have_cmd_ &&
        (ros::Time::now() - latest_stamp_).toSec() <= cmd_timeout_)
    {
      cmd = latest_cmd_;
    }

    cmd = limitCommand(cmd);
    limited_pub_.publish(cmd);
    sendCommand(cmd);
  }

  bool emergencyStopActive() const
  {
    return emergency_stop_ || rc_monitor_.emergencyStopActive(ros::Time::now());
  }

  geometry_msgs::Twist limitCommand(const geometry_msgs::Twist &input) const
  {
    geometry_msgs::Twist output;
    double linear = input.linear.x;
    double angular = input.angular.z;

    if (!std::isfinite(linear) || !std::isfinite(angular))
    {
      return output;
    }

    linear *= linear_scale_ * (invert_linear_ ? -1.0 : 1.0);
    angular *= angular_scale_ * (invert_angular_ ? -1.0 : 1.0);

    if (std::fabs(linear) < linear_deadband_)
    {
      linear = 0.0;
    }
    if (std::fabs(angular) < angular_deadband_)
    {
      angular = 0.0;
    }

    if (std::fabs(linear) > 0.0 && std::fabs(linear) < min_linear_x_)
    {
      linear = std::copysign(min_linear_x_, linear);
    }
    if (std::fabs(angular) > 0.0 && std::fabs(angular) < min_angular_z_)
    {
      angular = std::copysign(min_angular_z_, angular);
    }

    output.linear.x = clamp(linear, -max_linear_x_, max_linear_x_);
    output.angular.z = clamp(angular, -max_angular_z_, max_angular_z_);
    return output;
  }

  void sendCommand(const geometry_msgs::Twist &cmd)
  {
    if (protocol_ == "ascii")
    {
      const std::string frame = makeAsciiFrame(cmd);
      publishTextFrame(frame);
      writeBytes(reinterpret_cast<const uint8_t *>(frame.data()), frame.size());
      return;
    }

    if (protocol_ == "binary_int16")
    {
      const std::vector<uint8_t> frame = makeBinaryFrame(cmd);
      writeBytes(frame.data(), frame.size());
      return;
    }

    if (protocol_ == "dji_a_board" || protocol_ == "binary_float")
    {
      const std::vector<uint8_t> frame = makeDjiABoardFrame(cmd);
      writeBytes(frame.data(), frame.size());
      return;
    }

    ROS_WARN_THROTTLE(2.0, "[ground_ctrl] unknown protocol '%s', use ascii, binary_int16, or dji_a_board",
                      protocol_.c_str());
  }

  std::string makeAsciiFrame(const geometry_msgs::Twist &cmd) const
  {
    char buffer[64];
    const int len = std::snprintf(buffer, sizeof(buffer), "%.3f %.3f\n",
                                  cmd.linear.x, cmd.angular.z);
    if (len <= 0)
    {
      return std::string();
    }
    return std::string(buffer, static_cast<size_t>(std::min(len, static_cast<int>(sizeof(buffer) - 1))));
  }

  std::vector<uint8_t> makeBinaryFrame(const geometry_msgs::Twist &cmd) const
  {
    const int16_t linear_mm_s = clampToInt16(cmd.linear.x * 1000.0);
    const int16_t angular_mrad_s = clampToInt16(cmd.angular.z * 1000.0);

    std::vector<uint8_t> frame;
    frame.reserve(8);
    frame.push_back(0xAA);
    frame.push_back(0x55);
    frame.push_back(static_cast<uint8_t>(linear_mm_s & 0xFF));
    frame.push_back(static_cast<uint8_t>((linear_mm_s >> 8) & 0xFF));
    frame.push_back(static_cast<uint8_t>(angular_mrad_s & 0xFF));
    frame.push_back(static_cast<uint8_t>((angular_mrad_s >> 8) & 0xFF));

    uint8_t checksum = 0;
    for (const uint8_t byte : frame)
    {
      checksum = static_cast<uint8_t>(checksum + byte);
    }
    frame.push_back(checksum);
    return frame;
  }

  std::vector<uint8_t> makeDjiABoardFrame(const geometry_msgs::Twist &cmd) const
  {
    std::vector<uint8_t> frame;
    frame.reserve(10);
    frame.push_back(0x5A);
    appendFloat32LE(static_cast<float>(cmd.linear.x), frame);
    appendFloat32LE(static_cast<float>(cmd.angular.z), frame);

    uint8_t checksum = 0;
    for (const uint8_t byte : frame)
    {
      checksum = static_cast<uint8_t>(checksum + byte);
    }
    frame.push_back(checksum);
    return frame;
  }

  void appendFloat32LE(float value, std::vector<uint8_t> &frame) const
  {
    uint32_t raw = 0;
    std::memcpy(&raw, &value, sizeof(float));
    frame.push_back(static_cast<uint8_t>(raw & 0xFF));
    frame.push_back(static_cast<uint8_t>((raw >> 8) & 0xFF));
    frame.push_back(static_cast<uint8_t>((raw >> 16) & 0xFF));
    frame.push_back(static_cast<uint8_t>((raw >> 24) & 0xFF));
  }

  void publishTextFrame(const std::string &frame)
  {
    std_msgs::String msg;
    msg.data = frame;
    serial_text_pub_.publish(msg);
  }

  void writeBytes(const uint8_t *data, size_t size)
  {
    if (!serial_enabled_ || !serial_ready_ || size == 0)
    {
      return;
    }

    boost::system::error_code ec;
    boost::asio::write(serial_, boost::asio::buffer(data, size), ec);
    if (ec)
    {
      ROS_WARN_THROTTLE(1.0, "[ground_ctrl] serial write failed: %s", ec.message().c_str());
      serial_ready_ = false;
    }
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  ros::Subscriber cmd_sub_;
  ros::Subscriber emergency_stop_sub_;
  ros::Publisher limited_pub_;
  ros::Publisher serial_text_pub_;
  ros::Timer timer_;

  RcMonitor rc_monitor_;

  boost::asio::io_service io_;
  boost::asio::serial_port serial_;

  std::string input_topic_;
  std::string emergency_stop_topic_;
  std::string port_;
  std::string protocol_;
  std::string parity_;
  int baud_rate_;
  bool serial_enabled_;
  bool require_serial_;
  double control_rate_;
  double cmd_timeout_;
  double max_linear_x_;
  double max_angular_z_;
  double min_linear_x_;
  double min_angular_z_;
  double linear_scale_;
  double angular_scale_;
  bool invert_linear_;
  bool invert_angular_;
  double linear_deadband_;
  double angular_deadband_;

  geometry_msgs::Twist latest_cmd_;
  ros::Time latest_stamp_;
  bool have_cmd_;
  bool emergency_stop_;
  bool serial_ready_;
};

int main(int argc, char **argv)
{
  ros::init(argc, argv, "ground_ctrl");
  GroundCtrl ground_ctrl;
  ros::spin();
  return 0;
}
