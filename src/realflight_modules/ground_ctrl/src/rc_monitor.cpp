#include "rc_monitor.h"

RcMonitor::RcMonitor()
    : enabled_(false),
      link_required_(false),
      kill_channel_(7),
      kill_pwm_threshold_(1750),
      kill_active_high_(true),
      timeout_(0.5),
      received_(false)
{
}

void RcMonitor::init(ros::NodeHandle &nh, ros::NodeHandle &pnh)
{
  pnh.param<std::string>("rc_topic", topic_, "/mavros/rc/in");
  pnh.param("rc_enabled", enabled_, false);
  pnh.param("rc_link_required", link_required_, false);
  pnh.param("rc_kill_channel", kill_channel_, 7);
  pnh.param("rc_kill_pwm_threshold", kill_pwm_threshold_, 1750);
  pnh.param("rc_kill_active_high", kill_active_high_, true);
  pnh.param("rc_timeout", timeout_, 0.5);

  if (!enabled_)
  {
    ROS_INFO("[ground_ctrl] RC monitor disabled");
    return;
  }

  rc_sub_ = nh.subscribe<mavros_msgs::RCIn>(topic_, 10, &RcMonitor::rcCallback, this);
  ROS_INFO_STREAM("[ground_ctrl] RC monitor listening on " << topic_
                  << ", kill_ch=" << kill_channel_
                  << ", threshold=" << kill_pwm_threshold_
                  << ", active_high=" << (kill_active_high_ ? "true" : "false"));
}

bool RcMonitor::healthy(const ros::Time &now) const
{
  if (!enabled_)
  {
    return true;
  }

  if (!received_)
  {
    return !link_required_;
  }

  return (now - last_stamp_).toSec() <= timeout_;
}

bool RcMonitor::emergencyStopActive(const ros::Time &now) const
{
  if (!enabled_)
  {
    return false;
  }

  if (!healthy(now))
  {
    return link_required_;
  }

  return switchActive(kill_channel_, kill_pwm_threshold_, kill_active_high_);
}

int RcMonitor::channelPwm(int channel) const
{
  if (channel <= 0)
  {
    return 0;
  }

  const size_t index = static_cast<size_t>(channel - 1);
  if (index >= channels_.size())
  {
    return 0;
  }

  return channels_[index];
}

bool RcMonitor::switchActive(int channel, int threshold, bool active_high) const
{
  const int pwm = channelPwm(channel);
  if (pwm <= 0)
  {
    return false;
  }

  return active_high ? (pwm >= threshold) : (pwm <= threshold);
}

void RcMonitor::rcCallback(const mavros_msgs::RCInConstPtr &msg)
{
  received_ = true;
  last_stamp_ = ros::Time::now();
  channels_ = msg->channels;

  if (kill_channel_ > 0 && static_cast<size_t>(kill_channel_) > channels_.size())
  {
    ROS_WARN_THROTTLE(1.0, "[ground_ctrl] RC kill channel %d unavailable, received %zu channels",
                      kill_channel_, channels_.size());
  }
}
