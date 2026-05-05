#ifndef GROUND_CTRL_RC_MONITOR_H
#define GROUND_CTRL_RC_MONITOR_H

#include <cstdint>
#include <string>
#include <vector>

#include <mavros_msgs/RCIn.h>
#include <ros/ros.h>

class RcMonitor
{
public:
  RcMonitor();

  void init(ros::NodeHandle &nh, ros::NodeHandle &pnh);

  bool enabled() const { return enabled_; }
  bool received() const { return received_; }
  bool healthy(const ros::Time &now) const;
  bool emergencyStopActive(const ros::Time &now) const;
  int channelPwm(int channel) const;
  bool switchActive(int channel, int threshold, bool active_high) const;

private:
  void rcCallback(const mavros_msgs::RCInConstPtr &msg);

  ros::Subscriber rc_sub_;
  std::string topic_;
  bool enabled_;
  bool link_required_;
  int kill_channel_;
  int kill_pwm_threshold_;
  bool kill_active_high_;
  double timeout_;

  bool received_;
  ros::Time last_stamp_;
  std::vector<uint16_t> channels_;
};

#endif  // GROUND_CTRL_RC_MONITOR_H
