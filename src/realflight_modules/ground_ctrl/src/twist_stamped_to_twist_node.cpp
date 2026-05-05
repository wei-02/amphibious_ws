#include <geometry_msgs/Twist.h>
#include <geometry_msgs/TwistStamped.h>
#include <ros/ros.h>

ros::Publisher twist_pub;

void twistStampedCallback(const geometry_msgs::TwistStampedConstPtr &msg)
{
  twist_pub.publish(msg->twist);
}

int main(int argc, char **argv)
{
  ros::init(argc, argv, "twist_stamped_to_twist");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  std::string input_topic;
  std::string output_topic;
  pnh.param<std::string>("input_topic", input_topic, "/cmd_vel_stamped");
  pnh.param<std::string>("output_topic", output_topic, "/vel_cmd");

  twist_pub = nh.advertise<geometry_msgs::Twist>(output_topic, 10);
  ros::Subscriber twist_stamped_sub =
      nh.subscribe(input_topic, 10, twistStampedCallback);

  ROS_INFO_STREAM("[twist_stamped_to_twist] " << input_topic << " -> " << output_topic);
  ros::spin();
  return 0;
}
