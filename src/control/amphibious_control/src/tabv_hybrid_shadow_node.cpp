#include <ros/ros.h>

#include <geometry_msgs/Point.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Path.h>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>
#include <tabv_plan_manage/Bspline.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

#include <algorithm>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "amphibious_control/hybrid_trajectory.h"

namespace amphibious_control {
namespace {

std::string jsonEscape(const std::string& value) {
  std::ostringstream output;
  for (const char character : value) {
    if (character == '"' || character == '\\') {
      output << '\\';
    }
    output << character;
  }
  return output.str();
}

}  // namespace

class HybridShadowNode {
 public:
  HybridShadowNode() : private_node_("~") {
    private_node_.param<std::string>("frame", frame_, "tabv_map");
    int minimum_samples = 3;
    private_node_.param("minimum_mode_samples", minimum_samples, 3);
    minimum_samples_ = static_cast<std::size_t>(std::max(minimum_samples, 0));
    private_node_.param("minimum_mode_distance", minimum_distance_, 0.2);
    private_node_.param("maximum_ground_height", maximum_ground_height_, 0.18);
    private_node_.param("minimum_air_peak", minimum_air_peak_, 0.45);
    private_node_.param("require_ground_goal", require_ground_goal_, true);

    bool hybrid_shadow = false;
    bool ground_execution = false;
    bool air_execution = false;
    if (!node_.getParam("/tabv_preview/hybrid_shadow", hybrid_shadow) || !hybrid_shadow ||
        (node_.getParam("/tabv_preview/ground_execution", ground_execution) && ground_execution) ||
        (node_.getParam("/tabv_preview/air_execution", air_execution) && air_execution)) {
      throw std::runtime_error("Shadow node requires a planning-only hybrid_shadow TABV preview");
    }

    status_publisher_ = node_.advertise<std_msgs::String>("/tabv_hybrid/shadow_status", 1, true);
    path_publisher_ = node_.advertise<nav_msgs::Path>("/tabv_hybrid/shadow_path", 1, true);
    marker_publisher_ = node_.advertise<visualization_msgs::MarkerArray>("/tabv_hybrid/shadow_markers", 1, true);
    validated_publisher_ = node_.advertise<tabv_plan_manage::Bspline>("/tabv_hybrid/validated_bspline", 1, true);
    trajectory_subscriber_ = node_.subscribe("/tabv_hybrid/bspline", 1, &HybridShadowNode::trajectory, this);
    planner_subscriber_ = node_.subscribe("/tabv_hybrid/planner_status", 1, &HybridShadowNode::plannerStatus, this);
    ready_subscriber_ = node_.subscribe("/tabv_hybrid/input_ready", 1, &HybridShadowNode::inputReady, this);
    timer_ = node_.createTimer(ros::Duration(0.25), &HybridShadowNode::tick, this);
    publishStatus("WAIT_INPUT", "Waiting for a fresh validated mixed TABV plan", nullptr);
  }

 private:
  void publishStatus(const std::string& state, const std::string& reason, const HybridPlan* plan) {
    std::ostringstream output;
    output << std::fixed << std::setprecision(3)
           << "{\"state\":\"" << jsonEscape(state) << "\",\"reason\":\"" << jsonEscape(reason)
           << "\",\"actuation_enabled\":false,\"last_traj_id\":" << last_trajectory_id_;
    if (plan != nullptr) {
      output << ",\"ground_samples\":" << plan->ground_samples << ",\"air_samples\":" << plan->air_samples
             << ",\"mode_sequence\":[";
      for (std::size_t index = 0; index < plan->runs.size(); ++index) {
        if (index != 0) output << ',';
        output << static_cast<int>(plan->runs[index].mode);
      }
      output << "],\"transitions\":[";
      for (std::size_t index = 0; index < plan->transitions.size(); ++index) {
        if (index != 0) output << ',';
        const auto& transition = plan->transitions[index];
        output << "{\"index\":" << transition.index << ",\"from_mode\":"
               << static_cast<int>(transition.from_mode) << ",\"to_mode\":"
               << static_cast<int>(transition.to_mode) << ",\"point\":["
               << transition.point[0] << ',' << transition.point[1] << ',' << transition.point[2] << "]}";
      }
      output << ']';
    }
    output << '}';
    std_msgs::String message;
    message.data = output.str();
    state_ = state;
    reason_ = reason;
    status_publisher_.publish(message);
  }

  void clear(const std::string& state, const std::string& reason) {
    if (state == state_ && reason == reason_ && !has_plan_) {
      return;
    }
    has_plan_ = false;
    last_trajectory_id_ = -1;
    nav_msgs::Path path;
    path.header.stamp = ros::Time::now();
    path.header.frame_id = frame_;
    path_publisher_.publish(path);
    visualization_msgs::Marker clear_marker;
    clear_marker.action = visualization_msgs::Marker::DELETEALL;
    visualization_msgs::MarkerArray markers;
    markers.markers.push_back(clear_marker);
    marker_publisher_.publish(markers);
    publishStatus(state, reason, nullptr);
  }

  void inputReady(const std_msgs::Bool::ConstPtr& message) {
    std::lock_guard<std::mutex> guard(mutex_);
    input_ready_ = message->data;
    if (!input_ready_) {
      clear("WAIT_INPUT", "TABV odometry or cloud input is not ready");
    }
  }

  void plannerStatus(const std_msgs::String::ConstPtr& message) {
    std::lock_guard<std::mutex> guard(mutex_);
    const std::string& state = message->data;
    if (state == "NO_PATH" || state == "WAIT_INPUT" || state == "WAIT_GROUND_SUPPORT" ||
        state == "TARGET_GROUND_UNSUPPORTED") {
      clear(state, "TABV mixed plan is not currently valid");
    }
  }

  void trajectory(const tabv_plan_manage::Bspline::ConstPtr& message) {
    std::lock_guard<std::mutex> guard(mutex_);
    if (!input_ready_) {
      clear("WAIT_INPUT", "TABV mixed trajectory arrived before fresh input readiness");
      return;
    }
    std::vector<HybridPoint> points;
    points.reserve(message->search_points.size());
    for (const auto& point : message->search_points) {
      points.push_back({point.x, point.y, point.z});
    }
    try {
      const auto plan = analyzeHybridPlan(points, message->search_modes, minimum_samples_, minimum_distance_,
                                          maximum_ground_height_, minimum_air_peak_, require_ground_goal_);
      publishPlan(*message, plan);
    } catch (const std::invalid_argument& error) {
      clear("REJECTED_PLAN", error.what());
    }
  }

  void publishPlan(const tabv_plan_manage::Bspline& message, const HybridPlan& plan) {
    std_msgs::Header header;
    header.stamp = ros::Time::now();
    header.frame_id = frame_;
    nav_msgs::Path path;
    path.header = header;
    for (const auto& point : plan.points) {
      geometry_msgs::PoseStamped pose;
      pose.header = header;
      pose.pose.position.x = point[0];
      pose.pose.position.y = point[1];
      pose.pose.position.z = point[2];
      pose.pose.orientation.w = 1.0;
      path.poses.push_back(pose);
    }

    visualization_msgs::MarkerArray markers;
    visualization_msgs::Marker clear_marker;
    clear_marker.action = visualization_msgs::Marker::DELETEALL;
    markers.markers.push_back(clear_marker);
    for (std::size_t identifier = 0; identifier < plan.runs.size(); ++identifier) {
      const auto& run = plan.runs[identifier];
      visualization_msgs::Marker marker;
      marker.header = header;
      marker.ns = "shadow_mode_runs";
      marker.id = static_cast<int>(identifier);
      marker.type = visualization_msgs::Marker::LINE_STRIP;
      marker.action = visualization_msgs::Marker::ADD;
      marker.pose.orientation.w = 1.0;
      marker.scale.x = 0.09;
      marker.color.a = 1.0;
      if (run.mode == kGround) {
        marker.color.r = 0.1;
        marker.color.g = 0.5;
        marker.color.b = 1.0;
      } else {
        marker.color.r = 1.0;
        marker.color.g = 0.45;
      }
      for (std::size_t index = run.start; index <= run.end; ++index) {
        geometry_msgs::Point point;
        point.x = plan.points[index][0];
        point.y = plan.points[index][1];
        point.z = plan.points[index][2];
        marker.points.push_back(point);
      }
      markers.markers.push_back(marker);
    }
    for (std::size_t identifier = 0; identifier < plan.transitions.size(); ++identifier) {
      const auto& transition = plan.transitions[identifier];
      visualization_msgs::Marker marker;
      marker.header = header;
      marker.ns = "shadow_transitions";
      marker.id = static_cast<int>(1000 + identifier);
      marker.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
      marker.action = visualization_msgs::Marker::ADD;
      marker.pose.position.x = transition.point[0];
      marker.pose.position.y = transition.point[1];
      marker.pose.position.z = transition.point[2] + 0.3;
      marker.pose.orientation.w = 1.0;
      marker.scale.z = 0.18;
      marker.color.r = marker.color.g = marker.color.b = marker.color.a = 1.0;
      marker.text = transition.to_mode == kAir ? "TAKEOFF" : "LAND";
      markers.markers.push_back(marker);
    }

    has_plan_ = true;
    last_plan_wall_ = ros::WallTime::now();
    last_trajectory_id_ = message.traj_id;
    path_publisher_.publish(path);
    marker_publisher_.publish(markers);
    auto validated = message;
    validated.search_modes.assign(plan.modes.begin(), plan.modes.end());
    validated_publisher_.publish(validated);
    publishStatus("SHADOW_READY", "Mixed TABV plan validated; no control commands are published", &plan);
  }

  void tick(const ros::TimerEvent&) {
    std::lock_guard<std::mutex> guard(mutex_);
    if (has_plan_ && (ros::WallTime::now() - last_plan_wall_).toSec() > 5.0) {
      clear("TRAJECTORY_STALE", "Mixed TABV plan heartbeat expired");
    }
  }

  ros::NodeHandle node_;
  ros::NodeHandle private_node_;
  ros::Publisher status_publisher_;
  ros::Publisher path_publisher_;
  ros::Publisher marker_publisher_;
  ros::Publisher validated_publisher_;
  ros::Subscriber trajectory_subscriber_;
  ros::Subscriber planner_subscriber_;
  ros::Subscriber ready_subscriber_;
  ros::Timer timer_;
  std::mutex mutex_;
  std::string frame_;
  std::string state_;
  std::string reason_;
  std::size_t minimum_samples_;
  double minimum_distance_;
  double maximum_ground_height_;
  double minimum_air_peak_;
  bool require_ground_goal_;
  bool input_ready_ = false;
  bool has_plan_ = false;
  std::int64_t last_trajectory_id_ = -1;
  ros::WallTime last_plan_wall_;
};

}  // namespace amphibious_control

int main(int argc, char** argv) {
  ros::init(argc, argv, "tabv_hybrid_shadow");
  try {
    amphibious_control::HybridShadowNode node;
    ros::spin();
  } catch (const std::exception& error) {
    ROS_FATAL("TABV hybrid shadow startup failed: %s", error.what());
    return 1;
  }
  return 0;
}
