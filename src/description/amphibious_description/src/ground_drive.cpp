#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <set>
#include <vector>
#include <gazebo/physics/SurfaceParams.hh>
#include <gazebo/physics/ContactManager.hh>
#include <gazebo/physics/Contact.hh>

#include <gazebo/common/Plugin.hh>
#include <gazebo/common/Events.hh>
#include <gazebo/physics/physics.hh>
#include <amphibious_description/parking_policy.h>
#include <mavros_msgs/State.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <ros/callback_queue.h>
#include <ros/ros.h>
#include <ros/spinner.h>
#include <std_msgs/Bool.h>

namespace gazebo {
class AmphibiousGroundDrive : public ModelPlugin {
 public:
  ~AmphibiousGroundDrive() override {
    update_.reset();
    SetTurningFriction(false);
    if (spinner_) spinner_->stop();
    for (auto &joint : wheels_) {
      if (joint) joint->SetParam("fmax", 0, 0.0);
    }
  }

  void Load(physics::ModelPtr model, sdf::ElementPtr settings) override {
    if (!ros::isInitialized()) {
      gzerr << "Amphibious ground drive requires gazebo_ros\n";
      return;
    }
    model_ = model;
    base_ = model_->GetLink("base_link");
    if (!base_) throw std::runtime_error("Ground drive base_link missing");
    const std::array<std::string, 4> keys = {
        "frontLeftJoint", "backLeftJoint", "frontRightJoint", "backRightJoint"};
    for (std::size_t index = 0; index < keys.size(); ++index) {
      wheels_[index] = model_->GetJoint(settings->Get<std::string>(keys[index]));
      if (!wheels_[index]) throw std::runtime_error("Ground wheel joint missing: " + keys[index]);
    }
    turn_friction_ = settings->HasElement("turnLateralFriction") ? settings->Get<double>("turnLateralFriction") : 0.8;
    if (!std::isfinite(turn_friction_) || turn_friction_ < 0.02 || turn_friction_ > 2.0)
      throw std::runtime_error("Invalid turn lateral friction");
    for (const auto &joint : wheels_) {
      for (const auto &collision : joint->GetChild()->GetCollisions()) {
        auto friction = collision->GetSurface()->FrictionPyramid();
        if (!friction) throw std::runtime_error("Wheel requires friction pyramid support");
        wheel_surfaces_.push_back({friction, friction->MuPrimary(), friction->MuSecondary(), friction->direction1});
      }
    }
    contacts_ = model_->GetWorld()->Physics()->GetContactManager();
    contacts_->SetNeverDropContacts(true);
    brake_torque_ = settings->HasElement("landingBrakeTorque") ? settings->Get<double>("landingBrakeTorque") : 0.1;
    if (!std::isfinite(brake_torque_) || brake_torque_ <= 0) throw std::runtime_error("Invalid landing brake torque");
    parking_enabled_ = settings->HasElement("parkingWhenDisabled") && settings->Get<bool>("parkingWhenDisabled");
    parking_torque_ = settings->HasElement("parkingBrakeTorque") ? settings->Get<double>("parkingBrakeTorque") : 0.1;
    if (!std::isfinite(parking_torque_) || parking_torque_ <= 0) throw std::runtime_error("Invalid parking brake torque");
    radius_ = settings->Get<double>("wheelRadius");
    separation_ = settings->Get<double>("wheelSeparation");
    torque_ = settings->Get<double>("wheelTorque");
    timeout_ = settings->Get<double>("commandTimeout");
    max_linear_ = settings->Get<double>("maxLinear");
    max_angular_ = settings->Get<double>("maxAngular");
    for (double value : {radius_, separation_, torque_, timeout_, max_linear_, max_angular_}) {
      if (!std::isfinite(value) || value <= 0) throw std::runtime_error("Invalid ground drive parameter");
    }
    node_.reset(new ros::NodeHandle());
    node_->setCallbackQueue(&queue_);
    command_sub_ = node_->subscribe("/ground/cmd_vel", 1, &AmphibiousGroundDrive::Command, this);
    enable_sub_ = node_->subscribe("/ground/drive_enabled", 1, &AmphibiousGroundDrive::Enable, this);
    landing_brake_sub_ = node_->subscribe("/ground/landing_brake", 1, &AmphibiousGroundDrive::LandingBrake, this);
    state_sub_ = node_->subscribe("/iris_0/mavros/state", 1, &AmphibiousGroundDrive::FlightState, this);
    parking_active_ = node_->advertise<std_msgs::Bool>("/ground/parking_brake_active", 1);
    brake_active_ = node_->advertise<std_msgs::Bool>("/ground/landing_brake_active", 1);
    turn_active_ = node_->advertise<std_msgs::Bool>("/ground/turn_assist_active", 1);
    wheel_contact_ = node_->advertise<std_msgs::Bool>("/ground/wheel_contact", 1);
    odometry_ = node_->advertise<nav_msgs::Odometry>("/ground/odom", 1);
    spinner_.reset(new ros::AsyncSpinner(1, &queue_));
    spinner_->start();
    update_ = event::Events::ConnectWorldUpdateBegin(
        std::bind(&AmphibiousGroundDrive::Update, this, std::placeholders::_1));
  }

 private:
  void FlightState(const mavros_msgs::State::ConstPtr &message) {
    std::lock_guard<std::mutex> guard(mutex_);
    flight_armed_ = message->armed;
    state_time_ = message->connected ? ros::WallTime::now().toSec() : -1.0;
  }

  void Command(const geometry_msgs::Twist::ConstPtr &message) {
    std::lock_guard<std::mutex> guard(mutex_);
    if (!std::isfinite(message->linear.x) || !std::isfinite(message->angular.z)) {
      linear_ = angular_ = 0.0;
      command_time_ = 0.0;
      return;
    }
    linear_ = std::max(-max_linear_, std::min(max_linear_, message->linear.x));
    angular_ = std::max(-max_angular_, std::min(max_angular_, message->angular.z));
    command_time_ = ros::WallTime::now().toSec();
  }

  void Enable(const std_msgs::Bool::ConstPtr &message) {
    std::lock_guard<std::mutex> guard(mutex_);
    if (!message->data || !enabled_) {
      linear_ = angular_ = 0.0;
      command_time_ = 0.0;
    }
    enabled_ = message->data;
    enable_time_ = ros::WallTime::now().toSec();
  }

  void LandingBrake(const std_msgs::Bool::ConstPtr &message) {
    std::lock_guard<std::mutex> guard(mutex_);
    landing_brake_ = message->data;
    landing_brake_time_ = ros::WallTime::now().toSec();
  }

  void SetTurningFriction(bool turning) {
    if (turning == turning_) return;
    for (auto &surface : wheel_surfaces_) {
      surface.friction->direction1 = turning ? ignition::math::Vector3d(0, 0, 1) : surface.direction;
      surface.friction->SetMuPrimary(turning ? std::min(turn_friction_, surface.primary) : surface.primary);
      surface.friction->SetMuSecondary(surface.secondary);
    }
    turning_ = turning;
  }

  bool Supported(const common::Time &now) {
    std::set<std::size_t> supported;
    for (unsigned int index = 0; index < contacts_->GetContactCount(); ++index) {
      const auto contact = contacts_->GetContact(index);
      if (!contact || !contact->collision1 || !contact->collision2) continue;
      for (std::size_t wheel = 0; wheel < wheels_.size(); ++wheel) {
        const auto child = wheels_[wheel]->GetChild();
        const auto first = contact->collision1->GetLink();
        const auto second = contact->collision2->GetLink();
        const bool external = (first == child && second->GetModel() != model_) ||
                              (second == child && first->GetModel() != model_);
        if (!external) continue;
        for (int point = 0; point < contact->count; ++point) {
          if (std::abs(contact->normals[point].Z()) > 0.7) supported.insert(wheel);
        }
      }
    }
    if (supported.size() >= 2) last_contact_ = now;
    return last_contact_.Double() > 0 && now >= last_contact_ && (now - last_contact_).Double() < 0.04;
  }

  void Update(const common::UpdateInfo &info) {
    double linear = 0.0;
    double angular = 0.0;
    bool enabled = false;
    bool landing = false;
    bool parked = false;
    const bool contact = Supported(info.simTime);
    {
      std::lock_guard<std::mutex> guard(mutex_);
      const double now = ros::WallTime::now().toSec();
      enabled = enabled_ && now - enable_time_ < timeout_;
      landing = landing_brake_ && now - landing_brake_time_ < timeout_ && contact;
      parked = amphibious::parkingAllowed(parking_enabled_, contact, enabled,
                                            flight_armed_, state_time_ < 0 ? -1.0 : now - state_time_);
      if (enabled && now - command_time_ < timeout_) {
        linear = linear_;
        angular = angular_;
      }
      if (info.simTime < previous_) {
        enabled = false;
        landing = false;
        parked = false;
        state_time_ = -1.0;
        last_contact_ = common::Time();
        landing_brake_ = false;
        enabled_ = false;
        command_time_ = 0.0;
      }
    }
    SetTurningFriction(enabled && !landing && contact && std::abs(angular) > 0.03);
    for (std::size_t index = 0; index < wheels_.size(); ++index) {
      const double side = index < 2 ? -1.0 : 1.0;
      const double target = (linear + side * angular * separation_ / 2.0) / radius_;
      wheels_[index]->SetParam("fmax", 0, landing ? brake_torque_ : (enabled ? torque_ : (parked ? parking_torque_ : 0.0)));
      wheels_[index]->SetParam("vel", 0, enabled && !landing ? target : 0.0);
    }
    if (info.simTime < previous_ || (info.simTime - previous_).Double() >= 0.05) {
      previous_ = info.simTime;
      const auto pose = base_->WorldPose();
      const auto velocity = pose.Rot().RotateVectorReverse(base_->WorldLinearVel());
      const auto angular_velocity = pose.Rot().RotateVectorReverse(base_->WorldAngularVel());
      nav_msgs::Odometry message;
      message.header.stamp = ros::Time(info.simTime.sec, info.simTime.nsec);
      message.header.frame_id = "gazebo_world";
      message.child_frame_id = "base_link";
      message.pose.pose.position.x = pose.Pos().X();
      message.pose.pose.position.y = pose.Pos().Y();
      message.pose.pose.position.z = pose.Pos().Z();
      message.pose.pose.orientation.x = pose.Rot().X();
      message.pose.pose.orientation.y = pose.Rot().Y();
      message.pose.pose.orientation.z = pose.Rot().Z();
      message.pose.pose.orientation.w = pose.Rot().W();
      message.twist.twist.linear.x = velocity.X();
      message.twist.twist.linear.y = velocity.Y();
      message.twist.twist.linear.z = velocity.Z();
      message.twist.twist.angular.x = angular_velocity.X();
      message.twist.twist.angular.y = angular_velocity.Y();
      message.twist.twist.angular.z = angular_velocity.Z();
      odometry_.publish(message);
      std_msgs::Bool feedback;
      feedback.data = landing;
      brake_active_.publish(feedback);
      feedback.data = parked;
      parking_active_.publish(feedback);
      feedback.data = contact;
      wheel_contact_.publish(feedback);
      feedback.data = turning_;
      turn_active_.publish(feedback);
    }
  }

  struct WheelSurface {
    physics::FrictionPyramidPtr friction;
    double primary;
    double secondary;
    ignition::math::Vector3d direction;
  };
  std::vector<WheelSurface> wheel_surfaces_;
  bool turning_ = false;
  double turn_friction_ = 0.8;
  physics::ModelPtr model_;
  physics::LinkPtr base_;
  physics::ContactManager *contacts_ = nullptr;
  std::array<physics::JointPtr, 4> wheels_;
  event::ConnectionPtr update_;
  std::unique_ptr<ros::NodeHandle> node_;
  std::unique_ptr<ros::AsyncSpinner> spinner_;
  ros::CallbackQueue queue_;
  ros::Subscriber command_sub_, enable_sub_, landing_brake_sub_, state_sub_;
  ros::Publisher odometry_, brake_active_, wheel_contact_, turn_active_, parking_active_;
  std::mutex mutex_;
  common::Time previous_, last_contact_;
  double radius_ = 0.0215, separation_ = 0.344, torque_ = 0.2;
  double timeout_ = 0.3, max_linear_ = 0.3, max_angular_ = 0.5;
  double linear_ = 0.0, angular_ = 0.0, command_time_ = 0.0, enable_time_ = 0.0;
  bool parking_enabled_ = false, flight_armed_ = true;
  double state_time_ = -1.0, parking_torque_ = 0.1;
  bool enabled_ = false;
  bool landing_brake_ = false;
  double landing_brake_time_ = 0.0, brake_torque_ = 0.1;
};
GZ_REGISTER_MODEL_PLUGIN(AmphibiousGroundDrive)
}
