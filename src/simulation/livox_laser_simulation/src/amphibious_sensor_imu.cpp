#include <functional>
#include <memory>
#include <string>
#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/sensors/ImuSensor.hh>
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>

namespace gazebo {

class AmphibiousSensorImu : public SensorPlugin {
public:
    ~AmphibiousSensorImu() override {
        connection.reset();
    }

    void Load(sensors::SensorPtr parent, sdf::ElementPtr configuration) override {
        sensor = std::dynamic_pointer_cast<sensors::ImuSensor>(parent);
        if (!sensor || !ros::isInitialized()) {
            gzerr << "Amphibious IMU requires an IMU sensor and gazebo_ros.\n";
            return;
        }
        if (!configuration->HasElement("frameName") || !configuration->HasElement("topicName")) {
            gzerr << "Amphibious IMU requires frameName and topicName.\n";
            return;
        }
        frame = configuration->Get<std::string>("frameName");
        const auto topic = configuration->Get<std::string>("topicName");
        const auto robot_namespace = configuration->HasElement("robotNamespace")
            ? configuration->Get<std::string>("robotNamespace") : std::string("/");
        node.reset(new ros::NodeHandle(robot_namespace));
        publisher = node->advertise<sensor_msgs::Imu>(topic, 10);
        connection = sensor->ConnectUpdated(std::bind(&AmphibiousSensorImu::Publish, this));
        sensor->SetActive(true);
    }

private:
    void Publish() {
        const auto timestamp = sensor->LastUpdateTime();
        if (timestamp <= previous) {
            if (timestamp < previous) {
                previous = timestamp;
            }
            return;
        }
        previous = timestamp;
        if (publisher.getNumSubscribers() == 0) {
            return;
        }
        sensor_msgs::Imu message;
        message.header.stamp = ros::Time(timestamp.sec, timestamp.nsec);
        message.header.frame_id = frame;
        message.orientation.w = 1.0;
        message.orientation_covariance[0] = -1.0;
        const auto acceleration = sensor->LinearAcceleration();
        const auto angular_velocity = sensor->AngularVelocity();
        message.linear_acceleration.x = acceleration.X();
        message.linear_acceleration.y = acceleration.Y();
        message.linear_acceleration.z = acceleration.Z();
        message.angular_velocity.x = angular_velocity.X();
        message.angular_velocity.y = angular_velocity.Y();
        message.angular_velocity.z = angular_velocity.Z();
        publisher.publish(message);
    }

    sensors::ImuSensorPtr sensor;
    event::ConnectionPtr connection;
    std::unique_ptr<ros::NodeHandle> node;
    ros::Publisher publisher;
    common::Time previous;
    std::string frame;
};

GZ_REGISTER_SENSOR_PLUGIN(AmphibiousSensorImu)

}
