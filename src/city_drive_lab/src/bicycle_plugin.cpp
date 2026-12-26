// Kinematic bicycle model. This plugin deliberately excludes tire dynamics.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_ros/transform_broadcaster.h>

namespace city_drive_lab {
class BicyclePlugin : public gazebo::ModelPlugin {
 public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override {
    model_ = model;
    node_ = gazebo_ros::Node::Get(sdf);
    odom_ = node_->create_publisher<nav_msgs::msg::Odometry>("odom", 10);
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(node_);
    sub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10, [this](geometry_msgs::msg::Twist::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->angular.z)) return;
        requested_v_ = msg->linear.x;
        requested_w_ = msg->angular.z;
        received_ = std::chrono::steady_clock::now();
      });
    last_ = model_->GetWorld()->SimTime();
    update_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      std::bind(&BicyclePlugin::Update, this));
  }

 private:
  static double Approach(double current, double target, double step) {
    return current + std::clamp(target - current, -step, step);
  }
  void Update() {
    const auto now = model_->GetWorld()->SimTime();
    double dt = (now - last_).Double();
    last_ = now;
    if (dt <= 0) { speed_ = steer_ = 0; return; }
    dt = std::min(dt, 0.05);
    double v, w;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const bool fresh = std::chrono::steady_clock::now() - received_ < std::chrono::milliseconds(700);
      v = fresh ? std::clamp(requested_v_, -1.0, 8.0) : 0.0;
      w = fresh ? requested_w_ : 0.0;
    }
    const double desired_steer = std::abs(v) > 0.05
      ? std::clamp(std::atan(wheelbase_ * w / v), -max_steer_, max_steer_) : 0.0;
    speed_ = Approach(speed_, v, 1.5 * dt);
    steer_ = Approach(steer_, desired_steer, 1.2 * dt);
    const double yaw_rate = speed_ * std::tan(steer_) / wheelbase_;
    auto pose = model_->WorldPose();
    const double yaw = pose.Rot().Yaw();
    const double mid = yaw + yaw_rate * dt * 0.5;
    pose.Set(pose.Pos().X() + speed_ * std::cos(mid) * dt,
             pose.Pos().Y() + speed_ * std::sin(mid) * dt,
             0.02, 0, 0, yaw + yaw_rate * dt);
    model_->SetWorldPose(pose);

    if ((now - last_pub_).Double() < 0.033) return;
    last_pub_ = now;
    nav_msgs::msg::Odometry msg;
    msg.header.stamp.sec = now.sec;
    msg.header.stamp.nanosec = now.nsec;
    msg.header.frame_id = "odom";
    msg.child_frame_id = "base_link";
    msg.pose.pose.position.x = pose.Pos().X();
    msg.pose.pose.position.y = pose.Pos().Y();
    msg.pose.pose.orientation.z = std::sin((yaw + yaw_rate * dt) / 2);
    msg.pose.pose.orientation.w = std::cos((yaw + yaw_rate * dt) / 2);
    msg.twist.twist.linear.x = speed_;
    msg.twist.twist.angular.z = yaw_rate;
    odom_->publish(msg);
    geometry_msgs::msg::TransformStamped transform;
    transform.header = msg.header;
    transform.child_frame_id = msg.child_frame_id;
    transform.transform.translation.x = msg.pose.pose.position.x;
    transform.transform.translation.y = msg.pose.pose.position.y;
    transform.transform.rotation = msg.pose.pose.orientation;
    tf_->sendTransform(transform);
  }

  static constexpr double wheelbase_ = 2.65;
  static constexpr double max_steer_ = 0.55;
  gazebo::physics::ModelPtr model_;
  gazebo::event::ConnectionPtr update_;
  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  gazebo::common::Time last_, last_pub_;
  std::mutex mutex_;
  double requested_v_ = 0, requested_w_ = 0, speed_ = 0, steer_ = 0;
  std::chrono::steady_clock::time_point received_{};
};
GZ_REGISTER_MODEL_PLUGIN(BicyclePlugin)
}  // namespace city_drive_lab
