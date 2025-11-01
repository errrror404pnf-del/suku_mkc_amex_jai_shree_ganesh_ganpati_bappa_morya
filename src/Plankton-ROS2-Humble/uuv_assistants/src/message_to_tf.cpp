// SPDX-License-Identifier: Apache-2.0 AND BSD-3-Clause
// Copyright (c) 2020 The Plankton Authors.
// All rights reserved.
//
// Derived from:
// - UUV Simulator (Apache License 2.0)
// - hector_localization (BSD 3-Clause License)

#include "rclcpp/rclcpp.hpp"
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

std::string g_odometry_topic;
std::string g_pose_topic;
std::string g_imu_topic;
std::string g_frame_id;
std::string g_footprint_frame_id = "base_footprint";
std::string g_position_frame_id;
std::string g_stabilized_frame_id = "base_stabilized";
std::string g_child_frame_id;

bool g_publish_roll_pitch = true;

std::unique_ptr<tf2_ros::TransformBroadcaster> g_transform_broadcaster;
rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr g_pose_publisher;
rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr g_euler_publisher;

std::string stripSlash(const std::string& in) {
  return (!in.empty() && in[0] == '/') ? in.substr(1) : in;
}

void addTransform(std::vector<geometry_msgs::msg::TransformStamped>& transforms,
                  const tf2::Stamped<tf2::Transform>& tf, const std::string& child_frame_id) {
  auto msg = tf2::toMsg(tf);
  msg.child_frame_id = child_frame_id;
  transforms.push_back(msg);
}

void sendTransform(const geometry_msgs::msg::Pose& pose,
                   const std_msgs::msg::Header& header,
                   std::string child_frame_id = "") {
  std::vector<geometry_msgs::msg::TransformStamped> transforms;

  tf2::Stamped<tf2::Transform> tf;
  tf.stamp_ = tf2::TimePoint(
    std::chrono::seconds(header.stamp.sec) +
    std::chrono::nanoseconds(header.stamp.nanosec));

  tf.frame_id_ = stripSlash(g_frame_id.empty() ? header.frame_id : g_frame_id);
  if (!g_child_frame_id.empty()) child_frame_id = g_child_frame_id;
  if (child_frame_id.empty()) child_frame_id = "base_link";

  tf2::Quaternion orientation;
  tf2::fromMsg(pose.orientation, orientation);
  double roll, pitch, yaw;
  tf2::Matrix3x3(orientation).getRPY(roll, pitch, yaw);
  tf2::Vector3 position;
  tf2::fromMsg(pose.position, position);

  if (!g_position_frame_id.empty() && child_frame_id != g_position_frame_id) {
    tf.setOrigin(tf2::Vector3(position.x(), position.y(), position.z()));
    tf.setRotation(tf2::Quaternion(0, 0, 0, 1));
    addTransform(transforms, tf, stripSlash(g_position_frame_id));
  }

  if (!g_footprint_frame_id.empty() && child_frame_id != g_footprint_frame_id) {
    tf.setOrigin(tf2::Vector3(position.x(), position.y(), 0.0));
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);
    tf.setRotation(q);
    addTransform(transforms, tf, stripSlash(g_footprint_frame_id));
    yaw = 0.0;
    position.setX(0.0); position.setY(0.0);
    tf.frame_id_ = stripSlash(g_footprint_frame_id);
  }

  if (!g_stabilized_frame_id.empty() && child_frame_id != g_stabilized_frame_id) {
    tf.setOrigin(tf2::Vector3(0.0, 0.0, position.z()));
    tf.setBasis(tf2::Matrix3x3::getIdentity());
    addTransform(transforms, tf, stripSlash(g_stabilized_frame_id));
    position.setZ(0.0);
    tf.frame_id_ = stripSlash(g_stabilized_frame_id);
  }

  if (g_publish_roll_pitch) {
    tf.setOrigin(position);
    tf2::Quaternion q;
    q.setRPY(roll, pitch, yaw);
    tf.setRotation(q);
    addTransform(transforms, tf, stripSlash(child_frame_id));
  }

  g_transform_broadcaster->sendTransform(transforms);

  if (g_pose_publisher) {
    geometry_msgs::msg::PoseStamped pose_stamped;
    pose_stamped.pose = pose;
    pose_stamped.header = header;
    g_pose_publisher->publish(pose_stamped);
  }

  if (g_euler_publisher) {
    geometry_msgs::msg::Vector3Stamped euler;
    euler.header = header;
    euler.vector.x = roll;
    euler.vector.y = pitch;
    euler.vector.z = yaw;
    g_euler_publisher->publish(euler);
  }
}

void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
  sendTransform(msg->pose.pose, msg->header, msg->child_frame_id);
}

void poseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
  sendTransform(msg->pose, msg->header);
}

void imuCallback(const sensor_msgs::msg::Imu::SharedPtr imu) {
  std::vector<geometry_msgs::msg::TransformStamped> transforms;

  tf2::Stamped<tf2::Transform> tf;
  tf.stamp_ = tf2::TimePoint(
    std::chrono::seconds(imu->header.stamp.sec) +
    std::chrono::nanoseconds(imu->header.stamp.nanosec));
  tf.frame_id_ = stripSlash(g_stabilized_frame_id);

  std::string child_frame_id = g_child_frame_id.empty() ? "base_link" : g_child_frame_id;

  tf2::Quaternion orientation;
  tf2::fromMsg(imu->orientation, orientation);
  double roll, pitch, yaw;
  tf2::Matrix3x3(orientation).getRPY(roll, pitch, yaw);
  tf2::Quaternion rollpitch;
  rollpitch.setRPY(roll, pitch, 0.0);

  if (g_publish_roll_pitch) {
    tf.setOrigin(tf2::Vector3(0.0, 0.0, 0.0));
    tf.setRotation(rollpitch);
    addTransform(transforms, tf, stripSlash(child_frame_id));
  }

  if (!transforms.empty()) {
    g_transform_broadcaster->sendTransform(transforms);
  }

  if (g_pose_publisher) {
    geometry_msgs::msg::PoseStamped pose_msg;
    pose_msg.header.stamp = imu->header.stamp;
    pose_msg.header.frame_id = g_stabilized_frame_id;
    pose_msg.pose.orientation = tf2::toMsg(rollpitch);
    g_pose_publisher->publish(pose_msg);
  }
}

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("message_to_tf",
    rclcpp::NodeOptions().allow_undeclared_parameters(true).automatically_declare_parameters_from_overrides(true));

  node->get_parameter("odometry_topic", g_odometry_topic);
  node->get_parameter("pose_topic", g_pose_topic);
  node->get_parameter("imu_topic", g_imu_topic);
  node->get_parameter("frame_id", g_frame_id);
  node->get_parameter("footprint_frame_id", g_footprint_frame_id);
  node->get_parameter("position_frame_id", g_position_frame_id);
  node->get_parameter("stabilized_frame_id", g_stabilized_frame_id);
  node->get_parameter("child_frame_id", g_child_frame_id);
  node->get_parameter("publish_roll_pitch", g_publish_roll_pitch);

  g_transform_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(node);

  int subs = 0;
  if (!g_odometry_topic.empty()) {
    node->create_subscription<nav_msgs::msg::Odometry>(g_odometry_topic, 10, odomCallback);
    subs++;
  }
  if (!g_pose_topic.empty()) {
    node->create_subscription<geometry_msgs::msg::PoseStamped>(g_pose_topic, 10, poseCallback);
    subs++;
  }
  if (!g_imu_topic.empty()) {
    node->create_subscription<sensor_msgs::msg::Imu>(g_imu_topic, 10, imuCallback);
    subs++;
  }

  if (subs == 0) {
    RCLCPP_FATAL(node->get_logger(), "No topic configured");
    return 1;
  } else if (subs > 1) {
    RCLCPP_FATAL(node->get_logger(), "Multiple input topics set. Only one is allowed.");
    return 1;
  }

  bool publish_pose = true;
  node->get_parameter("publish_pose", publish_pose);
  if (publish_pose) {
    std::string publish_pose_topic;
    node->get_parameter("publish_pose_topic", publish_pose_topic);
    g_pose_publisher = node->create_publisher<geometry_msgs::msg::PoseStamped>(
      publish_pose_topic.empty() ? "~/pose" : publish_pose_topic, 10);
  }

  bool publish_euler = true;
  node->get_parameter("publish_euler", publish_euler);
  if (publish_euler) {
    std::string publish_euler_topic;
    node->get_parameter("publish_euler_topic", publish_euler_topic);
    g_euler_publisher = node->create_publisher<geometry_msgs::msg::Vector3Stamped>(
      publish_euler_topic.empty() ? "~/euler" : publish_euler_topic, 10);
  }

  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}