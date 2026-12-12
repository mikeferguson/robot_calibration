/*
 * Copyright (C) 2022-2024 Michael Ferguson
 * Copyright (C) 2015 Fetch Robotics Inc.
 * Copyright (C) 2014 Unbounded Robotics Inc.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

// Author: Michael Ferguson

#include <cmath>
#include <fstream>
#include <robot_calibration/optimization/base_calibration.hpp>

#define PI          3.14159265359

static const rclcpp::Logger LOGGER = rclcpp::get_logger("robot_calibration");
using std::placeholders::_1;

namespace robot_calibration
{
BaseCalibration::BaseCalibration()
  : rclcpp::Node("base_calibration_node"),
    ready_(false)
{
  // Setup times
  last_odom_stamp_ = last_imu_stamp_ = last_scan_stamp_ = this->now();

  // Min/Max acceptable error to continue aligning with wall
  min_angle_ = this->declare_parameter<double>("min_angle", -0.5);
  max_angle_ = this->declare_parameter<double>("max_angle", 0.5);

  // How fast to accelerate
  accel_limit_ = this->declare_parameter<double>("accel_limit", 2.0);
  linear_accel_limit_ = this->declare_parameter<double>("linear_accel_limit", 0.5);
  // Maximum velocity to command base during alignment
  align_velocity_ = this->declare_parameter<double>("align_velocity", 0.2);
  // Gain to turn alignment error into velocity
  align_gain_ = this->declare_parameter<double>("align_gain", 2.0);
  // Tolerance when aligning the base
  align_tolerance_ = this->declare_parameter<double>("align_tolerance", 0.2);
  // Tolerance for r2
  r2_tolerance_ = this->declare_parameter<double>("r2_tolerance", 0.1);

  // Command publisher
  cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);

  // Subscribe
  odom_subscriber_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "odom", 5, std::bind(&BaseCalibration::odometryCallback, this, _1));
  imu_subscriber_ =  this->create_subscription<sensor_msgs::msg::Imu>(
    "imu", 5, std::bind(&BaseCalibration::imuCallback, this, _1));
  scan_subscriber_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
    "base_scan", 1, std::bind(&BaseCalibration::laserCallback, this, _1));

  resetInternal();
}

void BaseCalibration::clearMessages()
{
  scan_.clear();
  odom_.clear();
  imu_.clear();

  rollout_odom_.clear();
  rollout_scan_.clear();
}

std::string BaseCalibration::print()
{
  std::stringstream ss;
  ss << scan_r2_ << " " << imu_angle_ << " " << odom_angle_ << " " << scan_angle_;
  return ss.str();
}

std::string BaseCalibration::printCalibrationData()
{
  // Output calibrated values
  std::stringstream ss;

  // Compute track width and gyro scale
  if (!scan_.empty())
  {
    double odom_scale = 0.0;
    double imu_scale = 0.0;

    // Get sum
    for (size_t i = 0; i < scan_.size(); ++i)
    {
      odom_scale += (scan_[i] - odom_[i]) / odom_[i];
      imu_scale += (scan_[i] - imu_[i]) / imu_[i];
    }
    // Divide sum by size
    odom_scale /= scan_.size();
    imu_scale /= scan_.size();

    ss << "track_width_scale: " << (1.0 + odom_scale) << std::endl;
    ss << "imu_scale: " << (1.0 + imu_scale) << std::endl;
  }

  // Compute rollout scale
  if (!rollout_odom_.empty())
  {
    double scale = 0.0;

    // Get sums
    for (size_t i = 0; i < rollout_odom_.size(); ++i)
    {
      scale += (rollout_scan_[i] - rollout_odom_[i]) / rollout_odom_[i];
    }
    // Divide sum by size
    scale /= rollout_odom_.size();

    ss << "rollout_scale: " << (1.0 + scale) << std::endl;
  }

  return ss.str();
}

bool BaseCalibration::align(double angle, bool verbose)
{
  while (!ready_)
  {
    RCLCPP_WARN(LOGGER, "Not ready!");
    rclcpp::sleep_for(std::chrono::milliseconds(100));
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.spin_node_some(this->shared_from_this());
  }

  std::cout << "aligning..." << std::endl;

  double error = scan_angle_ - angle;
  while (fabs(error) > align_tolerance_ || (scan_r2_ < r2_tolerance_))
  {
    if (verbose)
    {
      std::cout << scan_r2_ << " " << scan_angle_ << std::endl;
    }

    // Send command
    double velocity = std::min(std::max(error * align_gain_, -align_velocity_), align_velocity_);
    sendVelocityCommand(0.0, velocity);

    // Sleep a moment
    rclcpp::sleep_for(std::chrono::milliseconds(20));
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.spin_node_some(this->shared_from_this());

    // Update error before comparing again
    error = scan_angle_ - angle;

    // Exit if shutting down
    if (!rclcpp::ok())
    {
      sendVelocityCommand(0.0, 0.0);
      return false;
    }
  }

  // Done - stop the robot
  sendVelocityCommand(0.0, 0.0);
  std::cout << "...done" << std::endl;
  rclcpp::sleep_for(std::chrono::milliseconds(250));

  return true;
}

bool BaseCalibration::spin(double velocity, int rotations, bool verbose)
{
  double scan_start = scan_angle_;

  // Align straight at the wall
  align(0.0, verbose);
  resetInternal();
  std::cout << "spin..." << std::endl;

  // Need to account for de-acceleration time (v^2/2a)
  double angle = rotations * 2 * PI - (0.5 * velocity * velocity / accel_limit_);

  while (fabs(odom_angle_) < angle)
  {
    if (verbose)
    {
      std::cout << scan_angle_ << " " << odom_angle_ << " " << imu_angle_ << std::endl;
    }
    sendVelocityCommand(0.0, velocity);
    rclcpp::sleep_for(std::chrono::milliseconds(20));
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.spin_node_some(this->shared_from_this());

    // Exit if shutting down
    if (!rclcpp::ok())
    {
      sendVelocityCommand(0.0, 0.0);
      return false;
    }
  }

  // Stop the robot
  sendVelocityCommand(0.0, 0.0);
  std::cout << "...done" << std::endl;

  // Wait to stop
  rclcpp::sleep_for(std::chrono::seconds(1));

  // Save measurements
  imu_.push_back(imu_angle_);
  odom_.push_back(odom_angle_);
  if (velocity > 0)
  {
    scan_.push_back(scan_start + 2 * rotations * PI - scan_angle_);
  }
  else
  {
    scan_.push_back(scan_start - 2 * rotations * PI - scan_angle_);
  }

  return true;
}

bool BaseCalibration::rollout(double velocity, double distance, bool verbose)
{
  // Align straight at the wall
  align(0.0, verbose);
  resetInternal();
  std::cout << "rollout..." << std::endl;

  double scan_start = scan_dist_;

  // Need to account for de-acceleration time (v^2/2a)
  double d = fabs(distance) - (0.5 * velocity * velocity / linear_accel_limit_);

  while (fabs(odom_dist_) < d)
  {
    if (verbose)
    {
      std::cout << odom_dist_ << " " << scan_dist_ << std::endl;
    }
    sendVelocityCommand(velocity, 0.0);
    rclcpp::sleep_for(std::chrono::milliseconds(20));
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.spin_node_some(this->shared_from_this());

    // Exit if shutting down
    if (!rclcpp::ok())
    {
      sendVelocityCommand(0.0, 0.0);
      return false;
    }
  }

  // Stop the robot
  sendVelocityCommand(0.0, 0.0);
  std::cout << "...done" << std::endl;

  // Wait to stop
  rclcpp::sleep_for(std::chrono::seconds(1));

  // Save measurements
  rollout_odom_.push_back(odom_dist_);
  rollout_scan_.push_back(scan_start - scan_dist_);
  return true;
}

void BaseCalibration::odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr& odom)
{
  std::lock_guard<std::recursive_mutex> lock(data_mutex_);

  double dt = rclcpp::Time(odom->header.stamp).seconds() - last_odom_stamp_.seconds();
  odom_angle_ += odom->twist.twist.angular.z * dt;
  odom_dist_ += odom->twist.twist.linear.x * dt;

  last_odom_stamp_ = odom->header.stamp;
}

void BaseCalibration::imuCallback(const sensor_msgs::msg::Imu::ConstSharedPtr& imu)
{
  std::lock_guard<std::recursive_mutex> lock(data_mutex_);

  double dt = rclcpp::Time(imu->header.stamp).seconds() - last_imu_stamp_.seconds();
  imu_angle_ += imu->angular_velocity.z * dt;

  last_imu_stamp_ = imu->header.stamp;
}

void BaseCalibration::laserCallback(const sensor_msgs::msg::LaserScan::ConstSharedPtr& scan)
{
  std::lock_guard<std::recursive_mutex> lock(data_mutex_);

  double angle = scan->angle_min;
  double mean_x, mean_y, n;
  mean_x = mean_y = n = 0;
  int start = -1;
  for (size_t i = 0; i < scan->ranges.size(); ++i, angle += scan->angle_increment)
  {
    if (angle < min_angle_ || angle > max_angle_)
    {
      continue;
    }

    if (std::isnan(scan->ranges[i]))
    {
      continue;
    }

    if (start < 0)
    {
      start = i;
    }

    // Compute point
    double px = sin(angle) * scan->ranges[i];
    double py = cos(angle) * scan->ranges[i];

    mean_x += px;
    mean_y += py;
    ++n;
  }

  if (n == 0)
  {
    return;
  }

  mean_x /= n;
  mean_y /= n;

  angle = scan->angle_min + start * scan->angle_increment;  // reset angle
  double x, y, xx, xy, yy;
  x = y = xx = xy = yy = n = 0;
  for (size_t i = start; i < scan->ranges.size(); ++i, angle += scan->angle_increment)
  {
    if (angle > max_angle_)
    {
      break;
    }

    if (std::isnan(scan->ranges[i]))
    {
      continue;
    }

    // Compute point
    double px = sin(angle) * scan->ranges[i] - mean_x;
    double py = cos(angle) * scan->ranges[i] - mean_y;

    // Sums for simple linear regression
    xx += px * px;
    xy += px * py;
    x += px;
    y += py;
    yy += py * py;
    ++n;
  }

  scan_dist_ = mean_y;
  scan_angle_ = atan2((n * xy - x * y)/(n * xx - x * x), 1.0);
  scan_r2_ = fabs(xy)/(xx * yy);
  last_scan_stamp_ = scan->header.stamp;
  ready_ = true;
}

void BaseCalibration::sendVelocityCommand(double linear, double angular)
{
  geometry_msgs::msg::Twist twist;
  twist.linear.x = linear;
  twist.angular.z = angular;
  cmd_pub_->publish(twist);
}

void BaseCalibration::resetInternal()
{
  std::lock_guard<std::recursive_mutex> lock(data_mutex_);
  odom_angle_ = odom_dist_ = imu_angle_ = scan_angle_ = scan_r2_ = 0.0;
}

}  // namespace robot_calibration
