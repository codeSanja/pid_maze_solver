#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "yaml-cpp/yaml.h"

using namespace std::chrono_literals;

enum class State { TURN, MOVE };

class PIDMazeSolver : public rclcpp::Node {
public:
  PIDMazeSolver(int scene_number)
      : Node("pid_maze_solver_node"), scene_number_(scene_number) {
    waypoints_ = readWaypointsYAML();
    SelectSpeeds();
    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/odometry/filtered", 10,
        std::bind(&PIDMazeSolver::odom_callback, this, std::placeholders::_1));
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", 10, std::bind(&PIDMazeSolver::scan_callback, this, std::placeholders::_1));
    timer_ = create_wall_timer(100ms, std::bind(&PIDMazeSolver::control_loop, this));
    RCLCPP_INFO(get_logger(),
                "PID maze solver started: scene = %d, %zu waypoints | distance PID Kp = %.2f, "
                "Ki = %.2f, Kd = %.2f, max %.2f m/s | turn PID Kp = %.2f, Ki = %.2f, Kd = %.2f, "
                "max %.2f rad/s",
                scene_number_, waypoints_.size(), kp_dist_, ki_dist_, kd_dist_, max_speed_,
                kp_turn_, ki_turn_, kd_turn_, max_turn_speed_);
  }

private:
  std::vector<std::vector<double>> readWaypointsYAML() {
    std::vector<std::vector<double>> waypoints;
    std::string package_share_directory =
        ament_index_cpp::get_package_share_directory("pid_maze_solver");
    std::string waypoint_file_name = "";
    switch (scene_number_) {
    case 1:
      waypoint_file_name = "waypoints_sim.yaml";
      break;
    case 2:
      waypoint_file_name = "waypoints_real.yaml";
      break;
    case 3:
      waypoint_file_name = "reverse_waypoints_sim.yaml";
      break;
    case 4:
      waypoint_file_name = "reverse_waypoints_real.yaml";
      break;
    default:
      RCLCPP_ERROR(get_logger(), "Invalid Scene Number: %d", scene_number_);
    }
    RCLCPP_INFO(get_logger(), "Waypoint file loaded: %s", waypoint_file_name.c_str());
    std::string yaml_file_path = package_share_directory + "/waypoints/" + waypoint_file_name;

    try {
      YAML::Node config = YAML::LoadFile(yaml_file_path);
      if (config["waypoints"]) {
        for (const auto &wp : config["waypoints"]) {
          waypoints.push_back({wp[0].as<double>(), wp[1].as<double>(), wp[2].as<double>()});
        }
      }
    } catch (const YAML::Exception &e) {
      RCLCPP_ERROR(get_logger(), "Failed to load YAML file: %s", e.what());
    }
    return waypoints;
  }

  void SelectSpeeds() {
    switch (scene_number_) {
    case 1:
    case 3:
      max_speed_ = 0.5;
      max_turn_speed_ = 1.5;
      self_min_ = 0.18;
      self_range_ = 0.0;
      slow_min_ = 1.0;
      break;
    case 2:
    case 4:
      max_speed_ = 0.3;
      max_turn_speed_ = 0.5;
      self_min_ = 0.0;
      self_angle_ = -2.99;
      self_half_width_ = 0.10;
      self_range_ = 0.25;
      slow_min_ = 0.3;
      break;
    default:
      break;
    }
  }

  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    x_ = msg->pose.pose.position.x;
    y_ = msg->pose.pose.position.y;
    tf2::Quaternion q(msg->pose.pose.orientation.x, msg->pose.pose.orientation.y,
                      msg->pose.pose.orientation.z, msg->pose.pose.orientation.w);
    double roll, pitch;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw_);
    odom_received_ = true;
  }

  void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    scan_ = msg;
  }

  double normalize(double angle) {
    return std::atan2(std::sin(angle), std::cos(angle));
  }

  double sector_min(double robot_angle, double half_width) {
    double closest = scan_->range_max;
    const int n = static_cast<int>(scan_->ranges.size());
    for (double a = robot_angle - half_width; a <= robot_angle + half_width;
         a += scan_->angle_increment) {
      const double laser_angle = normalize(a - laser_yaw_);
      int i = static_cast<int>(std::round((laser_angle - scan_->angle_min) / scan_->angle_increment));
      i = std::clamp(i, 0, n - 1);
      const double r = scan_->ranges[i];
      const bool self_ray = r < self_range_ && std::abs(normalize(a - self_angle_)) < self_half_width_;
      if (std::isfinite(r) && !self_ray &&
          r >= std::max(static_cast<double>(scan_->range_min), self_min_)) {
        closest = std::min(closest, r);
      }
    }
    return closest;
  }

  void control_loop() {
    if (!odom_received_ || !scan_) {
      return;
    }

    if (index_ >= waypoints_.size()) {
      geometry_msgs::msg::Twist stop;
      cmd_vel_pub_->publish(stop);
      RCLCPP_INFO(get_logger(), "All %zu waypoints done, final x = %.3f, y = %.3f, yaw = %.3f",
                  waypoints_.size(), x_, y_, yaw_);
      timer_->cancel();
      rclcpp::shutdown();
      return;
    }

    if (!segment_started_) {
      start_turn();
    }

    if (state_ == State::TURN) {
      turn_step();
    } else {
      move_step();
    }
  }

  void start_turn() {
    if (index_ == 0) {
      target_x_ = x_;
      target_y_ = y_;
      target_yaw_ = yaw_;
    }
    const double dphi = waypoints_[index_][2];
    target_yaw_ = normalize(target_yaw_ + dphi);
    integral_ = 0.0;
    prev_error_ = normalize(target_yaw_ - yaw_);
    reached_ = false;
    pause_ticks_ = 0;
    segment_start_time_ = now();
    state_ = State::TURN;
    segment_started_ = true;
    RCLCPP_INFO(get_logger(), "Waypoint %zu: TURN by %.3f -> target yaw = %.3f", index_ + 1,
                dphi, target_yaw_);
  }

  void start_move() {
    const double dx = waypoints_[index_][0];
    const double dy = waypoints_[index_][1];
    target_x_ += std::cos(target_yaw_) * dx - std::sin(target_yaw_) * dy;
    target_y_ += std::sin(target_yaw_) * dx + std::cos(target_yaw_) * dy;
    integral_ = 0.0;
    prev_error_ = std::hypot(target_x_ - x_, target_y_ - y_);
    reached_ = false;
    stopped_early_ = false;
    pause_ticks_ = 0;
    segment_start_time_ = now();
    state_ = State::MOVE;
    RCLCPP_INFO(get_logger(), "Waypoint %zu: MOVE dx = %.3f, dy = %.3f -> target x = %.3f, y = %.3f",
                index_ + 1, dx, dy, target_x_, target_y_);
  }

  void turn_step() {
    const double error = normalize(target_yaw_ - yaw_);

    if (!reached_ && std::abs(error) < turn_tolerance_) {
      reached_ = true;
      RCLCPP_INFO(get_logger(), "Turned waypoint %zu in %.1f s: yaw error = %.3f", index_ + 1,
                  (now() - segment_start_time_).seconds(), error);
    }

    integral_ += dt_ * error;
    integral_ = std::clamp(integral_, -integral_max_, integral_max_);
    const double derivative = (error - prev_error_) / dt_;
    prev_error_ = error;
    double turn_speed = kp_turn_ * error + ki_turn_ * integral_ + kd_turn_ * derivative;
    turn_speed = std::clamp(turn_speed, -max_turn_speed_, max_turn_speed_);

    geometry_msgs::msg::Twist cmd;
    cmd.angular.z = turn_speed;
    cmd_vel_pub_->publish(cmd);

    if (reached_) {
      pause_ticks_++;
      if (pause_ticks_ >= pause_ticks_max_) {
        start_move();
      }
    }
  }

  void finish_pause(double distance) {
    pause_ticks_++;
    if (pause_ticks_ >= pause_ticks_max_) {
      RCLCPP_INFO(get_logger(), "Waypoint %zu settled: distance left = %.3f", index_ + 1,
                  distance);
      index_++;
      segment_started_ = false;
    }
  }

  void move_step() {
    const double ex = target_x_ - x_;
    const double ey = target_y_ - y_;
    const double distance = std::hypot(ex, ey);
    const double yaw_error = normalize(target_yaw_ - yaw_);

    if (stopped_early_) {
      geometry_msgs::msg::Twist stop;
      cmd_vel_pub_->publish(stop);
      finish_pause(distance);
      return;
    }

    const double front = sector_min(0.0, wall_half_width_);
    const double left = sector_min(M_PI / 2, wall_half_width_);
    const double back = sector_min(M_PI, wall_half_width_);
    const double right = sector_min(-M_PI / 2, wall_half_width_);
    const double closest = std::min({front, left, back, right});
    const double slow = std::clamp((closest - wall_hit_) / (wall_safe_ - wall_hit_), slow_min_, 1.0);

    if (!reached_ && distance < distance_tolerance_) {
      reached_ = true;
      RCLCPP_INFO(get_logger(),
                  "Reached waypoint %zu in %.1f s: distance left = %.3f, yaw error = %.3f",
                  index_ + 1, (now() - segment_start_time_).seconds(), distance, yaw_error);
    }

    integral_ += dt_ * distance;
    integral_ = std::min(integral_, integral_max_);
    const double derivative = (distance - prev_error_) / dt_;
    prev_error_ = distance;
    double speed = kp_dist_ * distance + ki_dist_ * integral_ + kd_dist_ * derivative;
    speed = std::clamp(speed, 0.0, max_speed_) * slow;

    geometry_msgs::msg::Twist cmd;
    if (distance > 1e-6) {
      const double ex_robot = std::cos(yaw_) * ex + std::sin(yaw_) * ey;
      const double ey_robot = -std::sin(yaw_) * ex + std::cos(yaw_) * ey;
      cmd.linear.x = speed * ex_robot / distance;
      cmd.linear.y = speed * ey_robot / distance;

      if (!reached_ && distance < goal_zone_) {
        const double move_angle = std::atan2(ey_robot, ex_robot);
        const double ahead = sector_min(move_angle, ahead_half_width_);
        if (ahead < wall_stop_) {
          reached_ = true;
          stopped_early_ = true;
          RCLCPP_INFO(get_logger(),
                      "Stopped early on waypoint %zu in %.1f s: wall ahead = %.3f, distance "
                      "left = %.3f, yaw error = %.3f",
                      index_ + 1, (now() - segment_start_time_).seconds(), ahead, distance,
                      yaw_error);
          target_x_ = x_;
          target_y_ = y_;
          geometry_msgs::msg::Twist stop;
          cmd_vel_pub_->publish(stop);
          finish_pause(0.0);
          return;
        }
      }
    }

    double push_x = k_wall_ * (std::max(0.0, wall_safe_ - back) - std::max(0.0, wall_safe_ - front));
    double push_y = k_wall_ * (std::max(0.0, wall_safe_ - right) - std::max(0.0, wall_safe_ - left));
    push_x = std::clamp(push_x, -max_push_, max_push_);
    push_y = std::clamp(push_y, -max_push_, max_push_);
    const double move_speed = std::hypot(cmd.linear.x, cmd.linear.y);
    if (move_speed > 1e-6) {
      const double ux = cmd.linear.x / move_speed;
      const double uy = cmd.linear.y / move_speed;
      const double along = push_x * ux + push_y * uy;
      push_x -= along * ux;
      push_y -= along * uy;
    }
    cmd.linear.x += push_x;
    cmd.linear.y += push_y;

    cmd.angular.z = std::clamp(kp_yaw_ * yaw_error, -max_yaw_rate_, max_yaw_rate_);
    cmd_vel_pub_->publish(cmd);

    if (std::hypot(push_x, push_y) > 0.001) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
                           "Wall push on waypoint %zu: front = %.3f, left = %.3f, back = %.3f, "
                           "right = %.3f -> push x = %.3f, y = %.3f, slow = %.2f",
                           index_ + 1, front, left, back, right, push_x, push_y, slow);
    }

    if (reached_) {
      finish_pause(distance);
    }
  }

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  int scene_number_;
  double x_ = 0.0;
  double y_ = 0.0;
  double yaw_ = 0.0;
  bool odom_received_ = false;
  sensor_msgs::msg::LaserScan::SharedPtr scan_;

  std::vector<std::vector<double>> waypoints_;
  size_t index_ = 0;
  State state_ = State::TURN;
  bool segment_started_ = false;
  bool reached_ = false;
  bool stopped_early_ = false;
  int pause_ticks_ = 0;
  const int pause_ticks_max_ = 10;
  rclcpp::Time segment_start_time_;
  double target_x_ = 0.0;
  double target_y_ = 0.0;
  double target_yaw_ = 0.0;

  const double kp_dist_ = 1.5;
  const double ki_dist_ = 0.1;
  const double kd_dist_ = 0.4;
  double max_speed_ = 0.5;
  const double distance_tolerance_ = 0.01;

  const double kp_turn_ = 1.5;
  const double ki_turn_ = 0.1;
  const double kd_turn_ = 0.4;
  double max_turn_speed_ = 1.5;
  const double turn_tolerance_ = 0.01;

  const double kp_yaw_ = 1.0;
  const double max_yaw_rate_ = 0.5;

  const double dt_ = 0.1;
  const double integral_max_ = 0.5;
  double integral_ = 0.0;
  double prev_error_ = 0.0;

  const double laser_yaw_ = M_PI;
  const double wall_safe_ = 0.22;
  const double wall_half_width_ = 0.8;
  const double k_wall_ = 3.0;
  const double max_push_ = 0.15;
  double self_min_ = 0.18;
  double self_angle_ = 0.0;
  double self_half_width_ = 0.0;
  double self_range_ = 0.0;
  double slow_min_ = 1.0;
  const double wall_hit_ = 0.15;
  const double wall_stop_ = 0.20;
  const double ahead_half_width_ = 0.5;
  const double goal_zone_ = 0.15;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  int scene_number = 1;
  if (argc > 1) {
    scene_number = std::atoi(argv[1]);
  }
  auto node = std::make_shared<PIDMazeSolver>(scene_number);
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}