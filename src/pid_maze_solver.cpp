#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <memory>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"

using namespace std::chrono_literals;

class PIDMazeSolver : public rclcpp::Node {
public:
  PIDMazeSolver(int scene_number)
      : Node("pid_maze_solver_node"), scene_number_(scene_number) {
    SelectWaypoints();
    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/odometry/filtered", 10,
        std::bind(&PIDMazeSolver::odom_callback, this, std::placeholders::_1));
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", 10, std::bind(&PIDMazeSolver::scan_callback, this, std::placeholders::_1));
    timer_ = create_wall_timer(100ms, std::bind(&PIDMazeSolver::control_loop, this));
    RCLCPP_INFO(get_logger(), "PID maze solver started: scene = %d, %zu waypoints",
                scene_number_, waypoints_.size());
  }

private:
  void SelectWaypoints() {
    switch (scene_number_) {
    case 1:
      waypoints_ = {{0.332, 0.0, 0.0},    {0.201, 0.0, -0.830},  {1.158, 0.058, -0.638},
                    {0.465, 0.0, 1.490},  {0.540, 0.0, 1.470},   {0.0, -0.427, 0.011},
                    {0.590, 0.0, 0.0},    {0.0, -0.515, 0.0},    {0.858, 0.075, 0.0},
                    {0.477, 0.0, 1.617},  {-0.009, 0.320, 0.0},  {0.516, -0.012, 0.021},
                    {0.363, -0.039, -0.764}, {0.697, 0.0, 0.774}};
      break;
    default:
      RCLCPP_ERROR(get_logger(), "Invalid Scene Number: %d", scene_number_);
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
      if (std::isfinite(r) && r >= scan_->range_min) {
        closest = std::min(closest, r);
      }
    }
    return closest;
  }

  void control_loop() {
    if (!odom_received_ || !scan_) {
      return;
    }
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                         "x = %.3f, y = %.3f, yaw = %.3f | front = %.3f, left = %.3f, "
                         "back = %.3f, right = %.3f",
                         x_, y_, yaw_, sector_min(0.0, sector_half_width_),
                         sector_min(M_PI / 2, sector_half_width_),
                         sector_min(M_PI, sector_half_width_),
                         sector_min(-M_PI / 2, sector_half_width_));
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

  const double laser_yaw_ = M_PI;
  const double sector_half_width_ = 0.17;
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