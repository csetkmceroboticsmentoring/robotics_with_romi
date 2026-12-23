#include <chrono>   // duration for the control-loop interval
#include <deque>    // queue of waypoints, visited one by one
#include <memory>   // make_shared for the node object

#include "geometry_msgs/msg/point_stamped.hpp"  // Incoming waypoint coordinate
#include "geometry_msgs/msg/twist.hpp"          // Velocity command sent to the robot
#include "nav_msgs/msg/odometry.hpp"            // Current robot pose
#include "rclcpp/rclcpp.hpp"                    // ROS 2 C++ client library

// Shorter names for the ROS 2 types used below.
using geometry_msgs::msg::PointStamped;
using geometry_msgs::msg::Twist;
using nav_msgs::msg::Odometry;
using rclcpp::Publisher;
using rclcpp::Subscription;
using rclcpp::TimerBase;

namespace {
constexpr double kControlRateHz = 10.0;  // Run the control loop 10 times per second
}  // namespace

// Skeleton for a waypoint follower.
// Students subscribe to waypoints and odometry, then fill in the PD controller
// that publishes /cmd_vel and walks through the queue one waypoint at a time.
//
// Topics:
//   subscribe  /waypoint   geometry_msgs/msg/PointStamped
//   subscribe  /odom       nav_msgs/msg/Odometry
//   publish    /cmd_vel    geometry_msgs/msg/Twist
//
// Gazebo uses different names. Remap them when running in simulation:
//   /odom    -> /model/romi/odometry
//   /cmd_vel -> /model/romi/cmd_vel
class WaypointNode : public rclcpp::Node {
public:
  WaypointNode()
  : Node("waypoint_node"),  // Register this program with ROS 2 as "waypoint_node"
    have_odom_(false) {
    // Queue each incoming waypoint. The controller visits them in arrival order.
    waypoint_sub_ = create_subscription<PointStamped>(
        "/waypoint", 10,
        std::bind(&WaypointNode::OnWaypoint, this, std::placeholders::_1));

    // PD control needs the current pose. Odometry provides x, y, and heading.
    odom_sub_ = create_subscription<Odometry>(
        "/odom", 10,
        std::bind(&WaypointNode::OnOdom, this, std::placeholders::_1));

    // 10 means ROS 2 can hold up to 10 unsent messages if a listener is slow.
    cmd_vel_pub_ = create_publisher<Twist>("/cmd_vel", 10);

    const auto period = std::chrono::duration<double>(1.0 / kControlRateHz);
    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        std::bind(&WaypointNode::OnTimer, this));

    RCLCPP_INFO(get_logger(), "waypoint_node started. Waiting for /waypoint and /odom.");
  }

  // Send a zero velocity so the robot stops when this node exits.
  void Stop() {
    Twist stop;  // Default Twist values are all zero
    cmd_vel_pub_->publish(stop);
  }

private:
  // Called whenever a new waypoint coordinate arrives.
  void OnWaypoint(const PointStamped::SharedPtr msg) {
    waypoints_.push_back(*msg);
    RCLCPP_INFO(
        get_logger(),
        "Queued waypoint (%.3f, %.3f). Queue size: %zu",
        msg->point.x, msg->point.y, waypoints_.size());
  }

  // Called whenever a new odometry sample arrives.
  void OnOdom(const Odometry::SharedPtr msg) {
    odom_ = *msg;
    have_odom_ = true;
  }

  // Called by the timer. Students implement the PD controller here.
  void OnTimer() {
    // Hold still until the first odometry sample and at least one waypoint arrive.
    if (!have_odom_ || waypoints_.empty()) {
      Stop();
      return;
    }

    // TODO(students): Read waypoints_.front() and compute the distance and heading
    // error from odom_. Use a PD controller to set linear.x and angular.z, publish
    // that Twist on cmd_vel_pub_, and pop the waypoint once the robot is close enough.

    // Until the controller is written, keep the robot stopped.
    Stop();
  }

  bool have_odom_;                                   // True after the first /odom message
  Odometry odom_;                                    // Latest robot pose
  std::deque<PointStamped> waypoints_;               // Waypoints still to visit
  TimerBase::SharedPtr timer_;                       // Repeating control-loop timer
  Subscription<PointStamped>::SharedPtr waypoint_sub_;  // Receives waypoint coordinates
  Subscription<Odometry>::SharedPtr odom_sub_;       // Receives robot odometry
  Publisher<Twist>::SharedPtr cmd_vel_pub_;          // Sends velocity commands
};

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);  // Start ROS 2
  auto node = std::make_shared<WaypointNode>();
  // spin() keeps the node running so callbacks and the timer can run.
  // Press Ctrl+C to stop.
  rclcpp::spin(node);
  node->Stop();         // Stop the robot before shutting down
  rclcpp::shutdown();   // Stop ROS 2
  return 0;
}
