#include <chrono>   // duration for the 5 Hz publish interval
#include <memory>   // make_shared for the node object

#include "geometry_msgs/msg/twist.hpp"  // Velocity command: linear and angular speed
#include "rclcpp/rclcpp.hpp"            // ROS 2 C++ client library

// Shorter names for the ROS 2 types used below.
using geometry_msgs::msg::Twist;
using rclcpp::Publisher;
using rclcpp::TimerBase;

namespace {
constexpr double kPublishRateHz = 5.0;   // Send a command 5 times per second
constexpr double kLinearSpeed = 0.10;    // Forward speed in m/s
constexpr double kAngularSpeed = 0.40;   // Turn rate in rad/s
// Circle radius = linear speed / angular speed = 0.10 / 0.40 = 0.25 m
}  // namespace

// This node drives a differential-drive robot in a circle.
// A constant forward speed plus a constant turn rate produces a circular path.
// Other programs can listen with: ros2 topic echo /cmd_vel
class CircleNode : public rclcpp::Node {
public:
  CircleNode()
  : Node("circle_node") {  // Register this program with ROS 2 as "circle_node"
    // Create a publisher on /cmd_vel.
    // 10 means ROS 2 can hold up to 10 unsent messages if a listener is slow.
    publisher_ = create_publisher<Twist>("/cmd_vel", 10);

    // Convert 5 Hz into a timer period of 0.2 seconds.
    const auto period = std::chrono::duration<double>(1.0 / kPublishRateHz);
    // Call OnTimer() every 0.2 seconds.
    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        std::bind(&CircleNode::OnTimer, this));

    RCLCPP_INFO(
        get_logger(),
        "circle_node publishing /cmd_vel at %.1f Hz, linear %.2f m/s, angular %.2f rad/s",
        kPublishRateHz, kLinearSpeed, kAngularSpeed);
  }

  // Send a zero velocity so the robot stops when this node exits.
  void Stop() {
    Twist stop;  // Default Twist values are all zero
    publisher_->publish(stop);
  }

private:
  // Called by the timer 5 times per second.
  void OnTimer() {
    Twist cmd;
    cmd.linear.x = kLinearSpeed;    // Drive forward
    cmd.angular.z = kAngularSpeed;  // Turn left at a constant rate
    publisher_->publish(cmd);       // Send the command to anyone listening
  }

  TimerBase::SharedPtr timer_;            // Repeating 5 Hz timer
  Publisher<Twist>::SharedPtr publisher_; // Sends Twist messages on /cmd_vel
};

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);  // Start ROS 2
  auto node = std::make_shared<CircleNode>();
  // spin() keeps the node running so the timer can keep publishing.
  // Press Ctrl+C to stop.
  rclcpp::spin(node);
  node->Stop();         // Stop the robot before shutting down
  rclcpp::shutdown();   // Stop ROS 2
  return 0;
}
