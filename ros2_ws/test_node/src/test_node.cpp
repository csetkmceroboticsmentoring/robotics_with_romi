#include <chrono>   // seconds(1) for the publish interval
#include <memory>   // make_shared for the node object
#include <string>   // to_string for the counter text

#include "rclcpp/rclcpp.hpp"          // ROS 2 C++ client library
#include "std_msgs/msg/string.hpp"    // Standard ROS 2 string message

// Shorter names for the ROS 2 types used below.
using rclcpp::TimerBase;
using rclcpp::Publisher;
using std_msgs::msg::String;

// This node is a small ROS 2 program that sends a text message once a second.
// Other programs can listen with: ros2 topic echo /test_chatter
class TestNode : public rclcpp::Node {
public:
  TestNode()
  : Node("test_node"),  // Register this program with ROS 2 as "test_node"
    count_(0),
    // Call OnTimer() every 1 second.
    timer_(create_wall_timer(std::chrono::seconds(1), std::bind(&TestNode::OnTimer, this))),
    // Create a publisher on the topic "test_chatter".
    // 10 means ROS 2 can hold up to 10 unsent messages if a listener is slow.
    publisher_(create_publisher<String>("test_chatter", 10)) {
    RCLCPP_INFO(get_logger(), "test_node started");
  }

private:
  // Called by the timer once per second.
  void OnTimer() {
    auto message = String();
    // Example text: "hello from test_node: 0", then 1, then 2, ...
    message.data = "hello from test_node: " + std::to_string(count_++);
    publisher_->publish(message);  // Send the message to anyone listening
    RCLCPP_INFO(get_logger(), "Publishing: '%s'", message.data.c_str());
  }

  size_t count_;                         // How many messages have been sent
  TimerBase::SharedPtr timer_;           // Repeating 1-second timer
  Publisher<String>::SharedPtr publisher_;  // Sends String messages
};

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);  // Start ROS 2
  // spin() keeps the node running so the timer can keep publishing.
  // Press Ctrl+C to stop.
  rclcpp::spin(std::make_shared<TestNode>());
  rclcpp::shutdown();  // Stop ROS 2
  return 0;
}
