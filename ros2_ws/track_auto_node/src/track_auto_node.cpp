#include <chrono>   // duration for the control-loop interval
#include <memory>   // make_shared for the node object

#include "geometry_msgs/msg/twist.hpp"  // Velocity command sent to the robot
#include "nav_msgs/msg/odometry.hpp"    // Current robot pose
#include "rclcpp/rclcpp.hpp"            // ROS 2 C++ client library
#include "sensor_msgs/msg/image.hpp"    // Camera image from the robot

// Shorter names for the ROS 2 types used below.
using geometry_msgs::msg::Twist;
using nav_msgs::msg::Odometry;
using rclcpp::Publisher;
using rclcpp::Subscription;
using rclcpp::TimerBase;
using sensor_msgs::msg::Image;

namespace {
constexpr double kControlRateHz = 10.0;  // Run the control loop 10 times per second
}  // namespace

// Skeleton for Challenge 1: follow the elliptical track with the camera.
// Students subscribe to the camera and odometry, then fill in the vision
// controller that publishes /model/romi/cmd_vel.
//
// Topics:
//   subscribe  /model/romi/camera     sensor_msgs/msg/Image
//   subscribe  /model/romi/odometry   nav_msgs/msg/Odometry
//   publish    /model/romi/cmd_vel    geometry_msgs/msg/Twist
//
// Launch the world first:
//   ros2 launch romi_control_elliptical_track.launch.py
class TrackAutoNode : public rclcpp::Node {
public:
  TrackAutoNode()
  : Node("track_auto_node"),  // Register this program with ROS 2 as "track_auto_node"
    have_image_(false),
    have_odom_(false),
    image_count_(0) {
    // The front camera publishes 820x616 images. Vision control starts here.
    image_sub_ = create_subscription<Image>(
        "/model/romi/camera", 10,
        std::bind(&TrackAutoNode::OnImage, this, std::placeholders::_1));

    // Odometry is available if the controller also needs pose or speed.
    odom_sub_ = create_subscription<Odometry>(
        "/model/romi/odometry", 10,
        std::bind(&TrackAutoNode::OnOdom, this, std::placeholders::_1));

    // 10 means ROS 2 can hold up to 10 unsent messages if a listener is slow.
    cmd_vel_pub_ = create_publisher<Twist>("/model/romi/cmd_vel", 10);

    const auto period = std::chrono::duration<double>(1.0 / kControlRateHz);
    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        std::bind(&TrackAutoNode::OnTimer, this));

    RCLCPP_INFO(
        get_logger(),
        "track_auto_node started. Waiting for /model/romi/camera and /model/romi/odometry.");
  }

  // Send a zero velocity so the robot stops when this node exits.
  void Stop() {
    Twist stop;  // Default Twist values are all zero
    cmd_vel_pub_->publish(stop);
  }

private:
  // Called whenever a new camera image arrives.
  void OnImage(const Image::SharedPtr msg) {
    image_ = *msg;
    have_image_ = true;
    ++image_count_;

    RCLCPP_INFO(
        get_logger(),
        "Image %zu: %ux%u, encoding=%s, step=%u, stamp=%d.%09u",
        image_count_,
        msg->width,
        msg->height,
        msg->encoding.c_str(),
        msg->step,
        msg->header.stamp.sec,
        msg->header.stamp.nanosec);
  }

  // Called whenever a new odometry sample arrives.
  void OnOdom(const Odometry::SharedPtr msg) {
    odom_ = *msg;
    have_odom_ = true;
  }

  // Called by the timer. Students implement the vision controller here.
  void OnTimer() {
    // Hold still until the first camera image arrives.
    if (!have_image_) {
      Stop();
      return;
    }

    // TODO(students): Use image_ to find the track and compute a Twist.
    // Set linear.x and angular.z, then publish that command on cmd_vel_pub_.
    // odom_ is available if the controller also uses pose or speed.

    // Until the controller is written, keep the robot stopped.
    Stop();
  }

  bool have_image_;                              // True after the first camera image
  bool have_odom_;                               // True after the first odometry sample
  std::size_t image_count_;                      // Number of images received so far
  Image image_;                                  // Latest camera image
  Odometry odom_;                                // Latest robot pose
  TimerBase::SharedPtr timer_;                   // Repeating control-loop timer
  Subscription<Image>::SharedPtr image_sub_;     // Receives camera images
  Subscription<Odometry>::SharedPtr odom_sub_;   // Receives robot odometry
  Publisher<Twist>::SharedPtr cmd_vel_pub_;      // Sends velocity commands
};

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);  // Start ROS 2
  auto node = std::make_shared<TrackAutoNode>();
  // spin() keeps the node running so callbacks and the timer can run.
  // Press Ctrl+C to stop.
  rclcpp::spin(node);
  node->Stop();         // Stop the robot before shutting down
  rclcpp::shutdown();   // Stop ROS 2
  return 0;
}
