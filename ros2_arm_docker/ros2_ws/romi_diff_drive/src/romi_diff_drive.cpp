#include "cmd_response.h"
#include "i2c_slave.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/transform_broadcaster.h"

using rclcpp::Node;
using rclcpp::Publisher;
using rclcpp::Subscription;
using rclcpp::Time;
using rclcpp::TimerBase;

using diagnostic_msgs::msg::DiagnosticArray;
using diagnostic_msgs::msg::DiagnosticStatus;
using diagnostic_msgs::msg::KeyValue;
using geometry_msgs::msg::PoseWithCovarianceStamped;
using geometry_msgs::msg::TransformStamped;
using geometry_msgs::msg::Twist;
using nav_msgs::msg::Odometry;
using sensor_msgs::msg::JointState;
using tf2_ros::TransformBroadcaster;

namespace {
// Robot and firmware constants. These match velocity_control_i2c.
constexpr double kPi = 3.14159265358979323846;
constexpr double kWheelRadius = 0.035;          // meters
constexpr double kWheelBase = 0.14;             // meters between wheel centers
constexpr int kTicksPerRevolution = 1440;
constexpr double kFirmwareSamplePeriod = 0.025; // firmware PID loop period, seconds
constexpr int32_t kMaxTicksPerSample = 50;      // firmware clamp, about 0.305 m/s
constexpr double kMetersPerTick =
    (2.0 * kPi * kWheelRadius) / static_cast<double>(kTicksPerRevolution);
constexpr double kControlRateHz = 20.0;          // host I2C update rate
constexpr double kCmdVelTimeout = 0.5;          // stop if cmd_vel is older than this
constexpr const char* kOdomFrame = "odom";
constexpr const char* kBaseFrame = "base_link";
constexpr const char* kLeftWheelJoint = "left_wheel_joint";
constexpr const char* kRightWheelJoint = "right_wheel_joint";

// Keep yaw in [-pi, pi] so odometry heading stays bounded.
double wrapAngle(double angle) {
  while (angle > kPi) {
    angle -= 2.0 * kPi;
  }
  while (angle < -kPi) {
    angle += 2.0 * kPi;
  }
  return angle;
}

// Firmware accepts at most +/-50 encoder ticks per 25 ms sample.
int32_t clampTicks(int32_t ticks) {
  return std::max(-kMaxTicksPerSample, std::min(kMaxTicksPerSample, ticks));
}

KeyValue makeKeyValue(const std::string& key, const std::string& value) {
  KeyValue kv;
  kv.key = key;
  kv.value = value;
  return kv;
}
}  // namespace

// ROS 2 diff-drive node for the Romi.
// Subscribes to cmd_vel and initialpose, talks to the Arduino over I2C,
// and publishes odometry, TF, joint states, and diagnostics.
class RomiDiffDrive : public Node {
public:
  RomiDiffDrive()
  : Node("romi_diff_drive"),
    last_cmd_time_(now()),
    last_status_time_(now()),
    have_status_(false),
    i2c_ok_(false) {
    declareParameters();
    loadParameters();

    // Open the Pi I2C bus. The node keeps running if this fails and retries later.
    i2c_ = std::make_unique<I2cSlave>(i2c_device_, static_cast<uint8_t>(i2c_address_));
    i2c_ok_ = i2c_->open();
    if (!i2c_ok_) {
      RCLCPP_ERROR(get_logger(), "Failed to open I2C device %s at address %d",
                   i2c_device_.c_str(), i2c_address_);
    } else {
      RCLCPP_INFO(get_logger(), "Opened I2C device %s at address %d",
                  i2c_device_.c_str(), i2c_address_);
    }

    cmd_vel_sub_ = create_subscription<Twist>(
        "cmd_vel", 10, std::bind(&RomiDiffDrive::onCmdVel, this, std::placeholders::_1));
    initialpose_sub_ = create_subscription<PoseWithCovarianceStamped>(
        "initialpose", 10, std::bind(&RomiDiffDrive::onInitialPose, this, std::placeholders::_1));

    odom_pub_ = create_publisher<Odometry>("odom", 10);
    joint_pub_ = create_publisher<JointState>("joint_states", 10);
    diag_pub_ = create_publisher<DiagnosticArray>("diagnostics", 10);
    tf_broadcaster_ = std::make_unique<TransformBroadcaster>(*this);

    // Periodic loop: update velocity if needed, read status, publish robot state.
    const auto period = std::chrono::duration<double>(1.0 / kControlRateHz);
    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        std::bind(&RomiDiffDrive::onTimer, this));

    RCLCPP_INFO(get_logger(), "romi_diff_drive started");
  }

  ~RomiDiffDrive() override {
    // Leave the robot stopped when the node exits.
    if (i2c_ && i2c_->isOpen()) {
      i2c_->sendVelocityCommand(0, 0);
      i2c_->close();
    }
  }

private:
  void declareParameters() {
    declare_parameter<std::string>("i2c_device", "/dev/i2c-1");
    declare_parameter<int>("i2c_address", 20);
  }

  void loadParameters() {
    i2c_device_ = get_parameter("i2c_device").as_string();
    i2c_address_ = get_parameter("i2c_address").as_int();
  }

  // Store the latest Twist. The timer converts it to wheel ticks.
  void onCmdVel(const Twist::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    cmd_linear_ = msg->linear.x;    // m/s
    cmd_angular_ = msg->angular.z;  // rad/s
    last_cmd_time_ = now();
  }

  // Convert the ROS pose to firmware units and send the 'o' origin command.
  void onInitialPose(const PoseWithCovarianceStamped::SharedPtr msg) {
    tf2::Quaternion q;
    tf2::fromMsg(msg->pose.pose.orientation, q);
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

    // Firmware pose units are millimeters and milliradians.
    const int32_t x_mm = static_cast<int32_t>(std::lround(msg->pose.pose.position.x * 1000.0));
    const int32_t y_mm = static_cast<int32_t>(std::lround(msg->pose.pose.position.y * 1000.0));
    const int32_t yaw_mrad = static_cast<int32_t>(std::lround(yaw * 1000.0));

    std::lock_guard<std::mutex> lock(mutex_);
    if (!ensureI2cOpen()) {
      RCLCPP_ERROR(get_logger(), "Cannot set initial pose: I2C is not open");
      return;
    }
    if (!i2c_->sendOriginCommand(x_mm, y_mm, yaw_mrad)) {
      i2c_ok_ = false;
      RCLCPP_ERROR(get_logger(), "Failed to send initial pose to firmware");
      return;
    }

    // Next status sample starts a new odometry/joint integration window.
    have_status_ = false;
    RCLCPP_INFO(get_logger(), "Set origin to x=%.3f y=%.3f yaw=%.3f",
                msg->pose.pose.position.x, msg->pose.pose.position.y, yaw);
  }

  void onTimer() {
    double linear = 0.0;
    double angular = 0.0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      // If cmd_vel is stale, command zero so the robot does not keep driving.
      const double age = (now() - last_cmd_time_).seconds();
      if (age <= kCmdVelTimeout) {
        linear = cmd_linear_;
        angular = cmd_angular_;
      }
    }

    // Differential-drive inverse kinematics: body Twist to wheel speeds.
    const double left_m_s = linear - angular * (kWheelBase * 0.5);
    const double right_m_s = linear + angular * (kWheelBase * 0.5);
    // Firmware expects encoder ticks per 25 ms sample, not m/s.
    const int32_t left_ticks = clampTicks(
        static_cast<int32_t>(std::lround((left_m_s * kFirmwareSamplePeriod) / kMetersPerTick)));
    const int32_t right_ticks = clampTicks(
        static_cast<int32_t>(std::lround((right_m_s * kFirmwareSamplePeriod) / kMetersPerTick)));

    Status status{};
    bool status_ok = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (ensureI2cOpen()) {
        // Firmware holds the last 'v' command. Resend only when the ticks
        // change, a previous send failed, or I2C was just reopened.
        bool vel_ok = true;
        if (velocity_pending_ ||
            left_ticks != last_left_ticks_ ||
            right_ticks != last_right_ticks_) {
          vel_ok = i2c_->sendVelocityCommand(left_ticks, right_ticks);
          if (vel_ok) {
            last_left_ticks_ = left_ticks;
            last_right_ticks_ = right_ticks;
            velocity_pending_ = false;
          } else {
            velocity_pending_ = true;
          }
        }
        // Status poll is the firmware heartbeat and the odometry source.
        status_ok = vel_ok && i2c_->getStatus(status);
        i2c_ok_ = status_ok;
        if (!status_ok) {
          velocity_pending_ = true;
        }
      } else {
        velocity_pending_ = true;
      }
    }

    if (status_ok) {
      publishState(status, left_ticks, right_ticks);
    }
    publishDiagnostics(status_ok, status, left_ticks, right_ticks);
  }

  bool ensureI2cOpen() {
    if (i2c_ && i2c_->isOpen()) {
      return true;
    }
    i2c_ok_ = i2c_ && i2c_->open();
    if (i2c_ok_) {
      // Firmware may have stopped on the watchdog while I2C was down.
      velocity_pending_ = true;
    }
    return i2c_ok_;
  }

  // Convert firmware status into odom, TF, and joint_states.
  void publishState(const Status& status, int32_t left_ticks, int32_t right_ticks) {
    const Time stamp = now();
    // Firmware reports millimeters and milliradians.
    const double x = static_cast<double>(status.x) / 1000.0;
    const double y = static_cast<double>(status.y) / 1000.0;
    const double yaw = wrapAngle(static_cast<double>(status.yaw) / 1000.0);

    double linear = 0.0;
    double angular = 0.0;
    if (have_status_) {
      const double dt = (stamp - last_status_time_).seconds();
      if (dt > 1e-4) {
        const double dx = x - last_x_;
        const double dy = y - last_y_;
        const double dyaw = wrapAngle(yaw - last_yaw_);
        // Forward distance in the previous heading frame.
        const double ds = std::cos(last_yaw_) * dx + std::sin(last_yaw_) * dy;
        linear = ds / dt;
        angular = dyaw / dt;

        // Recover wheel travel from body motion, then convert to joint angle.
        const double left_dist = ds - dyaw * (kWheelBase * 0.5);
        const double right_dist = ds + dyaw * (kWheelBase * 0.5);
        left_wheel_pos_ += left_dist / kWheelRadius;
        right_wheel_pos_ += right_dist / kWheelRadius;
        left_wheel_vel_ = left_dist / (dt * kWheelRadius);
        right_wheel_vel_ = right_dist / (dt * kWheelRadius);
      }
    } else {
      // First sample has no previous pose, so report commanded wheel speed.
      left_wheel_vel_ = (static_cast<double>(left_ticks) * kMetersPerTick / kFirmwareSamplePeriod) / kWheelRadius;
      right_wheel_vel_ = (static_cast<double>(right_ticks) * kMetersPerTick / kFirmwareSamplePeriod) / kWheelRadius;
    }

    last_x_ = x;
    last_y_ = y;
    last_yaw_ = yaw;
    last_status_time_ = stamp;
    have_status_ = true;
    last_battery_mv_ = status.battery_mv;

    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);

    Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = kOdomFrame;
    odom.child_frame_id = kBaseFrame;
    odom.pose.pose.position.x = x;
    odom.pose.pose.position.y = y;
    odom.pose.pose.orientation = tf2::toMsg(q);
    odom.twist.twist.linear.x = linear;
    odom.twist.twist.angular.z = angular;
    odom.pose.covariance[0] = 0.01;
    odom.pose.covariance[7] = 0.01;
    odom.pose.covariance[35] = 0.02;
    odom.twist.covariance[0] = 0.02;
    odom.twist.covariance[35] = 0.04;
    odom_pub_->publish(odom);

    TransformStamped tf;
    tf.header = odom.header;
    tf.child_frame_id = kBaseFrame;
    tf.transform.translation.x = x;
    tf.transform.translation.y = y;
    tf.transform.rotation = odom.pose.pose.orientation;
    tf_broadcaster_->sendTransform(tf);

    JointState joints;
    joints.header.stamp = stamp;
    joints.name = {kLeftWheelJoint, kRightWheelJoint};
    joints.position = {left_wheel_pos_, right_wheel_pos_};
    joints.velocity = {left_wheel_vel_, right_wheel_vel_};
    joint_pub_->publish(joints);
  }

  void publishDiagnostics(bool status_ok, const Status& status, int32_t left_ticks, int32_t right_ticks) {
    DiagnosticArray array;
    array.header.stamp = now();

    DiagnosticStatus i2c_status;
    i2c_status.name = "romi_diff_drive: I2C";
    i2c_status.hardware_id = i2c_device_;
    if (status_ok) {
      i2c_status.level = DiagnosticStatus::OK;
      i2c_status.message = "Firmware status OK";
    } else {
      i2c_status.level = DiagnosticStatus::ERROR;
      i2c_status.message = "I2C communication failed";
    }
    // These ticks are the current wheel commands, not measured encoder deltas.
    i2c_status.values = {
      makeKeyValue("left_ticks", std::to_string(left_ticks)),
      makeKeyValue("right_ticks", std::to_string(right_ticks)),
    };
    array.status.push_back(i2c_status);

    DiagnosticStatus battery;
    battery.name = "romi_diff_drive: Battery";
    battery.hardware_id = "romi_battery";
    const uint16_t battery_mv = status_ok ? status.battery_mv : last_battery_mv_;
    battery.values = {makeKeyValue("voltage_mv", std::to_string(battery_mv))};
    if (!status_ok && battery_mv == 0) {
      battery.level = DiagnosticStatus::STALE;
      battery.message = "Battery voltage unavailable";
    } else if (battery_mv < 6000) {
      battery.level = DiagnosticStatus::ERROR;
      battery.message = "Battery voltage low";
    } else if (battery_mv < 7000) {
      battery.level = DiagnosticStatus::WARN;
      battery.message = "Battery voltage getting low";
    } else {
      battery.level = DiagnosticStatus::OK;
      battery.message = "Battery voltage OK";
    }
    array.status.push_back(battery);

    diag_pub_->publish(array);
  }

  std::mutex mutex_;  // Protects cmd_vel state and I2C access
  std::unique_ptr<I2cSlave> i2c_;

  Subscription<Twist>::SharedPtr cmd_vel_sub_;
  Subscription<PoseWithCovarianceStamped>::SharedPtr initialpose_sub_;
  Publisher<Odometry>::SharedPtr odom_pub_;
  Publisher<JointState>::SharedPtr joint_pub_;
  Publisher<DiagnosticArray>::SharedPtr diag_pub_;
  std::unique_ptr<TransformBroadcaster> tf_broadcaster_;
  TimerBase::SharedPtr timer_;

  std::string i2c_device_;
  int i2c_address_{20};

  double cmd_linear_{0.0};
  double cmd_angular_{0.0};
  Time last_cmd_time_;
  Time last_status_time_;

  bool have_status_;
  bool i2c_ok_;
  bool velocity_pending_{true};  // Send 'v' on the first cycle and after I2C errors
  int32_t last_left_ticks_{0};
  int32_t last_right_ticks_{0};
  double last_x_{0.0};
  double last_y_{0.0};
  double last_yaw_{0.0};
  double left_wheel_pos_{0.0};   // radians
  double right_wheel_pos_{0.0};  // radians
  double left_wheel_vel_{0.0};   // rad/s
  double right_wheel_vel_{0.0};  // rad/s
  uint16_t last_battery_mv_{0};
};

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RomiDiffDrive>());
  rclcpp::shutdown();
  return 0;
}
