#include <algorithm>
#include <chrono>
#include <string>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <unitree_legged_sdk/udp.h>

namespace ul = UNITREE_LEGGED_SDK;
using namespace std::chrono_literals;

namespace {
// Order matches the SDK's motorState indices (quadruped.h: FR_0..RL_2),
// names match the Go1 URDF so robot_state_publisher can use them.
const std::vector<std::string> kJointNames = {
    "FR_hip_joint",   "FR_thigh_joint", "FR_calf_joint",  "FL_hip_joint",
    "FL_thigh_joint", "FL_calf_joint",  "RR_hip_joint",   "RR_thigh_joint",
    "RR_calf_joint",  "RL_hip_joint",   "RL_thigh_joint", "RL_calf_joint",
};

// SDK quaternion is (w, x, y, z); ROS is (x, y, z, w) by field name.
geometry_msgs::msg::Quaternion to_ros(const std::array<float, 4> &q) {
  geometry_msgs::msg::Quaternion out;
  out.w = q[0];
  out.x = q[1];
  out.y = q[2];
  out.z = q[3];
  return out;
}
} // namespace

class HighLevelNode : public rclcpp::Node {
public:
  HighLevelNode()
      : Node("go1_high_level"),
        udp_(ul::HIGHLEVEL, kLocalPort, kRobotIp, kRobotPort) {
    // Command limits / safety
    max_vx_ = declare_parameter("max_vx", 0.4);
    max_vy_ = declare_parameter("max_vy", 0.2);
    max_wz_ = declare_parameter("max_wz", 1.0);
    cmd_timeout_ = declare_parameter("cmd_vel_timeout", 0.25);
    state_timeout_ = declare_parameter("state_timeout", 0.5);
    low_battery_ = declare_parameter("low_battery_warn_percent", 25);

    // Frames / state publishing
    odom_frame_ = declare_parameter("odom_frame", std::string("odom"));
    base_frame_ = declare_parameter("base_frame", std::string("base_link"));
    imu_frame_ = declare_parameter("imu_frame", std::string("imu_link"));
    publish_tf_ = declare_parameter("publish_tf", true);
    const double state_rate = declare_parameter("state_publish_rate", 50.0);

    udp_.InitCmdData(cmd_);

    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", 10, [this](const geometry_msgs::msg::Twist &msg) {
          last_twist_ = msg;
          last_twist_time_ = now();
          have_twist_ = true;
        });

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 10);
    imu_pub_ =
        create_publisher<sensor_msgs::msg::Imu>("imu", rclcpp::SensorDataQoS());
    joint_pub_ =
        create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
    battery_pub_ =
        create_publisher<sensor_msgs::msg::BatteryState>("battery", 10);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    control_timer_ =
        create_wall_timer(2ms, [this] { control_step(); }); // 500 Hz
    state_timer_ =
        create_wall_timer(std::chrono::duration<double>(1.0 / state_rate),
                          [this] { publish_state(); });

    RCLCPP_INFO(get_logger(), "Go1 high-level driver -> %s:%u", kRobotIp,
                kRobotPort);
  }

private:
  // ---------------- 500 Hz: talk to the robot ----------------
  void control_step() {
    if (udp_.Recv() > 0) {
      udp_.GetRecv(state_);
      state_stamp_ = now();
      have_state_ = true;
    }

    const bool fresh =
        have_twist_ && (now() - last_twist_time_).seconds() < cmd_timeout_;

    cmd_.mode = fresh ? 2 : 0;     // 2 = walk, 0 = idle / stand
    cmd_.gaitType = fresh ? 1 : 0; // 1 = trot
    cmd_.speedLevel = 0;
    cmd_.footRaiseHeight = 0.0f;
    cmd_.bodyHeight = 0.0f;
    cmd_.euler[0] = cmd_.euler[1] = cmd_.euler[2] = 0.0f;
    cmd_.velocity[0] = fresh ? clampf(last_twist_.linear.x, max_vx_) : 0.0f;
    cmd_.velocity[1] = fresh ? clampf(last_twist_.linear.y, max_vy_) : 0.0f;
    cmd_.yawSpeed = fresh ? clampf(last_twist_.angular.z, max_wz_) : 0.0f;

    udp_.SetSend(cmd_);
    udp_.Send();
  }

  // ---------------- 50 Hz: publish what the robot told us ----------------
  void publish_state() {
    if (!have_state_) {
      RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "No state received from the robot yet - is it connected?");
      return;
    }
    if ((now() - state_stamp_).seconds() > state_timeout_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "Robot state is stale (no packets for > %.2f s)",
                           state_timeout_);
      return;
    }

    publish_odometry();
    publish_imu();
    publish_joint_states();
    publish_battery();
  }

  void publish_odometry() {
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = state_stamp_;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;

    // Pose: robot's own odometry (world frame, drifts) + IMU attitude
    odom.pose.pose.position.x = state_.position[0];
    odom.pose.pose.position.y = state_.position[1];
    odom.pose.pose.position.z = state_.position[2];
    odom.pose.pose.orientation = to_ros(state_.imu.quaternion);

    // Twist: body frame, which is what Odometry.twist expects (child_frame_id)
    odom.twist.twist.linear.x = state_.velocity[0];
    odom.twist.twist.linear.y = state_.velocity[1];
    odom.twist.twist.angular.z = state_.yawSpeed;

    odom_pub_->publish(odom);

    if (publish_tf_) {
      geometry_msgs::msg::TransformStamped tf;
      tf.header = odom.header;
      tf.child_frame_id = base_frame_;
      tf.transform.translation.x = odom.pose.pose.position.x;
      tf.transform.translation.y = odom.pose.pose.position.y;
      tf.transform.translation.z = odom.pose.pose.position.z;
      tf.transform.rotation = odom.pose.pose.orientation;
      tf_broadcaster_->sendTransform(tf);
    }
  }

  void publish_imu() {
    sensor_msgs::msg::Imu imu;
    imu.header.stamp = state_stamp_;
    imu.header.frame_id = imu_frame_;
    imu.orientation = to_ros(state_.imu.quaternion);
    imu.angular_velocity.x = state_.imu.gyroscope[0];
    imu.angular_velocity.y = state_.imu.gyroscope[1];
    imu.angular_velocity.z = state_.imu.gyroscope[2];
    imu.linear_acceleration.x = state_.imu.accelerometer[0];
    imu.linear_acceleration.y = state_.imu.accelerometer[1];
    imu.linear_acceleration.z = state_.imu.accelerometer[2];
    // Covariances left at 0 = "unknown" (REP 145). Fill in once characterised.
    imu_pub_->publish(imu);
  }

  void publish_joint_states() {
    sensor_msgs::msg::JointState js;
    js.header.stamp = state_stamp_;
    js.name = kJointNames;
    js.position.resize(kJointNames.size());
    js.velocity.resize(kJointNames.size());
    js.effort.resize(kJointNames.size());
    for (size_t i = 0; i < kJointNames.size();
         ++i) { // motorState has 20, legs are 0..11
      js.position[i] = state_.motorState[i].q;
      js.velocity[i] = state_.motorState[i].dq;
      js.effort[i] = state_.motorState[i].tauEst;
    }
    joint_pub_->publish(js);
  }

  void publish_battery() {
    using BS = sensor_msgs::msg::BatteryState;
    const auto &bms = state_.bms;

    BS bat;
    bat.header.stamp = state_stamp_;
    bat.present = true;
    bat.power_supply_technology = BS::POWER_SUPPLY_TECHNOLOGY_LION;
    bat.percentage = bms.SOC / 100.0f;   // ROS wants 0..1
    bat.current = bms.current / 1000.0f; // mA -> A (verify sign on the robot)
    bat.temperature = bms.BQ_NTC[0];     // degree celsius

    float total = 0.0f;
    for (auto mv : bms.cell_vol) {
      if (mv > 0) { // unused cell slots read 0
        bat.cell_voltage.push_back(mv / 1000.0f);
        total += mv / 1000.0f;
      }
    }
    bat.voltage = total;

    switch (bms.bms_status) { // codes from comm.h
    case 0x01:
      bat.power_supply_status = BS::POWER_SUPPLY_STATUS_DISCHARGING;
      break;
    case 0x02:
    case 0x03:
      bat.power_supply_status = BS::POWER_SUPPLY_STATUS_CHARGING;
      break;
    default:
      bat.power_supply_status = BS::POWER_SUPPLY_STATUS_UNKNOWN;
      break;
    }
    battery_pub_->publish(bat);

    if (bms.SOC < low_battery_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 30000,
                           "Battery low: %u%%", static_cast<unsigned>(bms.SOC));
    }
  }

  static float clampf(double v, double limit) {
    return static_cast<float>(std::clamp(v, -limit, limit));
  }

  // Fixed by Unitree for high-level mode over Ethernet
  static constexpr uint16_t kLocalPort = 8090;
  static constexpr const char *kRobotIp = "192.168.123.161";
  static constexpr uint16_t kRobotPort = 8082;

  ul::UDP udp_;
  ul::HighCmd cmd_{};
  ul::HighState state_{};
  rclcpp::Time state_stamp_;
  bool have_state_ = false;

  double max_vx_, max_vy_, max_wz_, cmd_timeout_, state_timeout_;
  int64_t low_battery_;
  std::string odom_frame_, base_frame_, imu_frame_;
  bool publish_tf_;

  geometry_msgs::msg::Twist last_twist_;
  rclcpp::Time last_twist_time_;
  bool have_twist_ = false;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr control_timer_, state_timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<HighLevelNode>());
  rclcpp::shutdown();
  return 0;
}
