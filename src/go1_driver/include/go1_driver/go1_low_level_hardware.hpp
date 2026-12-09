// ros2_control hardware interface for the Unitree Go1 in LOW-level mode.
//
// Every joint accepts the Unitree hybrid command
//     tau = kp * (q_des - q) + kd * (dq_des - dq) + tau_ff
// through the command interfaces  position, velocity, effort, kp, kd.
//
// A command interface that no controller has claimed holds NaN ("unset") and
// falls back to a safe default:
//   * no position/velocity command  -> damping  (kp = 0, kd = damping_kd)
//   * position/velocity, no kp/kd   -> default position_kp / position_kd
//   * no effort command             -> 0 feed-forward torque
// When a controller releases an interface it is reset to NaN, so the joint
// falls back to damping instead of holding a stale target.
//
// Safety: activation fails unless the robot is streaming LowState, Unitree's
// PositionLimit + PowerProtect run every cycle, and a lost link or a power
// violation latches damping until the hardware is deactivated + re-activated.

#ifndef GO1_DRIVER__GO1_LOW_LEVEL_HARDWARE_HPP_
#define GO1_DRIVER__GO1_LOW_LEVEL_HARDWARE_HPP_

#include <array>
#include <chrono>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include <hardware_interface/handle.hpp>
#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <rclcpp_lifecycle/state.hpp>
#include <unitree_legged_sdk/safety.h>
#include <unitree_legged_sdk/udp.h>

namespace go1_driver
{

class Go1LowLevelHardware : public hardware_interface::SystemInterface
{
public:
  using CallbackReturn = hardware_interface::CallbackReturn;
  using return_type = hardware_interface::return_type;

  CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  return_type perform_command_mode_switch(
    const std::vector<std::string> & start_interfaces,
    const std::vector<std::string> & stop_interfaces) override;

  return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  using StateHandle = hardware_interface::StateInterface::SharedPtr;
  using CommandHandle = hardware_interface::CommandInterface::SharedPtr;
  using Clock = std::chrono::steady_clock;

  struct Joint
  {
    std::string name;
    int motor = -1;  // Unitree motor index (FR_0 .. RL_2)
    StateHandle position, velocity, effort;
    CommandHandle cmd_position, cmd_velocity, cmd_effort, cmd_kp, cmd_kd;
  };

  void fill_damping_command();
  void fill_joint_commands();
  void update_state_interfaces();
  void send_command();
  bool receive_state();  // true if a new LowState packet arrived
  void reset_commands();
  double command_or_nan(const CommandHandle & handle) const;

  // Parameters (from the <hardware> block in the URDF)
  std::string robot_ip_;
  int robot_port_ = 8007;
  int local_port_ = 8090;
  int power_protect_level_ = 1;
  double position_kp_ = 80.0;
  double position_kd_ = 3.0;
  double damping_kd_ = 1.0;
  double kp_max_ = 200.0;
  double kd_max_ = 10.0;
  double effort_max_ = 20.0;
  double connect_timeout_ = 2.0;
  double state_timeout_ = 0.1;
  std::string imu_sensor_;

  // Interfaces
  std::vector<Joint> joints_;
  std::unordered_map<std::string, CommandHandle> commands_by_name_;
  std::array<StateHandle, 4> imu_orientation_{};       // x, y, z, w
  std::array<StateHandle, 3> imu_angular_velocity_{};
  std::array<StateHandle, 3> imu_linear_acceleration_{};
  std::array<StateHandle, 4> foot_force_{};            // FR, FL, RR, RL (raw sensor units)

  // Unitree SDK
  std::unique_ptr<UNITREE_LEGGED_SDK::UDP> udp_;
  std::unique_ptr<UNITREE_LEGGED_SDK::Safety> safety_;
  UNITREE_LEGGED_SDK::LowCmd cmd_{};
  UNITREE_LEGGED_SDK::LowState state_{};

  // Link monitoring / fault latch
  uint32_t last_tick_ = 0;
  Clock::time_point last_state_time_;
  bool fault_ = false;
};

}  // namespace go1_driver

#endif  // GO1_DRIVER__GO1_LOW_LEVEL_HARDWARE_HPP_
