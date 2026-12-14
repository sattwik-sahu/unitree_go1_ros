/// @file go1_low_level_hardware.hpp
/// @brief ros2_control hardware interface for the Unitree Go1 in LOW-level mode.
//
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

#include "go1_driver/udp_config.hpp"

namespace go1_driver
{

/// ros2_control SystemInterface for the Go1 in low-level mode (see file header).
///
/// Lifecycle: on_init parses the URDF <hardware> params, on_configure opens the
/// UDP link, on_activate waits for the first LowState, read()/write() run in the
/// controller_manager loop (500 Hz by default).
class Go1LowLevelHardware : public hardware_interface::SystemInterface
{
public:
  using CallbackReturn = hardware_interface::CallbackReturn;
  using return_type = hardware_interface::return_type;

  /// Parse hardware params and check the 12 joints + their interfaces.
  CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;
  /// Cache interface handles, open the UDP socket, create the safety module.
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  /// Close the UDP socket.
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
  /// Send damping until the robot answers; fail after connect_timeout.
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  /// Leave all motors in damping.
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  /// Reset interfaces released by a stopping controller to NaN (= safe default).
  return_type perform_command_mode_switch(
    const std::vector<std::string> & start_interfaces,
    const std::vector<std::string> & stop_interfaces) override;

  /// Receive LowState, update state interfaces, latch damping if the link drops.
  return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  /// Build LowCmd from the command interfaces, apply Unitree safety, send.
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

  void fill_damping_command();      ///< kp = 0, kd = damping_kd on every joint
  void fill_joint_commands();       ///< command interfaces -> LowCmd (with fallbacks)
  void update_state_interfaces();   ///< LowState -> joint / IMU / foot state interfaces
  void send_command();              ///< push cmd_ over UDP
  bool receive_state();             ///< true if a new LowState packet arrived
  void reset_commands();            ///< all command interfaces -> NaN ("unset")
  /// Command value, or NaN if unset or the handle is momentarily locked.
  double command_or_nan(const CommandHandle & handle) const;

  // Parameters (from the <hardware> block in the URDF; robot_ip/robot_port/
  // local_port are filled in by go1_low.launch.py from params.low.yaml)
  UdpConfig udp_config_ = UdpConfig::low_level_defaults();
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
