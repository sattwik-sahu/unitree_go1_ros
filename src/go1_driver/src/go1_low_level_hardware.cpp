#include "go1_driver/go1_low_level_hardware.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <thread>

#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>

namespace ul = UNITREE_LEGGED_SDK;

namespace go1_driver
{
namespace
{
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr uint8_t kServoMode = 0x0A;  // Unitree motor mode: servo (FOC)

// URDF joint name -> Unitree motor index (quadruped.h: FR_0 .. RL_2)
const std::unordered_map<std::string, int> kMotorIndex = {
  {"FR_hip_joint", ul::FR_0}, {"FR_thigh_joint", ul::FR_1}, {"FR_calf_joint", ul::FR_2},
  {"FL_hip_joint", ul::FL_0}, {"FL_thigh_joint", ul::FL_1}, {"FL_calf_joint", ul::FL_2},
  {"RR_hip_joint", ul::RR_0}, {"RR_thigh_joint", ul::RR_1}, {"RR_calf_joint", ul::RR_2},
  {"RL_hip_joint", ul::RL_0}, {"RL_thigh_joint", ul::RL_1}, {"RL_calf_joint", ul::RL_2},
};

// Foot sensor name -> index in LowState::footForce (leg order FR, FL, RR, RL)
const std::unordered_map<std::string, int> kFootIndex = {
  {"FR_foot", ul::FR_}, {"FL_foot", ul::FL_}, {"RR_foot", ul::RR_}, {"RL_foot", ul::RL_},
};

const std::vector<std::string> kStateInterfaces = {"position", "velocity", "effort"};
const std::vector<std::string> kCommandInterfaces = {"position", "velocity", "effort", "kp", "kd"};

bool has_interface(
  const std::vector<hardware_interface::InterfaceInfo> & interfaces, const std::string & name)
{
  return std::any_of(
    interfaces.begin(), interfaces.end(), [&](const auto & i) { return i.name == name; });
}

float clampf(double value, double lo, double hi)
{
  return static_cast<float>(std::clamp(value, lo, hi));
}
}  // namespace

// ---------------------------------------------------------------------------
// Lifecycle
// ---------------------------------------------------------------------------

Go1LowLevelHardware::CallbackReturn Go1LowLevelHardware::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  const auto & hw = info_.hardware_parameters;
  auto param = [&hw](const std::string & key, const std::string & fallback) {
    const auto it = hw.find(key);
    return it == hw.end() ? fallback : it->second;
  };

  try {
    const auto d = UdpConfig::low_level_defaults();
    udp_config_.robot_ip = param("robot_ip", d.robot_ip);
    udp_config_.robot_port =
      static_cast<uint16_t>(std::stoi(param("robot_port", std::to_string(d.robot_port))));
    udp_config_.local_port =
      static_cast<uint16_t>(std::stoi(param("local_port", std::to_string(d.local_port))));
    power_protect_level_ = std::clamp(std::stoi(param("power_protect_level", "1")), 1, 10);
    position_kp_ = std::stod(param("position_kp", "80.0"));
    position_kd_ = std::stod(param("position_kd", "3.0"));
    damping_kd_ = std::stod(param("damping_kd", "1.0"));
    kp_max_ = std::stod(param("kp_max", "200.0"));
    kd_max_ = std::stod(param("kd_max", "10.0"));
    effort_max_ = std::stod(param("effort_max", "20.0"));
    connect_timeout_ = std::stod(param("connect_timeout", "2.0"));
    state_timeout_ = std::stod(param("state_timeout", "0.1"));
    imu_sensor_ = param("imu_sensor", "imu_sensor");
  } catch (const std::exception & e) {
    RCLCPP_FATAL(get_logger(), "Invalid hardware parameter: %s", e.what());
    return CallbackReturn::ERROR;
  }

  if (info_.joints.size() != kMotorIndex.size()) {
    RCLCPP_FATAL(
      get_logger(), "Expected %zu joints in <ros2_control>, got %zu.", kMotorIndex.size(),
      info_.joints.size());
    return CallbackReturn::ERROR;
  }

  joints_.clear();
  for (const auto & j : info_.joints) {
    const auto it = kMotorIndex.find(j.name);
    if (it == kMotorIndex.end()) {
      RCLCPP_FATAL(get_logger(), "Unknown joint '%s' (expected Go1 URDF names).", j.name.c_str());
      return CallbackReturn::ERROR;
    }
    for (const auto & s : kStateInterfaces) {
      if (!has_interface(j.state_interfaces, s)) {
        RCLCPP_FATAL(get_logger(), "Joint '%s' is missing state interface '%s'.",
          j.name.c_str(), s.c_str());
        return CallbackReturn::ERROR;
      }
    }
    for (const auto & c : kCommandInterfaces) {
      if (!has_interface(j.command_interfaces, c)) {
        RCLCPP_FATAL(get_logger(), "Joint '%s' is missing command interface '%s'.",
          j.name.c_str(), c.c_str());
        return CallbackReturn::ERROR;
      }
    }
    Joint joint;
    joint.name = j.name;
    joint.motor = it->second;
    joints_.push_back(joint);
  }

  return CallbackReturn::SUCCESS;
}

Go1LowLevelHardware::CallbackReturn Go1LowLevelHardware::on_configure(
  const rclcpp_lifecycle::State &)
{
  // Cache interface handles once; read()/write() then avoid string lookups.
  commands_by_name_.clear();
  for (auto & j : joints_) {
    j.position = get_state_interface_handle(j.name + "/position");
    j.velocity = get_state_interface_handle(j.name + "/velocity");
    j.effort = get_state_interface_handle(j.name + "/effort");
    j.cmd_position = get_command_interface_handle(j.name + "/position");
    j.cmd_velocity = get_command_interface_handle(j.name + "/velocity");
    j.cmd_effort = get_command_interface_handle(j.name + "/effort");
    j.cmd_kp = get_command_interface_handle(j.name + "/kp");
    j.cmd_kd = get_command_interface_handle(j.name + "/kd");
    for (const auto & h : {j.cmd_position, j.cmd_velocity, j.cmd_effort, j.cmd_kp, j.cmd_kd}) {
      commands_by_name_[h->get_name()] = h;
    }
  }

  imu_orientation_ = {};
  imu_angular_velocity_ = {};
  imu_linear_acceleration_ = {};
  foot_force_ = {};
  for (const auto & s : info_.sensors) {
    if (s.name == imu_sensor_) {
      const char * axes = "xyzw";
      for (int i = 0; i < 4; ++i) {
        imu_orientation_[i] =
          get_state_interface_handle(s.name + "/orientation." + std::string(1, axes[i]));
      }
      for (int i = 0; i < 3; ++i) {
        const std::string a(1, axes[i]);
        imu_angular_velocity_[i] = get_state_interface_handle(s.name + "/angular_velocity." + a);
        imu_linear_acceleration_[i] =
          get_state_interface_handle(s.name + "/linear_acceleration." + a);
      }
    } else if (const auto it = kFootIndex.find(s.name); it != kFootIndex.end()) {
      foot_force_[it->second] = get_state_interface_handle(s.name + "/force.z");
    }
  }

  udp_ = std::make_unique<ul::UDP>(
    ul::LOWLEVEL, udp_config_.local_port, udp_config_.robot_ip.c_str(), udp_config_.robot_port);
  safety_ = std::make_unique<ul::Safety>(ul::LeggedType::Go1);
  udp_->InitCmdData(cmd_);
  reset_commands();

  RCLCPP_INFO(get_logger(), "Configured: LOW-level UDP %u -> %s:%u", udp_config_.local_port,
    udp_config_.robot_ip.c_str(), udp_config_.robot_port);
  return CallbackReturn::SUCCESS;
}

Go1LowLevelHardware::CallbackReturn Go1LowLevelHardware::on_cleanup(
  const rclcpp_lifecycle::State &)
{
  udp_.reset();
  safety_.reset();
  return CallbackReturn::SUCCESS;
}

Go1LowLevelHardware::CallbackReturn Go1LowLevelHardware::on_activate(
  const rclcpp_lifecycle::State &)
{
  // The robot answers command packets, so keep sending (safe) damping commands
  // until the first LowState arrives. Never activate on top of stale/zero state:
  // controllers would latch "current position = 0" and jump the legs there.
  last_tick_ = 0;
  bool connected = false;
  const auto deadline = Clock::now() + std::chrono::duration<double>(connect_timeout_);
  while (Clock::now() < deadline) {
    fill_damping_command();
    send_command();
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    if (receive_state()) {
      connected = true;
      break;
    }
  }

  if (!connected) {
    RCLCPP_ERROR(
      get_logger(),
      "No LowState from %s:%u within %.1f s. Is the robot in LOW-level mode "
      "(remote: L2+A, L2+B, L1+L2+START) and is this machine on 192.168.123.x?",
      udp_config_.robot_ip.c_str(), udp_config_.robot_port, connect_timeout_);
    return CallbackReturn::ERROR;
  }

  fault_ = false;
  reset_commands();
  update_state_interfaces();
  RCLCPP_INFO(get_logger(), "Connected to the Go1. Joints are in damping until a controller "
    "claims them.");
  return CallbackReturn::SUCCESS;
}

Go1LowLevelHardware::CallbackReturn Go1LowLevelHardware::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  // Leave the motors in damping, never in a stiff hold.
  for (int i = 0; i < 25; ++i) {
    fill_damping_command();
    send_command();
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  reset_commands();
  return CallbackReturn::SUCCESS;
}

Go1LowLevelHardware::return_type Go1LowLevelHardware::perform_command_mode_switch(
  const std::vector<std::string> &, const std::vector<std::string> & stop_interfaces)
{
  // Released interfaces go back to "unset", i.e. the safe defaults.
  for (const auto & name : stop_interfaces) {
    const auto it = commands_by_name_.find(name);
    if (it != commands_by_name_.end()) {
      std::ignore = set_command(it->second, kNaN, true);
    }
  }
  return return_type::OK;
}

// ---------------------------------------------------------------------------
// Control loop
// ---------------------------------------------------------------------------

Go1LowLevelHardware::return_type Go1LowLevelHardware::read(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  const bool fresh = receive_state();
  if (!fresh && !fault_) {
    const double silent = std::chrono::duration<double>(Clock::now() - last_state_time_).count();
    if (silent > state_timeout_) {
      fault_ = true;
      RCLCPP_ERROR(get_logger(),
        "No LowState for %.3f s - switching to damping. Deactivate + activate the hardware "
        "to recover once the link is back.", silent);
    }
  }
  update_state_interfaces();
  return return_type::OK;
}

Go1LowLevelHardware::return_type Go1LowLevelHardware::write(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  if (fault_) {
    fill_damping_command();
  } else {
    fill_joint_commands();
    safety_->PositionLimit(cmd_);
    if (safety_->PowerProtect(cmd_, state_, power_protect_level_) < 0) {
      fault_ = true;
      RCLCPP_ERROR(get_logger(),
        "Unitree PowerProtect tripped (level %d) - switching to damping. Deactivate + activate "
        "the hardware to recover.", power_protect_level_);
      fill_damping_command();
    }
  }
  send_command();
  return return_type::OK;
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

bool Go1LowLevelHardware::receive_state()
{
  udp_->Recv();
  udp_->GetRecv(state_);
  // `tick` is the motion controller's millisecond clock: it changes with every
  // packet, so it tells "new data" apart from the last buffer being re-read.
  if (state_.tick != last_tick_ && state_.tick != 0) {
    last_tick_ = state_.tick;
    last_state_time_ = Clock::now();
    return true;
  }
  return false;
}

void Go1LowLevelHardware::update_state_interfaces()
{
  for (const auto & j : joints_) {
    const auto & m = state_.motorState[j.motor];
    std::ignore = set_state(j.position, static_cast<double>(m.q), false);
    std::ignore = set_state(j.velocity, static_cast<double>(m.dq), false);
    std::ignore = set_state(j.effort, static_cast<double>(m.tauEst), false);
  }
  if (imu_orientation_[0]) {
    // SDK quaternion is (w, x, y, z); our handles are (x, y, z, w).
    const auto & q = state_.imu.quaternion;
    const std::array<double, 4> xyzw = {q[1], q[2], q[3], q[0]};
    for (int i = 0; i < 4; ++i) {
      std::ignore = set_state(imu_orientation_[i], xyzw[i], false);
    }
    for (int i = 0; i < 3; ++i) {
      std::ignore = set_state(
        imu_angular_velocity_[i], static_cast<double>(state_.imu.gyroscope[i]), false);
      std::ignore = set_state(
        imu_linear_acceleration_[i], static_cast<double>(state_.imu.accelerometer[i]), false);
    }
  }
  for (int i = 0; i < 4; ++i) {
    if (foot_force_[i]) {
      std::ignore = set_state(foot_force_[i], static_cast<double>(state_.footForce[i]), false);
    }
  }
}

double Go1LowLevelHardware::command_or_nan(const CommandHandle & handle) const
{
  double value = kNaN;
  // Non-blocking in the real-time loop; on lock contention treat as "unset".
  if (!get_command(handle, value, false)) {
    return kNaN;
  }
  return value;
}

void Go1LowLevelHardware::fill_joint_commands()
{
  for (const auto & j : joints_) {
    auto & m = cmd_.motorCmd[j.motor];
    const double q = command_or_nan(j.cmd_position);
    const double dq = command_or_nan(j.cmd_velocity);
    const double tau = command_or_nan(j.cmd_effort);
    const double kp = command_or_nan(j.cmd_kp);
    const double kd = command_or_nan(j.cmd_kd);

    const bool has_q = std::isfinite(q);
    const bool has_dq = std::isfinite(dq);
    const bool tracking = has_q || has_dq;

    m.mode = kServoMode;
    m.q = has_q ? static_cast<float>(q) : static_cast<float>(ul::PosStopF);
    m.dq = has_dq ? static_cast<float>(dq) : 0.0f;
    m.Kp = has_q ? clampf(std::isfinite(kp) ? kp : position_kp_, 0.0, kp_max_) : 0.0f;
    m.Kd = clampf(
      std::isfinite(kd) ? kd : (tracking ? position_kd_ : damping_kd_), 0.0, kd_max_);
    m.tau = std::isfinite(tau) ? clampf(tau, -effort_max_, effort_max_) : 0.0f;
  }
}

void Go1LowLevelHardware::fill_damping_command()
{
  for (const auto & j : joints_) {
    auto & m = cmd_.motorCmd[j.motor];
    m.mode = kServoMode;
    m.q = static_cast<float>(ul::PosStopF);
    m.dq = 0.0f;
    m.Kp = 0.0f;
    m.Kd = static_cast<float>(damping_kd_);
    m.tau = 0.0f;
  }
}

void Go1LowLevelHardware::send_command()
{
  udp_->SetSend(cmd_);
  udp_->Send();
}

void Go1LowLevelHardware::reset_commands()
{
  for (const auto & [name, handle] : commands_by_name_) {
    std::ignore = set_command(handle, kNaN, true);
  }
}

}  // namespace go1_driver

PLUGINLIB_EXPORT_CLASS(go1_driver::Go1LowLevelHardware, hardware_interface::SystemInterface)
