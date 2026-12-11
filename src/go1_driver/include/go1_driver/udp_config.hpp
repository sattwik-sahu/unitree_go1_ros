/// @file udp_config.hpp
/// @brief UDP endpoint settings shared by the high-level node and the
///        low-level ros2_control plugin.
///
/// The Unitree SDK talks to the Go1 over plain UDP: we bind `local_port` on this
/// machine and send to `robot_ip:robot_port`; the robot answers to our port.
/// Defaults below are Unitree's fixed values for a wired (192.168.123.x) link.

#ifndef GO1_DRIVER__UDP_CONFIG_HPP_
#define GO1_DRIVER__UDP_CONFIG_HPP_

#include <cstdint>
#include <string>

namespace go1_driver
{

/// Where to reach the robot and which local port to listen on.
struct UdpConfig
{
  std::string robot_ip;  ///< Robot IP (motion controller for low level, Pi for high level)
  uint16_t robot_port;   ///< Port the robot listens on
  uint16_t local_port;   ///< Port this machine binds; the robot replies here

  /// High level (sport mode): talks to the Raspberry Pi, which forwards to the MCU.
  static UdpConfig high_level_defaults() {return {"192.168.123.161", 8082, 8090};}

  /// Low level: talks straight to the motion controller (MCU).
  static UdpConfig low_level_defaults() {return {"192.168.123.10", 8007, 8090};}
};

}  // namespace go1_driver

#endif  // GO1_DRIVER__UDP_CONFIG_HPP_
