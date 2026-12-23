#include <string>
#include "rclcpp/rclcpp.hpp"
#include "diablo_utils/diablo_tools/osdk_vehicle.hpp"
#include "diablo_imu.hpp"
#include "diablo_legmotors.hpp"
#include "diablo_battery.hpp"
#include "diablo_body_state.hpp"

// Only the telemetry startup/publication portion of the existing SDK node.
// No MotionCtrl subscriber, control heartbeat, or obtain_control call.
// This is NOT serial-passive: SDK activation/configuration/keepalive are sent.
// The existing Vehicle destructor also releases SDK control authorization.
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("diablo_telemetry_probe");
  const auto port = node->declare_parameter<std::string>("serial_port", "");
  const auto baud = node->declare_parameter<int>("baud", 460800);
  if (port.empty() || baud <= 0) {
    RCLCPP_ERROR(node->get_logger(),
      "Explicit serial_port and valid baud required; no serial device opened.");
    rclcpp::shutdown();
    return 2;
  }

  DIABLO::OSDK::HAL_Pi hal;
  if (hal.init(port, baud)) {
    RCLCPP_ERROR(node->get_logger(), "Serial initialization failed for %s", port.c_str());
    rclcpp::shutdown();
    return 3;
  }
  DIABLO::OSDK::Vehicle vehicle(&hal);
  if (vehicle.init()) {
    RCLCPP_ERROR(node->get_logger(), "Vehicle SDK initialization failed");
    rclcpp::shutdown();
    return 4;
  }
  if (vehicle.telemetry->activate()) {
    RCLCPP_ERROR(node->get_logger(), "Telemetry activation returned failure");
    rclcpp::shutdown();
    return 5;
  }

  diablo_imu_publisher imu(node, &vehicle);
  diablo_motors_publisher motors(node, &vehicle);
  diablo_battery_publisher battery(node, &vehicle);
  diablo_body_state_publisher status(node, &vehicle);
  imu.imu_pub_init();
  motors.motors_pub_init();
  battery.battery_pub_init();
  status.body_pub_init();
  RCLCPP_INFO(node->get_logger(),
    "Telemetry configured on %s at %d; verify messages with a subscriber. "
    "No motion subscription or control heartbeat is created.", port.c_str(), baud);
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
