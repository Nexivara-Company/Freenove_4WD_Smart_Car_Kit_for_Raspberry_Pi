// ros2_control hardware interface for the Freenove mecanum robot.
//
// The plugin never touches a serial port itself. It exchanges messages with
// an "MCU" on three topics:
//   publishes   <command_topic>  mecanum_interfaces/WheelCommand  (every write(), 50 Hz)
//   subscribes  <state_topic>    mecanum_interfaces/WheelState
//   subscribes  <status_topic>   mecanum_interfaces/McuStatus     (logged only)
// On the robot the MCU is the Pico 2 W behind the micro-ROS agent; in
// simulation it is mujoco_mcu_sim. Same plugin, same controller, both modes.
//
// Safety: if wheel state stops arriving the plugin reports zero wheel
// velocity (the Pico's own watchdog will have stopped the motors), so
// odometry does not drift on a dead link.

#pragma once

#include <array>
#include <atomic>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "mecanum_interfaces/msg/mcu_status.hpp"
#include "mecanum_interfaces/msg/wheel_command.hpp"
#include "mecanum_interfaces/msg/wheel_state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"

namespace mecanum_hardware
{

class MecanumSystemHardware : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(MecanumSystemHardware)

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;
  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  static constexpr size_t kWheels = 4;  // FL, FR, RL, RR

  struct StateSample
  {
    mecanum_interfaces::msg::WheelState msg;
    int64_t received_ns{0};  // steady clock
    bool valid{false};
  };

  void publish_command(const std::array<double, kWheels> & velocity);
  void stop_bridge();

  // Parameters (from the URDF <hardware> block).
  std::string command_topic_{"/mcu/wheel_command"};
  std::string state_topic_{"/mcu/wheel_state"};
  std::string status_topic_{"/mcu/status"};
  int64_t state_timeout_ns_{250'000'000};
  double max_wheel_velocity_{20.0};

  // joint_index_[k] = index in info_.joints of wheel k (FL, FR, RL, RR).
  std::array<size_t, kWheels> joint_index_{0, 1, 2, 3};

  // Interface storage, indexed like info_.joints.
  std::vector<double> hw_commands_;
  std::vector<double> hw_positions_;
  std::vector<double> hw_velocities_;

  // ROS side, spun on its own thread so read()/write() never block.
  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr executor_;
  std::thread spin_thread_;
  rclcpp::Subscription<mecanum_interfaces::msg::WheelState>::SharedPtr state_sub_;
  rclcpp::Subscription<mecanum_interfaces::msg::McuStatus>::SharedPtr status_sub_;
  std::shared_ptr<rclcpp::Publisher<mecanum_interfaces::msg::WheelCommand>> command_pub_;
  std::unique_ptr<realtime_tools::RealtimePublisher<mecanum_interfaces::msg::WheelCommand>>
  rt_command_pub_;
  realtime_tools::RealtimeBuffer<StateSample> state_buffer_;

  std::atomic<uint8_t> mcu_state_{255};
  uint32_t seq_{0};
  bool link_ok_{false};
  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};
};

}  // namespace mecanum_hardware
