#include "mecanum_hardware/mecanum_system_hardware.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace mecanum_hardware
{

namespace
{
const rclcpp::Logger kLogger = rclcpp::get_logger("MecanumSystemHardware");
constexpr const char * kWheelNames[] = {"front_left", "front_right", "rear_left", "rear_right"};

const char * mcu_state_name(uint8_t s)
{
  using S = mecanum_interfaces::msg::McuStatus;
  switch (s) {
    case S::STATE_BOOT: return "BOOT";
    case S::STATE_IDLE: return "IDLE";
    case S::STATE_RUNNING: return "RUNNING";
    case S::STATE_WATCHDOG_STOP: return "WATCHDOG_STOP";
    case S::STATE_ESTOP: return "ESTOP";
    case S::STATE_FAULT: return "FAULT";
    default: return "UNKNOWN";
  }
}

std::string param_or(
  const hardware_interface::HardwareInfo & info, const std::string & key, const std::string & dflt)
{
  auto it = info.hardware_parameters.find(key);
  return it == info.hardware_parameters.end() ? dflt : it->second;
}
}  // namespace

hardware_interface::CallbackReturn MecanumSystemHardware::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  command_topic_ = param_or(info_, "command_topic", command_topic_);
  state_topic_ = param_or(info_, "state_topic", state_topic_);
  status_topic_ = param_or(info_, "status_topic", status_topic_);
  try {
    state_timeout_ns_ = std::stoll(param_or(info_, "state_timeout_ms", "250")) * 1'000'000;
    max_wheel_velocity_ = std::stod(param_or(info_, "max_wheel_velocity", "20.0"));
  } catch (const std::exception & e) {
    RCLCPP_FATAL(kLogger, "Bad numeric hardware parameter: %s", e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (info_.joints.size() != kWheels) {
    RCLCPP_FATAL(kLogger, "Expected 4 wheel joints, got %zu", info_.joints.size());
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Map FL, FR, RL, RR to the URDF joints by name, so the URDF order does not matter.
  for (size_t k = 0; k < kWheels; ++k) {
    bool found = false;
    for (size_t j = 0; j < info_.joints.size(); ++j) {
      if (info_.joints[j].name.find(kWheelNames[k]) != std::string::npos) {
        joint_index_[k] = j;
        found = true;
        break;
      }
    }
    if (!found) {
      RCLCPP_FATAL(kLogger, "No joint whose name contains '%s'", kWheelNames[k]);
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  for (const auto & joint : info_.joints) {
    if (joint.command_interfaces.size() != 1 ||
      joint.command_interfaces[0].name != hardware_interface::HW_IF_VELOCITY)
    {
      RCLCPP_FATAL(kLogger, "Joint '%s' needs exactly one 'velocity' command interface",
        joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  hw_commands_.assign(kWheels, 0.0);
  hw_positions_.assign(kWheels, 0.0);
  hw_velocities_.assign(kWheels, 0.0);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MecanumSystemHardware::on_configure(
  const rclcpp_lifecycle::State &)
{
  node_ = std::make_shared<rclcpp::Node>("mecanum_hardware_bridge");

  // Sensor-data QoS (best effort, depth 1) on both sides: a late wheel
  // command is worse than a dropped one. micro-ROS uses the same profile.
  const auto qos = rclcpp::SensorDataQoS();

  command_pub_ = node_->create_publisher<mecanum_interfaces::msg::WheelCommand>(
    command_topic_, qos);
  rt_command_pub_ = std::make_unique<
    realtime_tools::RealtimePublisher<mecanum_interfaces::msg::WheelCommand>>(command_pub_);

  state_sub_ = node_->create_subscription<mecanum_interfaces::msg::WheelState>(
    state_topic_, qos,
    [this](const mecanum_interfaces::msg::WheelState::SharedPtr msg) {
      StateSample s;
      s.msg = *msg;
      s.received_ns = steady_clock_.now().nanoseconds();
      s.valid = true;
      state_buffer_.writeFromNonRT(s);
    });

  status_sub_ = node_->create_subscription<mecanum_interfaces::msg::McuStatus>(
    status_topic_, rclcpp::QoS(5).best_effort(),
    [this](const mecanum_interfaces::msg::McuStatus::SharedPtr msg) {
      const uint8_t prev = mcu_state_.exchange(msg->state);
      if (prev != msg->state) {
        const auto lvl = (msg->state == mecanum_interfaces::msg::McuStatus::STATE_RUNNING ||
          msg->state == mecanum_interfaces::msg::McuStatus::STATE_IDLE);
        if (lvl) {
          RCLCPP_INFO(kLogger, "MCU state: %s", mcu_state_name(msg->state));
        } else {
          RCLCPP_WARN(kLogger, "MCU state: %s (faults 0x%04x, battery %.2f V)",
            mcu_state_name(msg->state), msg->fault_flags, msg->battery_voltage);
        }
      }
    });

  state_buffer_.writeFromNonRT(StateSample{});
  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);
  spin_thread_ = std::thread([this]() {executor_->spin();});

  RCLCPP_INFO(kLogger, "Configured: cmd '%s', state '%s', status '%s', timeout %lld ms",
    command_topic_.c_str(), state_topic_.c_str(), status_topic_.c_str(),
    static_cast<long long>(state_timeout_ns_ / 1'000'000));
  return hardware_interface::CallbackReturn::SUCCESS;
}

void MecanumSystemHardware::stop_bridge()
{
  if (executor_) {
    executor_->cancel();
  }
  if (spin_thread_.joinable()) {
    spin_thread_.join();
  }
  rt_command_pub_.reset();
  command_pub_.reset();
  state_sub_.reset();
  status_sub_.reset();
  executor_.reset();
  node_.reset();
}

hardware_interface::CallbackReturn MecanumSystemHardware::on_cleanup(
  const rclcpp_lifecycle::State &)
{
  stop_bridge();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MecanumSystemHardware::on_activate(
  const rclcpp_lifecycle::State &)
{
  std::fill(hw_commands_.begin(), hw_commands_.end(), 0.0);
  std::fill(hw_velocities_.begin(), hw_velocities_.end(), 0.0);
  link_ok_ = false;
  RCLCPP_INFO(kLogger, "Activated");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MecanumSystemHardware::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  // Best effort: tell the MCU to stop now rather than waiting for its watchdog.
  publish_command({0.0, 0.0, 0.0, 0.0});
  std::fill(hw_commands_.begin(), hw_commands_.end(), 0.0);
  RCLCPP_INFO(kLogger, "Deactivated, zero command sent");
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
MecanumSystemHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> out;
  for (size_t j = 0; j < info_.joints.size(); ++j) {
    out.emplace_back(info_.joints[j].name, hardware_interface::HW_IF_POSITION, &hw_positions_[j]);
    out.emplace_back(info_.joints[j].name, hardware_interface::HW_IF_VELOCITY, &hw_velocities_[j]);
  }
  return out;
}

std::vector<hardware_interface::CommandInterface>
MecanumSystemHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> out;
  for (size_t j = 0; j < info_.joints.size(); ++j) {
    out.emplace_back(info_.joints[j].name, hardware_interface::HW_IF_VELOCITY, &hw_commands_[j]);
  }
  return out;
}

hardware_interface::return_type MecanumSystemHardware::read(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  const StateSample * s = state_buffer_.readFromRT();
  const int64_t now = steady_clock_.now().nanoseconds();
  const bool fresh = s && s->valid && (now - s->received_ns) < state_timeout_ns_;

  if (fresh) {
    for (size_t k = 0; k < kWheels; ++k) {
      const size_t j = joint_index_[k];
      hw_velocities_[j] = s->msg.velocity[k];
      hw_positions_[j] = s->msg.position[k];
    }
    if (!link_ok_) {
      RCLCPP_INFO(kLogger, "Wheel state from MCU is arriving");
      link_ok_ = true;
    }
  } else {
    // Dead or not-yet-up link: the robot is (or soon will be) stopped by the
    // MCU watchdog, so say so instead of echoing the command.
    std::fill(hw_velocities_.begin(), hw_velocities_.end(), 0.0);
    if (link_ok_) {
      RCLCPP_ERROR(kLogger, "No wheel state from MCU for > %lld ms: link lost",
        static_cast<long long>(state_timeout_ns_ / 1'000'000));
      link_ok_ = false;
    } else {
      RCLCPP_WARN_THROTTLE(kLogger, steady_clock_, 5000,
        "Waiting for wheel state on '%s' (is the micro-ROS agent or the simulator running?)",
        state_topic_.c_str());
    }
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type MecanumSystemHardware::write(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  std::array<double, kWheels> v{};
  for (size_t k = 0; k < kWheels; ++k) {
    double c = hw_commands_[joint_index_[k]];
    if (!std::isfinite(c)) {
      c = 0.0;
    }
    v[k] = std::clamp(c, -max_wheel_velocity_, max_wheel_velocity_);
  }
  publish_command(v);
  return hardware_interface::return_type::OK;
}

void MecanumSystemHardware::publish_command(const std::array<double, kWheels> & velocity)
{
  if (!rt_command_pub_ || !node_) {
    return;
  }
  if (rt_command_pub_->trylock()) {
    auto & msg = rt_command_pub_->msg_;
    msg.header.stamp = node_->now();
    msg.header.frame_id = "base_link";
    msg.seq = ++seq_;
    for (size_t k = 0; k < kWheels; ++k) {
      msg.velocity[k] = static_cast<float>(velocity[k]);
    }
    rt_command_pub_->unlockAndPublish();
  }
}

}  // namespace mecanum_hardware

PLUGINLIB_EXPORT_CLASS(
  mecanum_hardware::MecanumSystemHardware, hardware_interface::SystemInterface)
