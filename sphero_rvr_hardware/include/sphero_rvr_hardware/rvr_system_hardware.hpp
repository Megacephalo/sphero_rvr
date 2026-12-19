// Copyright (c) 2026 Charly Huang. MIT License.
#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "sphero_rvr_hardware/rvr_device.hpp"

namespace sphero_rvr_hardware
{

/// ros2_control system for the Sphero RVR: two velocity-commanded tracks with encoder-derived
/// position/velocity state, plus an optional IMU sensor.
class RvrSystemHardware : public hardware_interface::SystemInterface
{
public:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
  using DeviceFactory = std::function<std::unique_ptr<RvrDevice>(const DeviceParams &)>;

  RvrSystemHardware();

  /// Replace how the device is created (tests inject a fake).
  void set_device_factory(DeviceFactory factory) {factory_ = std::move(factory);}

  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous) override;
  hardware_interface::return_type read(const rclcpp::Time &, const rclcpp::Duration &) override;
  hardware_interface::return_type write(const rclcpp::Time &, const rclcpp::Duration &) override;

private:
  static constexpr std::size_t kLeft = 0;
  static constexpr std::size_t kRight = 1;

  void stop();
  /// Ticks turned by the left and the right track between two samples, positive forwards.
  std::array<int64_t, 2> track_deltas(
    const sphero_rvr_core::streams::EncoderTicks & from,
    const sphero_rvr_core::streams::EncoderTicks & to) const;
  void update_imu(const sphero_rvr_core::streams::ImuData & imu);

  DeviceFactory factory_;
  DeviceParams params_;
  double ticks_per_revolution_ = 0.0;
  double wheel_radius_ = 0.0;
  double imu_yaw_offset_ = 0.0;
  bool front_reversed_ = false;  ///< the robot's front is the RVR's rear
  std::chrono::milliseconds stale_timeout_{200};
  sphero_rvr_core::TimePoint connected_at_{};  ///< the first sample is due within stale_timeout_

  std::array<std::size_t, 2> joint_index_{0, 1};  ///< kLeft/kRight -> info_.joints index
  std::array<double, 2> position_{0.0, 0.0};
  std::array<double, 2> velocity_{0.0, 0.0};
  std::array<double, 2> command_{0.0, 0.0};
  std::array<int64_t, 2> accumulated_ticks_{0, 0};
  std::optional<sphero_rvr_core::TimedTicks> last_ticks_;

  bool has_imu_ = false;
  std::array<double, 10> imu_values_{0, 0, 0, 1, 0, 0, 0, 0, 0, 0};  ///< x,y,z,w, gx,gy,gz, ax,ay,az

  std::unique_ptr<RvrDevice> device_;
  bool active_ = false;
  std::array<bool, 2> reported_stall_{false, false};
};

}  // namespace sphero_rvr_hardware
