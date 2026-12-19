// Copyright (c) 2026 Charly Huang. MIT License.
#include "sphero_rvr_hardware/rvr_system_hardware.hpp"

#include <cmath>
#include <limits>
#include <string>
#include <unordered_map>

#include "pluginlib/class_list_macros.hpp"
#include "sphero_rvr_core/streams.hpp"

namespace sphero_rvr_hardware
{

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kGravity = 9.80665;
const char * const kImuInterfaces[] = {
  "orientation.x", "orientation.y", "orientation.z", "orientation.w",
  "angular_velocity.x", "angular_velocity.y", "angular_velocity.z",
  "linear_acceleration.x", "linear_acceleration.y", "linear_acceleration.z"};

rclcpp::Logger logger() {return rclcpp::get_logger("RvrSystemHardware");}

/// Read a numeric hardware parameter; nullopt (and an error log) if missing-and-required,
/// unparsable, or rejected by `valid`.
std::optional<double> number(
  const std::unordered_map<std::string, std::string> & params, const std::string & name,
  std::optional<double> fallback, const std::function<bool(double)> & valid)
{
  const auto it = params.find(name);
  if (it == params.end()) {
    if (!fallback) {RCLCPP_ERROR(logger(), "hardware parameter '%s' is required", name.c_str());}
    return fallback;
  }
  try {
    std::size_t used = 0;
    const double v = std::stod(it->second, &used);
    if (used == it->second.size() && std::isfinite(v) && valid(v)) {return v;}
  } catch (const std::exception &) {
  }
  RCLCPP_ERROR(logger(), "hardware parameter '%s' has invalid value '%s'", name.c_str(),
    it->second.c_str());
  return std::nullopt;
}

/// Read a true/false hardware parameter; nullopt (and an error log) for anything else.
std::optional<bool> boolean(
  const std::unordered_map<std::string, std::string> & params, const std::string & name,
  bool fallback)
{
  const auto it = params.find(name);
  if (it == params.end()) {return fallback;}
  if (it->second == "true") {return true;}
  if (it->second == "false") {return false;}
  RCLCPP_ERROR(logger(), "hardware parameter '%s' must be true or false, got '%s'", name.c_str(),
    it->second.c_str());
  return std::nullopt;
}

bool has_interfaces(
  const hardware_interface::ComponentInfo & joint)
{
  bool velocity_cmd = false, position = false, velocity = false;
  for (const auto & i : joint.command_interfaces) {velocity_cmd |= i.name == "velocity";}
  for (const auto & i : joint.state_interfaces) {
    position |= i.name == "position";
    velocity |= i.name == "velocity";
  }
  return velocity_cmd && position && velocity;
}

auto positive = [](double v) {return v > 0.0;};
auto any = [](double) {return true;};
}  // namespace

RvrSystemHardware::RvrSystemHardware()
: factory_(make_serial_device) {}

RvrSystemHardware::CallbackReturn RvrSystemHardware::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {return CallbackReturn::ERROR;}
  const auto & p = info_.hardware_parameters;

  const auto tpr = number(p, "ticks_per_revolution", std::nullopt, positive);
  const auto radius = number(p, "wheel_radius", std::nullopt, positive);
  const auto baud = number(p, "baud_rate", 115200.0, positive);
  const auto period = number(p, "stream_period_ms", 33.0, [](double v) {return v >= 33 && v < 65536;});
  const auto timeout = number(p, "command_timeout_ms", 250.0, [](double v) {return v > 0 && v < 65536;});
  const auto speed = number(p, "max_wheel_speed", 1.5, positive);
  const auto stale = number(p, "stale_data_timeout_ms", 200.0, positive);
  const auto yaw = number(p, "imu_yaw_offset", -kPi / 2, any);
  const auto io_priority = number(p, "io_thread_priority", 0.0,
      [](double v) {return v >= 0 && v <= 99 && v == std::floor(v);});
  const auto front_reversed = boolean(p, "front_reversed", false);
  if (!tpr || !radius || !baud || !period || !timeout || !speed || !stale || !yaw ||
    !io_priority || !front_reversed)
  {
    return CallbackReturn::ERROR;
  }
  ticks_per_revolution_ = *tpr;
  wheel_radius_ = *radius;
  front_reversed_ = *front_reversed;
  imu_yaw_offset_ = *yaw + (front_reversed_ ? kPi : 0.0);
  stale_timeout_ = std::chrono::milliseconds(static_cast<int64_t>(*stale));
  params_.baud_rate = static_cast<int>(*baud);
  params_.stream_period_ms = static_cast<int>(*period);
  params_.command_timeout_ms = static_cast<int>(*timeout);
  params_.max_wheel_speed = static_cast<float>(*speed);
  params_.io_thread_priority = static_cast<int>(*io_priority);
  if (const auto port = p.find("port"); port != p.end()) {params_.port = port->second;}

  if (info_.joints.size() != 2) {
    RCLCPP_ERROR(logger(), "expected exactly 2 joints, got %zu", info_.joints.size());
    return CallbackReturn::ERROR;
  }
  bool seen_left = false, seen_right = false;
  for (std::size_t i = 0; i < info_.joints.size(); ++i) {
    const auto & j = info_.joints[i];
    const auto side = j.parameters.find("side");
    if (side == j.parameters.end() || (side->second != "left" && side->second != "right")) {
      RCLCPP_ERROR(logger(), "joint '%s' needs parameter side=left|right", j.name.c_str());
      return CallbackReturn::ERROR;
    }
    if (!has_interfaces(j)) {
      RCLCPP_ERROR(logger(), "joint '%s' needs a velocity command and position/velocity states",
        j.name.c_str());
      return CallbackReturn::ERROR;
    }
    const bool left = side->second == "left";
    (left ? seen_left : seen_right) = true;
    joint_index_[left ? kLeft : kRight] = i;
  }
  if (!seen_left || !seen_right) {
    RCLCPP_ERROR(logger(), "one joint must have side=left and the other side=right");
    return CallbackReturn::ERROR;
  }
  has_imu_ = !info_.sensors.empty();
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> RvrSystemHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> out;
  for (std::size_t i = 0; i < info_.joints.size(); ++i) {
    const std::size_t side = joint_index_[kLeft] == i ? kLeft : kRight;
    out.emplace_back(info_.joints[i].name, "position", &position_[side]);
    out.emplace_back(info_.joints[i].name, "velocity", &velocity_[side]);
  }
  if (has_imu_) {
    for (std::size_t k = 0; k < imu_values_.size(); ++k) {
      out.emplace_back(info_.sensors[0].name, kImuInterfaces[k], &imu_values_[k]);
    }
  }
  return out;
}

std::vector<hardware_interface::CommandInterface> RvrSystemHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> out;
  for (std::size_t i = 0; i < info_.joints.size(); ++i) {
    const std::size_t side = joint_index_[kLeft] == i ? kLeft : kRight;
    out.emplace_back(info_.joints[i].name, "velocity", &command_[side]);
  }
  return out;
}

RvrSystemHardware::CallbackReturn RvrSystemHardware::on_configure(const rclcpp_lifecycle::State &)
{
  device_ = factory_(params_);
  auto status = device_->connect();
  if (!status.ok()) {
    RCLCPP_ERROR(logger(), "cannot connect to the RVR on %s: %s", params_.port.c_str(),
      status.error().message.c_str());
    device_.reset();
    return CallbackReturn::ERROR;
  }
  connected_at_ = device_->now();
  RCLCPP_INFO(logger(), "connected to the RVR on %s", params_.port.c_str());
  if (params_.io_thread_priority > 0 && !device_->io_realtime()) {
    RCLCPP_WARN(logger(),
      "could not give the serial I/O thread SCHED_FIFO priority %d; running with normal "
      "scheduling. Allow it with an rtprio limit >= %d (e.g. /etc/security/limits.d).",
      params_.io_thread_priority, params_.io_thread_priority);
  }
  return CallbackReturn::SUCCESS;
}

RvrSystemHardware::CallbackReturn RvrSystemHardware::on_activate(const rclcpp_lifecycle::State &)
{
  if (!device_) {return CallbackReturn::ERROR;}
  command_ = {0.0, 0.0};
  position_ = {0.0, 0.0};
  velocity_ = {0.0, 0.0};
  accumulated_ticks_ = {0, 0};
  last_ticks_ = device_->snapshot().latest;  // position origin (or first sample if none yet)
  reported_stall_ = {false, false};
  active_ = true;
  return CallbackReturn::SUCCESS;
}

RvrSystemHardware::CallbackReturn RvrSystemHardware::on_deactivate(const rclcpp_lifecycle::State &)
{
  stop();
  active_ = false;
  return CallbackReturn::SUCCESS;
}

RvrSystemHardware::CallbackReturn RvrSystemHardware::on_cleanup(const rclcpp_lifecycle::State &)
{
  active_ = false;
  if (device_) {
    device_->disconnect();
    device_.reset();
  }
  return CallbackReturn::SUCCESS;
}

RvrSystemHardware::CallbackReturn RvrSystemHardware::on_shutdown(const rclcpp_lifecycle::State & s)
{
  return on_cleanup(s);
}

void RvrSystemHardware::stop()
{
  command_ = {0.0, 0.0};
  if (device_) {(void)device_->drive(0.0F, 0.0F);}
}

std::array<int64_t, 2> RvrSystemHardware::track_deltas(
  const sphero_rvr_core::streams::EncoderTicks & from,
  const sphero_rvr_core::streams::EncoderTicks & to) const
{
  const int64_t left = sphero_rvr_core::streams::tick_delta(from.left, to.left);
  const int64_t right = sphero_rvr_core::streams::tick_delta(from.right, to.right);
  if (front_reversed_) {return {-right, -left};}
  return {left, right};
}

hardware_interface::return_type RvrSystemHardware::read(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!device_) {return hardware_interface::return_type::ERROR;}
  const sphero_rvr_core::Snapshot snap = device_->snapshot();
  if (snap.io_error) {
    RCLCPP_ERROR(logger(), "serial I/O error: the RVR link is down");
    return hardware_interface::return_type::ERROR;
  }
  if (snap.motor_fault) {
    RCLCPP_ERROR(logger(), "RVR reported a motor fault; stopping");
    stop();
    return hardware_interface::return_type::ERROR;
  }
  for (std::size_t m = 0; m < 2; ++m) {
    if (snap.stalled[m] && !reported_stall_[m]) {
      RCLCPP_WARN(logger(), "RVR motor %zu stalled", m);
    }
    reported_stall_[m] = snap.stalled[m];
  }
  const auto last_heard = snap.latest ? snap.latest->received : connected_at_;
  if (device_->now() - last_heard > stale_timeout_) {
    RCLCPP_ERROR(logger(), "no encoder data for more than %ld ms",
      static_cast<long>(stale_timeout_.count()));
    return hardware_interface::return_type::ERROR;
  }
  if (!snap.latest) {return hardware_interface::return_type::OK;}  // first sample on its way

  const double rad_per_tick = 2.0 * kPi / ticks_per_revolution_;
  if (!last_ticks_) {last_ticks_ = snap.latest;}
  if (snap.latest->received != last_ticks_->received) {
    const auto moved = track_deltas(last_ticks_->ticks, snap.latest->ticks);
    accumulated_ticks_[kLeft] += moved[kLeft];
    accumulated_ticks_[kRight] += moved[kRight];
    last_ticks_ = snap.latest;
    if (snap.previous) {
      const double dt =
        std::chrono::duration<double>(snap.latest->received - snap.previous->received).count();
      if (dt > 0.0) {
        const auto recent = track_deltas(snap.previous->ticks, snap.latest->ticks);
        velocity_[kLeft] = static_cast<double>(recent[kLeft]) * rad_per_tick / dt;
        velocity_[kRight] = static_cast<double>(recent[kRight]) * rad_per_tick / dt;
      }
    }
  }
  position_[kLeft] = static_cast<double>(accumulated_ticks_[kLeft]) * rad_per_tick;
  position_[kRight] = static_cast<double>(accumulated_ticks_[kRight]) * rad_per_tick;

  if (has_imu_ && snap.imu) {update_imu(snap.imu->data);}
  return hardware_interface::return_type::OK;
}

void RvrSystemHardware::update_imu(const sphero_rvr_core::streams::ImuData & imu)
{
  // Rotate RVR body axes (x right, y forward, z up) into the base frame (x forward, y left).
  const double c = std::cos(imu_yaw_offset_);
  const double s = std::sin(imu_yaw_offset_);
  auto rotate = [c, s](const std::array<double, 3> & v, double scale) {
      return std::array<double, 3>{(c * v[0] - s * v[1]) * scale, (s * v[0] + c * v[1]) * scale,
        v[2] * scale};
    };
  const auto gyro = rotate(imu.gyro_dps, kPi / 180.0);
  const auto acc = rotate(imu.accel_g, kGravity);

  // q_base = r * q_rvr * conj(r), r = rotation by the yaw offset about z.
  const double rw = std::cos(imu_yaw_offset_ / 2), rz = std::sin(imu_yaw_offset_ / 2);
  const double qw = imu.quaternion[0], qx = imu.quaternion[1], qy = imu.quaternion[2],
    qz = imu.quaternion[3];
  // t = r * q
  const double tw = rw * qw - rz * qz, tx = rw * qx - rz * qy, ty = rw * qy + rz * qx,
    tz = rw * qz + rz * qw;
  // q' = t * conj(r), conj(r) = (rw, 0, 0, -rz)
  double ow = tw * rw + tz * rz, ox = tx * rw + ty * rz, oy = ty * rw - tx * rz,
    oz = tz * rw - tw * rz;
  const double norm = std::sqrt(ow * ow + ox * ox + oy * oy + oz * oz);
  if (norm > 1e-9) {
    ow /= norm;
    ox /= norm;
    oy /= norm;
    oz /= norm;
  } else {
    ow = 1.0;
    ox = oy = oz = 0.0;
  }
  imu_values_ = {ox, oy, oz, ow, gyro[0], gyro[1], gyro[2], acc[0], acc[1], acc[2]};
}

hardware_interface::return_type RvrSystemHardware::write(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!device_ || !active_) {return hardware_interface::return_type::OK;}
  auto mps = [this](double rad_s) {
      const double v = rad_s * wheel_radius_;
      return std::isfinite(v) ? static_cast<float>(v) : 0.0F;
    };
  const float left = mps(command_[kLeft]), right = mps(command_[kRight]);
  auto status = front_reversed_ ? device_->drive(-right, -left) : device_->drive(left, right);
  if (!status.ok()) {
    RCLCPP_ERROR(logger(), "drive command failed: %s", status.error().message.c_str());
    return hardware_interface::return_type::ERROR;
  }
  return hardware_interface::return_type::OK;
}

}  // namespace sphero_rvr_hardware

PLUGINLIB_EXPORT_CLASS(sphero_rvr_hardware::RvrSystemHardware, hardware_interface::SystemInterface)
