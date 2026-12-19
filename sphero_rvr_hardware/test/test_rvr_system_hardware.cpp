#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/resource_manager.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "sphero_rvr_hardware/rvr_device.hpp"
#include "sphero_rvr_hardware/rvr_system_hardware.hpp"

using hardware_interface::ComponentInfo;
using hardware_interface::HardwareInfo;
using hardware_interface::InterfaceInfo;
using hardware_interface::return_type;
using sphero_rvr_core::ErrorCode;
using sphero_rvr_core::Snapshot;
using sphero_rvr_core::TimePoint;
using sphero_rvr_hardware::DeviceParams;
using sphero_rvr_hardware::RvrDevice;
using sphero_rvr_hardware::RvrSystemHardware;
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
using std::chrono::milliseconds;

namespace
{
constexpr double kPi = 3.14159265358979323846;

struct FakeDeviceState
{
  bool connect_ok = true;
  bool io_realtime = false;
  int connects = 0;
  int disconnects = 0;
  std::vector<std::pair<float, float>> drives;
  Snapshot snapshot;
  TimePoint now{std::chrono::seconds(1000)};
  DeviceParams params;
};

class FakeDevice : public RvrDevice
{
public:
  explicit FakeDevice(std::shared_ptr<FakeDeviceState> s)
  : s_(std::move(s)) {}
  sphero_rvr_core::Status connect() override
  {
    ++s_->connects;
    if (!s_->connect_ok) {
      return sphero_rvr_core::make_error(ErrorCode::kTimeout, "no response to DID 0x13 CID 0x0d");
    }
    return sphero_rvr_core::ok_status();
  }
  void disconnect() override {++s_->disconnects;}
  sphero_rvr_core::Status drive(float left, float right) override
  {
    s_->drives.emplace_back(left, right);
    return sphero_rvr_core::ok_status();
  }
  Snapshot snapshot() const override {return s_->snapshot;}
  TimePoint now() const override {return s_->now;}
  bool io_realtime() const override {return s_->io_realtime;}

private:
  std::shared_ptr<FakeDeviceState> s_;
};

InterfaceInfo iface(const std::string & name)
{
  InterfaceInfo i;
  i.name = name;
  return i;
}

ComponentInfo joint(const std::string & name, const std::string & side)
{
  ComponentInfo j;
  j.name = name;
  j.type = "joint";
  j.command_interfaces.push_back(iface("velocity"));
  j.state_interfaces.push_back(iface("position"));
  j.state_interfaces.push_back(iface("velocity"));
  j.parameters["side"] = side;
  return j;
}

ComponentInfo imu_sensor()
{
  ComponentInfo s;
  s.name = "imu";
  s.type = "sensor";
  for (const char * n : {"orientation.x", "orientation.y", "orientation.z", "orientation.w",
      "angular_velocity.x", "angular_velocity.y", "angular_velocity.z",
      "linear_acceleration.x", "linear_acceleration.y", "linear_acceleration.z"})
  {
    s.state_interfaces.push_back(iface(n));
  }
  return s;
}

HardwareInfo info(bool with_imu = true)
{
  HardwareInfo hw;
  hw.name = "rvr";
  hw.type = "system";
  hw.hardware_class_type = "sphero_rvr_hardware/RvrSystemHardware";
  hw.hardware_parameters["ticks_per_revolution"] = "1000";
  hw.hardware_parameters["wheel_radius"] = "0.033";
  hw.joints = {joint("left_wheel_joint", "left"), joint("right_wheel_joint", "right")};
  if (with_imu) {hw.sensors = {imu_sensor()};}
  return hw;
}

HardwareInfo front_reversed_info()
{
  HardwareInfo hw = info();
  hw.hardware_parameters["front_reversed"] = "true";
  return hw;
}

sphero_rvr_core::TimedTicks ticks(int32_t l, int32_t r, TimePoint t)
{
  return sphero_rvr_core::TimedTicks{{l, r}, t};
}

class HardwareTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    state = std::make_shared<FakeDeviceState>();
    hw.set_device_factory([s = state](const DeviceParams & p) {
        s->params = p;
        return std::make_unique<FakeDevice>(s);
      });
  }

  void bring_up(const HardwareInfo & hi = info())
  {
    ASSERT_EQ(hw.on_init(hi), CallbackReturn::SUCCESS);
    state_ifaces = hw.export_state_interfaces();
    command_ifaces = hw.export_command_interfaces();
    ASSERT_EQ(hw.on_configure(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  }

  double state_value(const std::string & full_name)
  {
    for (auto & i : state_ifaces) {
      if (i.get_name() == full_name) {return i.get_value();}
    }
    ADD_FAILURE() << "no state interface " << full_name;
    return std::nan("");
  }

  void command(const std::string & full_name, double v)
  {
    for (auto & i : command_ifaces) {
      if (i.get_name() == full_name) {
        i.set_value(v);
        return;
      }
    }
    ADD_FAILURE() << "no command interface " << full_name;
  }

  return_type read() {return hw.read(rclcpp::Time(0), rclcpp::Duration(0, 0));}
  return_type write() {return hw.write(rclcpp::Time(0), rclcpp::Duration(0, 0));}

  std::shared_ptr<FakeDeviceState> state;
  RvrSystemHardware hw;
  std::vector<hardware_interface::StateInterface> state_ifaces;
  std::vector<hardware_interface::CommandInterface> command_ifaces;
};
}  // namespace

TEST_F(HardwareTest, MissingTicksPerRevolutionFailsInit)
{
  HardwareInfo hi = info();
  hi.hardware_parameters.erase("ticks_per_revolution");
  EXPECT_EQ(hw.on_init(hi), CallbackReturn::ERROR);
}

TEST_F(HardwareTest, OutOfRangeParameterFailsInit)
{
  HardwareInfo hi = info();
  hi.hardware_parameters["wheel_radius"] = "-0.1";
  EXPECT_EQ(hw.on_init(hi), CallbackReturn::ERROR);
}

TEST_F(HardwareTest, DefaultsAreAppliedToTheDevice)
{
  bring_up();
  EXPECT_EQ(state->params.port, "/dev/ttyTHS1");
  EXPECT_EQ(state->params.baud_rate, 115200);
  EXPECT_EQ(state->params.stream_period_ms, 33);
  EXPECT_EQ(state->params.command_timeout_ms, 250);
  EXPECT_FLOAT_EQ(state->params.max_wheel_speed, 1.5F);
}

TEST_F(HardwareTest, WrongJointCountFailsInit)
{
  HardwareInfo hi = info();
  hi.joints.push_back(joint("extra_joint", "left"));
  EXPECT_EQ(hw.on_init(hi), CallbackReturn::ERROR);
}

TEST_F(HardwareTest, MissingSideParameterFailsInit)
{
  HardwareInfo hi = info();
  hi.joints[0].parameters.erase("side");
  EXPECT_EQ(hw.on_init(hi), CallbackReturn::ERROR);
}

TEST_F(HardwareTest, ExportsTwoCommandAndFourteenStateInterfaces)
{
  ASSERT_EQ(hw.on_init(info()), CallbackReturn::SUCCESS);
  auto states = hw.export_state_interfaces();
  auto commands = hw.export_command_interfaces();
  EXPECT_EQ(commands.size(), 2U);
  EXPECT_EQ(states.size(), 14U);
  EXPECT_EQ(commands[0].get_name(), "left_wheel_joint/velocity");
}

TEST_F(HardwareTest, ConfigureFailsWhenRobotDoesNotRespond)
{
  state->connect_ok = false;
  ASSERT_EQ(hw.on_init(info()), CallbackReturn::SUCCESS);
  EXPECT_EQ(hw.on_configure(rclcpp_lifecycle::State()), CallbackReturn::ERROR);
}

TEST_F(HardwareTest, ActivationLatchesThePositionOrigin)
{
  bring_up();
  state->snapshot.latest = ticks(5000, -3000, state->now);
  ASSERT_EQ(hw.on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  ASSERT_EQ(read(), return_type::OK);
  EXPECT_DOUBLE_EQ(state_value("left_wheel_joint/position"), 0.0);
  EXPECT_DOUBLE_EQ(state_value("right_wheel_joint/position"), 0.0);
}

TEST_F(HardwareTest, DeactivationStopsTheRobot)
{
  bring_up();
  state->snapshot.latest = ticks(0, 0, state->now);
  ASSERT_EQ(hw.on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  command("left_wheel_joint/velocity", 5.0);
  ASSERT_EQ(write(), return_type::OK);
  ASSERT_EQ(hw.on_deactivate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  ASSERT_FALSE(state->drives.empty());
  EXPECT_EQ(state->drives.back(), std::make_pair(0.0F, 0.0F));
}

TEST_F(HardwareTest, CleanupDisconnects)
{
  bring_up();
  ASSERT_EQ(hw.on_cleanup(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  EXPECT_EQ(state->disconnects, 1);
}

TEST_F(HardwareTest, PositionIsAccumulatedFromTicks)
{
  bring_up();
  state->snapshot.latest = ticks(100, 100, state->now);
  ASSERT_EQ(hw.on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  state->snapshot.previous = state->snapshot.latest;
  state->snapshot.latest = ticks(2600, 100, state->now + milliseconds(41));
  state->snapshot.encoder_samples = 2;
  state->now += milliseconds(41);
  ASSERT_EQ(read(), return_type::OK);
  EXPECT_NEAR(state_value("left_wheel_joint/position"), 5 * kPi, 1e-9);
  EXPECT_NEAR(state_value("right_wheel_joint/position"), 0.0, 1e-9);
}

TEST_F(HardwareTest, VelocityUsesTheReceiveInterval)
{
  bring_up();
  state->snapshot.latest = ticks(0, 0, state->now);
  ASSERT_EQ(hw.on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  state->snapshot.previous = ticks(0, 0, state->now);
  state->snapshot.latest = ticks(41, -41, state->now + milliseconds(41));
  state->snapshot.encoder_samples = 2;
  state->now += milliseconds(41);
  ASSERT_EQ(read(), return_type::OK);
  EXPECT_NEAR(state_value("left_wheel_joint/velocity"), 2 * kPi, 1e-9);
  EXPECT_NEAR(state_value("right_wheel_joint/velocity"), -2 * kPi, 1e-9);
}

TEST_F(HardwareTest, PositionAccumulatesAcrossCounterWrap)
{
  bring_up();
  state->snapshot.latest = ticks(2147483600, 0, state->now);
  ASSERT_EQ(hw.on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  state->snapshot.previous = state->snapshot.latest;
  state->snapshot.latest = ticks(-2147483596, 0, state->now + milliseconds(41));
  state->snapshot.encoder_samples = 2;
  state->now += milliseconds(41);
  ASSERT_EQ(read(), return_type::OK);
  EXPECT_NEAR(state_value("left_wheel_joint/position"), 100 * 2 * kPi / 1000, 1e-9);
}

TEST_F(HardwareTest, NoNewSampleKeepsPositionAndVelocity)
{
  bring_up();
  state->snapshot.latest = ticks(0, 0, state->now);
  ASSERT_EQ(hw.on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  state->snapshot.previous = ticks(0, 0, state->now);
  state->snapshot.latest = ticks(41, 41, state->now + milliseconds(41));
  state->snapshot.encoder_samples = 2;
  state->now += milliseconds(41);
  ASSERT_EQ(read(), return_type::OK);
  const double pos = state_value("left_wheel_joint/position");
  const double vel = state_value("left_wheel_joint/velocity");
  state->now += milliseconds(10);
  ASSERT_EQ(read(), return_type::OK);
  EXPECT_DOUBLE_EQ(state_value("left_wheel_joint/position"), pos);
  EXPECT_DOUBLE_EQ(state_value("left_wheel_joint/velocity"), vel);
}

TEST_F(HardwareTest, WriteConvertsRadiansPerSecondToMetresPerSecond)
{
  bring_up();
  state->snapshot.latest = ticks(0, 0, state->now);
  ASSERT_EQ(hw.on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  command("left_wheel_joint/velocity", 10.0);
  command("right_wheel_joint/velocity", -10.0);
  ASSERT_EQ(write(), return_type::OK);
  ASSERT_FALSE(state->drives.empty());
  EXPECT_NEAR(state->drives.back().first, 0.33, 1e-6);
  EXPECT_NEAR(state->drives.back().second, -0.33, 1e-6);
}

TEST_F(HardwareTest, NonFiniteCommandIsSentAsZero)
{
  bring_up();
  state->snapshot.latest = ticks(0, 0, state->now);
  ASSERT_EQ(hw.on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  command("left_wheel_joint/velocity", std::numeric_limits<double>::quiet_NaN());
  command("right_wheel_joint/velocity", 1.0);
  ASSERT_EQ(write(), return_type::OK);
  EXPECT_EQ(state->drives.back().first, 0.0F);
}

TEST_F(HardwareTest, StaleEncoderDataIsAnError)
{
  bring_up();
  state->snapshot.latest = ticks(0, 0, state->now);
  ASSERT_EQ(hw.on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  state->now += milliseconds(250);
  EXPECT_EQ(read(), return_type::ERROR);
}

TEST_F(HardwareTest, WaitingForTheFirstEncoderSampleIsNotAnError)
{
  bring_up();
  EXPECT_EQ(read(), return_type::OK);
  ASSERT_EQ(hw.on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  state->now += milliseconds(190);
  EXPECT_EQ(read(), return_type::OK);
  EXPECT_DOUBLE_EQ(state_value("left_wheel_joint/position"), 0.0);
  EXPECT_DOUBLE_EQ(state_value("left_wheel_joint/velocity"), 0.0);
}

TEST_F(HardwareTest, NoFirstEncoderSampleWithinTheTimeoutIsAnError)
{
  bring_up();
  ASSERT_EQ(hw.on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  state->now += milliseconds(210);
  EXPECT_EQ(read(), return_type::ERROR);
}

TEST_F(HardwareTest, FirstEncoderSampleAfterActivationIsThePositionOrigin)
{
  bring_up();
  ASSERT_EQ(hw.on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  ASSERT_EQ(read(), return_type::OK);
  state->now += milliseconds(40);
  state->snapshot.latest = ticks(5000, -3000, state->now);
  ASSERT_EQ(read(), return_type::OK);
  EXPECT_DOUBLE_EQ(state_value("left_wheel_joint/position"), 0.0);
  state->now += milliseconds(40);
  state->snapshot.previous = state->snapshot.latest;
  state->snapshot.latest = ticks(6000, -3000, state->now);
  ASSERT_EQ(read(), return_type::OK);
  EXPECT_NEAR(state_value("left_wheel_joint/position"), 2.0 * kPi, 1e-9);
  EXPECT_DOUBLE_EQ(state_value("right_wheel_joint/position"), 0.0);
}

TEST_F(HardwareTest, TransportErrorIsAnError)
{
  bring_up();
  state->snapshot.latest = ticks(0, 0, state->now);
  ASSERT_EQ(hw.on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  state->snapshot.io_error = true;
  EXPECT_EQ(read(), return_type::ERROR);
}

TEST_F(HardwareTest, MotorFaultIsAnErrorAndStopsTheRobot)
{
  bring_up();
  state->snapshot.latest = ticks(0, 0, state->now);
  ASSERT_EQ(hw.on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  state->snapshot.motor_fault = true;
  EXPECT_EQ(read(), return_type::ERROR);
  ASSERT_FALSE(state->drives.empty());
  EXPECT_EQ(state->drives.back(), std::make_pair(0.0F, 0.0F));
}

TEST_F(HardwareTest, MotorStallIsNotAnError)
{
  bring_up();
  state->snapshot.latest = ticks(0, 0, state->now);
  ASSERT_EQ(hw.on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  state->snapshot.stalled = {true, false};
  EXPECT_EQ(read(), return_type::OK);
}

TEST_F(HardwareTest, ImuIsConvertedToSiUnitsInTheBaseFrame)
{
  bring_up();
  state->snapshot.latest = ticks(0, 0, state->now);
  ASSERT_EQ(hw.on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  sphero_rvr_core::streams::ImuData imu;
  imu.quaternion = {1.0, 0.0, 0.0, 0.0};
  imu.gyro_dps = {0.0, 0.0, 90.0};   // yaw rate about the vertical axis
  imu.accel_g = {0.0, 1.0, 1.0};     // RVR frame: +y forward, +z up
  state->snapshot.imu = sphero_rvr_core::TimedImu{imu, state->now};
  ASSERT_EQ(read(), return_type::OK);
  EXPECT_NEAR(state_value("imu/angular_velocity.z"), kPi / 2, 1e-9);
  // RVR +y (forward) maps to base +x; RVR +x (right) maps to base -y.
  EXPECT_NEAR(state_value("imu/linear_acceleration.x"), 9.80665, 1e-9);
  EXPECT_NEAR(state_value("imu/linear_acceleration.y"), 0.0, 1e-9);
  EXPECT_NEAR(state_value("imu/linear_acceleration.z"), 9.80665, 1e-9);
  const double w = state_value("imu/orientation.w");
  const double x = state_value("imu/orientation.x");
  const double y = state_value("imu/orientation.y");
  const double z = state_value("imu/orientation.z");
  EXPECT_NEAR(w * w + x * x + y * y + z * z, 1.0, 1e-9);
}

TEST_F(HardwareTest, FrontReversedDrivesTheOtherTrackBackwards)
{
  bring_up(front_reversed_info());
  state->snapshot.latest = ticks(0, 0, state->now);
  ASSERT_EQ(hw.on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  command("left_wheel_joint/velocity", 10.0);
  command("right_wheel_joint/velocity", 5.0);
  ASSERT_EQ(write(), return_type::OK);
  ASSERT_FALSE(state->drives.empty());
  // Seen from the other end, the robot's left track is the RVR's right one, turning backwards.
  EXPECT_NEAR(state->drives.back().first, -0.165, 1e-6);
  EXPECT_NEAR(state->drives.back().second, -0.33, 1e-6);
}

TEST_F(HardwareTest, FrontReversedEncodersAgreeWithTheCommands)
{
  bring_up(front_reversed_info());
  state->snapshot.latest = ticks(100, 100, state->now);
  ASSERT_EQ(hw.on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  state->snapshot.previous = state->snapshot.latest;
  state->snapshot.latest = ticks(90, 59, state->now + milliseconds(41));  // -10, -41
  state->snapshot.encoder_samples = 2;
  state->now += milliseconds(41);
  ASSERT_EQ(read(), return_type::OK);
  EXPECT_NEAR(state_value("left_wheel_joint/position"), 41 * 2 * kPi / 1000, 1e-9);
  EXPECT_NEAR(state_value("right_wheel_joint/position"), 10 * 2 * kPi / 1000, 1e-9);
  EXPECT_NEAR(state_value("left_wheel_joint/velocity"), 2 * kPi, 1e-9);
  EXPECT_NEAR(state_value("right_wheel_joint/velocity"), 2 * kPi * 10 / 41, 1e-9);
}

TEST_F(HardwareTest, FrontReversedTurnsTheImuAxesButKeepsTheYawRate)
{
  bring_up(front_reversed_info());
  state->snapshot.latest = ticks(0, 0, state->now);
  ASSERT_EQ(hw.on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  sphero_rvr_core::streams::ImuData imu;
  imu.quaternion = {1.0, 0.0, 0.0, 0.0};
  imu.gyro_dps = {0.0, 0.0, 90.0};
  imu.accel_g = {0.5, 1.0, 1.0};
  state->snapshot.imu = sphero_rvr_core::TimedImu{imu, state->now};
  ASSERT_EQ(read(), return_type::OK);
  EXPECT_NEAR(state_value("imu/angular_velocity.z"), kPi / 2, 1e-9);
  // RVR +y maps to base -x; RVR +x maps to base +y.
  EXPECT_NEAR(state_value("imu/linear_acceleration.x"), -9.80665, 1e-9);
  EXPECT_NEAR(state_value("imu/linear_acceleration.y"), 0.5 * 9.80665, 1e-9);
  EXPECT_NEAR(state_value("imu/linear_acceleration.z"), 9.80665, 1e-9);
}

TEST_F(HardwareTest, InvalidFrontReversedFailsInit)
{
  HardwareInfo hi = info();
  hi.hardware_parameters["front_reversed"] = "maybe";
  EXPECT_EQ(hw.on_init(hi), CallbackReturn::ERROR);
}

TEST_F(HardwareTest, IoThreadPriorityIsPassedToTheDevice)
{
  HardwareInfo hi = info();
  hi.hardware_parameters["io_thread_priority"] = "60";
  bring_up(hi);
  EXPECT_EQ(state->params.io_thread_priority, 60);
}

TEST_F(HardwareTest, IoThreadPriorityDefaultsToNormalScheduling)
{
  bring_up();
  EXPECT_EQ(state->params.io_thread_priority, 0);
}

TEST_F(HardwareTest, OutOfRangeIoThreadPriorityFailsInit)
{
  HardwareInfo hi = info();
  hi.hardware_parameters["io_thread_priority"] = "120";
  EXPECT_EQ(hw.on_init(hi), CallbackReturn::ERROR);
}

TEST_F(HardwareTest, RefusedIoThreadPriorityIsNotFatal)
{
  HardwareInfo hi = info();
  hi.hardware_parameters["io_thread_priority"] = "60";
  state->io_realtime = false;
  ASSERT_EQ(hw.on_init(hi), CallbackReturn::SUCCESS);
  EXPECT_EQ(hw.on_configure(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
}

TEST(PluginExport, ResourceManagerLoadsThePluginFromUrdf)
{
  const std::string urdf = R"(<?xml version="1.0"?>
<robot name="rvr">
  <link name="base_link"/>
  <link name="left_wheel_link"/>
  <link name="right_wheel_link"/>
  <joint name="left_wheel_joint" type="continuous">
    <parent link="base_link"/><child link="left_wheel_link"/><axis xyz="0 1 0"/>
  </joint>
  <joint name="right_wheel_joint" type="continuous">
    <parent link="base_link"/><child link="right_wheel_link"/><axis xyz="0 1 0"/>
  </joint>
  <ros2_control name="rvr" type="system">
    <hardware>
      <plugin>sphero_rvr_hardware/RvrSystemHardware</plugin>
      <param name="ticks_per_revolution">1610.6</param>
      <param name="wheel_radius">0.033</param>
    </hardware>
    <joint name="left_wheel_joint">
      <param name="side">left</param>
      <command_interface name="velocity"/>
      <state_interface name="position"/><state_interface name="velocity"/>
    </joint>
    <joint name="right_wheel_joint">
      <param name="side">right</param>
      <command_interface name="velocity"/>
      <state_interface name="position"/><state_interface name="velocity"/>
    </joint>
  </ros2_control>
</robot>)";
  hardware_interface::ResourceManager rm(urdf);
  EXPECT_TRUE(rm.command_interface_exists("left_wheel_joint/velocity"));
  EXPECT_TRUE(rm.state_interface_exists("right_wheel_joint/position"));
}
