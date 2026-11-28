// Copyright (c) 2026 Charly Huang. MIT License.
#include "sphero_rvr_core/rvr_client.hpp"

#include <pthread.h>
#include <sched.h>

#include <algorithm>
#include <string>
#include <utility>
#include <vector>

#include "sphero_rvr_core/commands.hpp"

namespace sphero_rvr_core
{

namespace c = commands;

namespace
{
constexpr std::size_t kIntervalWindow = 32;

double median(std::deque<double> values)
{
  std::sort(values.begin(), values.end());
  const std::size_t n = values.size();
  return n % 2 ? values[n / 2] : 0.5 * (values[n / 2 - 1] + values[n / 2]);
}
}  // namespace

RvrClient::RvrClient(Transport & transport, const Clock & clock, ClientConfig config)
: transport_(transport), clock_(clock), config_(config), layout_(streams::Layout::standard()) {}

RvrClient::~RvrClient()
{
  disconnect();
  stop_io_thread();
}

Status RvrClient::connect()
{
  if (connected_) {return ok_status();}
  if (config_.io_thread_priority < 0 || config_.io_thread_priority > 99) {
    return make_error(
      ErrorCode::kInvalidArgument, "io_thread_priority must be 0-99, got " +
      std::to_string(config_.io_thread_priority));
  }
  if (auto s = transport_.open(); !s.ok()) {return s;}
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_ = Snapshot{};
    intervals_.clear();
  }
  running_ = true;
  io_thread_ = std::thread([this] {io_loop();});
  io_handle_ = io_thread_.native_handle();
  if (config_.io_thread_priority > 0) {
    sched_param param{};
    param.sched_priority = config_.io_thread_priority;
    // A refusal (EPERM without an rtprio limit) is tolerated: the thread keeps SCHED_OTHER.
    (void)pthread_setschedparam(io_handle_, SCHED_FIFO, &param);
  }

  auto start = c::start_streaming(config_.stream_period_ms);
  if (!start.ok()) {
    stop_io_thread();
    transport_.close();
    return start.error();
  }
  const std::vector<protocol::Packet> sequence{
    c::wake(),
    c::set_command_timeout(config_.command_timeout_ms),
    c::enable_motor_stall_notify(true),
    c::enable_motor_fault_notify(true),
    c::configure_streaming(1, c::imu_slot()),
    c::configure_streaming(2, c::encoder_slot()),
    start.value(),
  };
  for (const auto & cmd : sequence) {
    auto r = request(cmd);
    if (!r.ok()) {
      stop_io_thread();
      transport_.close();
      return r.error();
    }
  }
  connected_ = true;
  return ok_status();
}

void RvrClient::disconnect()
{
  if (!connected_) {return;}
  connected_ = false;
  (void)send(c::drive_tank_si(0.0F, 0.0F, config_.max_speed_mps), true, nullptr);
  (void)request(c::stop_streaming());
  (void)request(c::clear_streaming());
  stop_io_thread();
  transport_.close();
}

Status RvrClient::drive_tank_si(float left_mps, float right_mps)
{
  if (!connected_) {return make_error(ErrorCode::kNotConnected, "RVR client not connected");}
  return send(c::drive_tank_si(left_mps, right_mps, config_.max_speed_mps), true, nullptr);
}

Status RvrClient::send(protocol::Packet command, bool fire_and_forget, uint8_t * seq_out)
{
  {
    std::lock_guard<std::mutex> lock(tracker_mutex_);
    auto seq = tracker_.begin(
      command.did, command.cid, clock_.now() + config_.request_timeout,
      fire_and_forget);
    if (!seq.ok()) {return seq.error();}
    command.seq = seq.value();
  }
  if (seq_out) {*seq_out = command.seq;}
  std::lock_guard<std::mutex> lock(write_mutex_);
  auto s = transport_.write(protocol::encode(command));
  last_send_ = clock_.now();
  if (!s.ok()) {
    std::lock_guard<std::mutex> tlock(tracker_mutex_);
    tracker_.cancel(command.seq);
  }
  return s;
}

Result<protocol::Packet> RvrClient::request(protocol::Packet command)
{
  uint8_t seq = 0;
  if (auto s = send(std::move(command), false, &seq); !s.ok()) {return s.error();}
  std::unique_lock<std::mutex> lock(tracker_mutex_);
  for (;;) {
    if (auto outcome = tracker_.take(seq)) {return std::move(*outcome);}
    if (!running_) {
      tracker_.cancel(seq);
      return make_error(ErrorCode::kNotConnected, "I/O thread stopped");
    }
    tracker_cv_.wait_for(lock, config_.read_timeout);
  }
}

int RvrClient::io_thread_priority() const
{
  if (!io_thread_.joinable()) {return 0;}
  int policy = 0;
  sched_param param{};
  if (pthread_getschedparam(io_handle_, &policy, &param) != 0 || policy != SCHED_FIFO) {
    return 0;
  }
  return param.sched_priority;
}

bool RvrClient::io_thread_realtime() const {return io_thread_priority() > 0;}

Snapshot RvrClient::snapshot() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  return state_;
}

void RvrClient::on_motor_stall(std::function<void(uint8_t, bool)> handler)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  stall_handler_ = std::move(handler);
}

void RvrClient::on_motor_fault(std::function<void(bool)> handler)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  fault_handler_ = std::move(handler);
}

void RvrClient::io_loop()
{
  protocol::FrameDecoder decoder;
  {
    std::lock_guard<std::mutex> lock(write_mutex_);
    last_send_ = clock_.now();
  }
  while (running_) {
    auto data = transport_.read(config_.read_timeout);
    if (!data.ok()) {
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        state_.io_error = true;
      }
      running_ = false;
      tracker_cv_.notify_all();
      return;
    }
    for (const auto & packet : decoder.feed(data.value())) {handle(packet);}
    {
      std::lock_guard<std::mutex> lock(tracker_mutex_);
      tracker_.expire(clock_.now());
    }
    tracker_cv_.notify_all();

    bool idle = false;
    {
      std::lock_guard<std::mutex> lock(write_mutex_);
      idle = clock_.now() - last_send_ >= config_.keep_alive;
    }
    if (wake_requested_.exchange(false) || idle) {
      (void)send(c::wake(), true, nullptr);
    }
  }
}

void RvrClient::handle(const protocol::Packet & packet)
{
  if (packet.is_response()) {
    std::lock_guard<std::mutex> lock(tracker_mutex_);
    tracker_.complete(packet);
    return;
  }
  handle_notification(packet);
}

void RvrClient::handle_notification(const protocol::Packet & n)
{
  const TimePoint now = clock_.now();
  if (n.did == c::kSensorDevice && n.cid == c::kStreamingDataNotify) {
    auto sample = layout_.decode(n);
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!sample.ok()) {
      ++state_.decode_errors;
      return;
    }
    if (sample.value().encoders) {
      if (state_.latest) {
        state_.previous = state_.latest;
        intervals_.push_back(std::chrono::duration<double>(now - state_.latest->received).count());
        if (intervals_.size() > kIntervalWindow) {intervals_.pop_front();}
        state_.median_interval_s = median(intervals_);
      }
      state_.latest = TimedTicks{*sample.value().encoders, now};
      ++state_.encoder_samples;
    }
    if (sample.value().imu) {state_.imu = TimedImu{*sample.value().imu, now};}
    return;
  }
  if (n.did == c::kPowerDevice && (n.cid == c::kWillSleepNotify || n.cid == c::kDidSleepNotify)) {
    wake_requested_ = true;
    return;
  }
  if (n.did == c::kDriveDevice && n.cid == c::kMotorStallNotify && n.payload.size() >= 2) {
    const uint8_t motor = n.payload[0];
    const bool triggered = n.payload[1] != 0;
    std::function<void(uint8_t, bool)> handler;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (motor < state_.stalled.size()) {state_.stalled[motor] = triggered;}
      handler = stall_handler_;
    }
    if (handler) {handler(motor, triggered);}
    return;
  }
  if (n.did == c::kDriveDevice && n.cid == c::kMotorFaultNotify && !n.payload.empty()) {
    const bool fault = n.payload[0] != 0;
    std::function<void(bool)> handler;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      state_.motor_fault = state_.motor_fault || fault;
      handler = fault_handler_;
    }
    if (handler) {handler(fault);}
  }
}

void RvrClient::stop_io_thread()
{
  running_ = false;
  tracker_cv_.notify_all();
  if (io_thread_.joinable()) {io_thread_.join();}
}

}  // namespace sphero_rvr_core
