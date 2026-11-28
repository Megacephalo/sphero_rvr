// Copyright (c) 2026 Charly Huang. MIT License.
#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <optional>
#include <thread>

#include "sphero_rvr_core/clock.hpp"
#include "sphero_rvr_core/protocol.hpp"
#include "sphero_rvr_core/request_tracker.hpp"
#include "sphero_rvr_core/result.hpp"
#include "sphero_rvr_core/streams.hpp"
#include "sphero_rvr_core/transport.hpp"

namespace sphero_rvr_core
{

struct ClientConfig
{
  std::chrono::milliseconds request_timeout{250};
  uint16_t command_timeout_ms = 250;   ///< firmware stops the motors if commands cease
  uint16_t stream_period_ms = 33;      ///< requested; the firmware delivers ~40.8 ms
  float max_speed_mps = 1.5F;
  std::chrono::milliseconds keep_alive{1000};
  std::chrono::milliseconds read_timeout{10};
  int io_thread_priority = 0;          ///< 0: normal scheduling; 1-99: SCHED_FIFO priority
};

struct TimedTicks
{
  streams::EncoderTicks ticks;
  TimePoint received;
};

struct TimedImu
{
  streams::ImuData data;
  TimePoint received;
};

/// Latest robot state, copied out under a short lock.
struct Snapshot
{
  std::optional<TimedTicks> latest;
  std::optional<TimedTicks> previous;
  std::optional<TimedImu> imu;
  uint64_t encoder_samples = 0;
  std::optional<double> median_interval_s;
  std::array<bool, 2> stalled{false, false};
  bool motor_fault = false;
  bool io_error = false;
  std::size_t decode_errors = 0;
};

/// Talks to the RVR over a Transport. All serial reads happen on one background thread;
/// snapshot() never waits on serial I/O.
class RvrClient
{
public:
  RvrClient(Transport & transport, const Clock & clock, ClientConfig config = {});
  ~RvrClient();

  RvrClient(const RvrClient &) = delete;
  RvrClient & operator=(const RvrClient &) = delete;

  /// Open the transport, wake the robot, set the command timeout, enable motor notifications
  /// and start streaming. On any failure everything is torn down again.
  Status connect();

  /// Stop the motors, stop and clear streaming, then close the transport.
  void disconnect();

  bool connected() const {return connected_;}

  /// True if the I/O thread runs with SCHED_FIFO (requested and granted).
  bool io_thread_realtime() const;
  /// Current SCHED_FIFO priority of the I/O thread, or 0 if it is not real-time.
  int io_thread_priority() const;

  /// Non-blocking tank-drive command (m/s, clamped to max_speed_mps, NaN -> 0).
  Status drive_tank_si(float left_mps, float right_mps);

  /// Send a command and wait for its response (or a timeout / device error).
  Result<protocol::Packet> request(protocol::Packet command);

  Snapshot snapshot() const;

  void on_motor_stall(std::function<void(uint8_t motor, bool triggered)> handler);
  void on_motor_fault(std::function<void(bool is_fault)> handler);

private:
  Status send(protocol::Packet command, bool fire_and_forget, uint8_t * seq_out);
  void io_loop();
  void handle(const protocol::Packet & packet);
  void handle_notification(const protocol::Packet & packet);
  void stop_io_thread();

  Transport & transport_;
  const Clock & clock_;
  ClientConfig config_;
  streams::Layout layout_;

  std::thread io_thread_;
  std::thread::native_handle_type io_handle_{};
  std::atomic<bool> running_{false};
  std::atomic<bool> connected_{false};
  std::atomic<bool> wake_requested_{false};

  std::mutex write_mutex_;
  TimePoint last_send_;

  mutable std::mutex tracker_mutex_;
  std::condition_variable tracker_cv_;
  RequestTracker tracker_;

  mutable std::mutex state_mutex_;
  Snapshot state_;
  std::deque<double> intervals_;
  std::function<void(uint8_t, bool)> stall_handler_;
  std::function<void(bool)> fault_handler_;
};

}  // namespace sphero_rvr_core
