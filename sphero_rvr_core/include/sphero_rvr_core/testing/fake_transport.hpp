// Copyright (c) 2026 Charly Huang. MIT License.
#pragma once

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <utility>
#include <vector>

#include "sphero_rvr_core/transport.hpp"

namespace sphero_rvr_core::testing
{

/// Thread-safe in-memory transport for unit tests.
///
/// Bytes pushed with push_rx() are returned by read(); everything written is recorded.
/// An optional on_write hook lets a test emulate the robot (e.g. answer each request).
class FakeTransport : public Transport
{
public:
  using WriteHook = std::function<void(const std::vector<uint8_t> &)>;

  Status open() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (fail_open_) {return make_error(ErrorCode::kNotFound, "fake open failure");}
    open_ = true;
    return ok_status();
  }

  void close() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    open_ = false;
    cv_.notify_all();
  }

  bool is_open() const override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return open_;
  }

  Status write(const std::vector<uint8_t> & data) override
  {
    WriteHook hook;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!open_) {return make_error(ErrorCode::kNotConnected, "fake transport closed");}
      written_.insert(written_.end(), data.begin(), data.end());
      hook = on_write_;
    }
    if (hook) {hook(data);}
    return ok_status();
  }

  Result<std::vector<uint8_t>> read(std::chrono::milliseconds timeout) override
  {
    std::unique_lock<std::mutex> lock(mutex_);
    cv_.wait_for(lock, timeout, [this] {return !rx_.empty() || io_error_ || !open_;});
    if (io_error_) {
      open_ = false;
      return make_error(ErrorCode::kIo, "fake I/O error");
    }
    std::vector<uint8_t> out;
    out.swap(rx_);
    return out;
  }

  // --- test controls ---
  void push_rx(const std::vector<uint8_t> & data)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    rx_.insert(rx_.end(), data.begin(), data.end());
    cv_.notify_all();
  }

  void set_on_write(WriteHook hook)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    on_write_ = std::move(hook);
  }

  void fail_next_open(bool fail = true)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    fail_open_ = fail;
  }

  void inject_io_error()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    io_error_ = true;
    cv_.notify_all();
  }

  std::vector<uint8_t> written() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return written_;
  }

  void clear_written()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    written_.clear();
  }

private:
  mutable std::mutex mutex_;
  std::condition_variable cv_;
  bool open_ = false;
  bool fail_open_ = false;
  bool io_error_ = false;
  std::vector<uint8_t> rx_;
  std::vector<uint8_t> written_;
  WriteHook on_write_;
};

}  // namespace sphero_rvr_core::testing
