// Copyright (c) 2026 Charly Huang. MIT License.
#pragma once

#include <atomic>
#include <chrono>

#include "sphero_rvr_core/clock.hpp"

namespace sphero_rvr_core::testing
{

/// Clock that only moves when advance() is called (thread-safe).
class FakeClock : public Clock
{
public:
  TimePoint now() const override {return TimePoint(std::chrono::nanoseconds(ns_.load()));}

  void advance(std::chrono::nanoseconds step) {ns_ += step.count();}
  void set(TimePoint t) {ns_ = t.time_since_epoch().count();}

private:
  // Start well after the epoch so "now - delta" never underflows in tests.
  std::atomic<std::chrono::nanoseconds::rep> ns_{1000LL * 1000000000LL};
};

}  // namespace sphero_rvr_core::testing
