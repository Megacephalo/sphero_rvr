// Copyright (c) 2026 Charly Huang. MIT License.
#pragma once

#include <chrono>

namespace sphero_rvr_core
{

using TimePoint = std::chrono::steady_clock::time_point;

/// Injectable monotonic clock.
class Clock
{
public:
  virtual ~Clock() = default;
  virtual TimePoint now() const = 0;
};

class SteadyClock : public Clock
{
public:
  TimePoint now() const override {return std::chrono::steady_clock::now();}
};

}  // namespace sphero_rvr_core
