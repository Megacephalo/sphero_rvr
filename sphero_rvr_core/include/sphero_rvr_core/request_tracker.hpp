// Copyright (c) 2026 Charly Huang. MIT License.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "sphero_rvr_core/clock.hpp"
#include "sphero_rvr_core/protocol.hpp"
#include "sphero_rvr_core/result.hpp"

namespace sphero_rvr_core
{

/// Allocates sequence numbers and matches responses to pending requests by (did, cid, seq).
/// Not thread-safe; the client guards it with its own mutex.
class RequestTracker
{
public:
  /// Reserve a free sequence number (searching forward from the last one, wrapping at 255).
  /// A fire-and-forget slot frees itself on response or expiry and never yields an outcome.
  Result<uint8_t> begin(uint8_t did, uint8_t cid, TimePoint deadline, bool fire_and_forget = false);

  /// Complete the matching pending request; returns false if none matches.
  bool complete(const protocol::Packet & response);

  /// Fail every pending request whose deadline is at or before `now` with a timeout.
  void expire(TimePoint now);

  /// Remove and return the outcome of a finished request; nullopt while still pending.
  std::optional<Result<protocol::Packet>> take(uint8_t seq);

  /// Drop a request without waiting for its outcome.
  void cancel(uint8_t seq);

  std::size_t pending() const;

private:
  struct Slot
  {
    bool used = false;
    bool discard = false;
    uint8_t did = 0;
    uint8_t cid = 0;
    TimePoint deadline;
    std::optional<Result<protocol::Packet>> outcome;
  };

  std::array<Slot, 256> slots_{};
  uint8_t next_ = 0;
};

}  // namespace sphero_rvr_core
