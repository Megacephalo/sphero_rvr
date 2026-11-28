// Copyright (c) 2026 Charly Huang. MIT License.
#include "sphero_rvr_core/request_tracker.hpp"

#include <cstdio>
#include <string>

namespace sphero_rvr_core
{

namespace
{
std::string hex(uint8_t v)
{
  char buf[8];
  std::snprintf(buf, sizeof(buf), "0x%02x", v);
  return buf;
}
}  // namespace

Result<uint8_t> RequestTracker::begin(
  uint8_t did, uint8_t cid, TimePoint deadline,
  bool fire_and_forget)
{
  for (int i = 0; i < 256; ++i) {
    const auto seq = static_cast<uint8_t>(next_ + i);
    Slot & slot = slots_[seq];
    if (!slot.used) {
      slot = Slot{true, fire_and_forget, did, cid, deadline, std::nullopt};
      next_ = static_cast<uint8_t>(seq + 1);
      return seq;
    }
  }
  return make_error(ErrorCode::kOutOfRange, "all 256 sequence numbers are in flight");
}

bool RequestTracker::complete(const protocol::Packet & r)
{
  Slot & slot = slots_[r.seq];
  if (!slot.used || slot.outcome || slot.did != r.did || slot.cid != r.cid) {return false;}
  if (slot.discard) {
    slot = Slot{};
    return true;
  }
  const uint8_t code = r.error.value_or(0);
  if (code != 0) {
    slot.outcome = Result<protocol::Packet>(make_error(
        ErrorCode::kDevice, "DID " + hex(r.did) + " CID " + hex(r.cid) + ": " +
        protocol::error_name(code)));
  } else {
    slot.outcome = Result<protocol::Packet>(r);
  }
  return true;
}

void RequestTracker::expire(TimePoint now)
{
  for (Slot & slot : slots_) {
    if (slot.used && !slot.outcome && slot.deadline <= now) {
      if (slot.discard) {
        slot = Slot{};
        continue;
      }
      slot.outcome = Result<protocol::Packet>(make_error(
          ErrorCode::kTimeout, "no response to DID " + hex(slot.did) + " CID " + hex(slot.cid)));
    }
  }
}

std::optional<Result<protocol::Packet>> RequestTracker::take(uint8_t seq)
{
  Slot & slot = slots_[seq];
  if (!slot.used || !slot.outcome) {return std::nullopt;}
  auto outcome = std::move(slot.outcome);
  slot = Slot{};
  return outcome;
}

void RequestTracker::cancel(uint8_t seq) {slots_[seq] = Slot{};}

std::size_t RequestTracker::pending() const
{
  std::size_t n = 0;
  for (const Slot & slot : slots_) {n += slot.used ? 1 : 0;}
  return n;
}

}  // namespace sphero_rvr_core
