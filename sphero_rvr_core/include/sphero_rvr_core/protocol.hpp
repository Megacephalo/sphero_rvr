// Copyright (c) 2026 Charly Huang. MIT License.
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "sphero_rvr_core/result.hpp"

namespace sphero_rvr_core::protocol
{

constexpr uint8_t kSop = 0x8D;
constexpr uint8_t kEop = 0xD8;
constexpr uint8_t kEsc = 0xAB;

// Header flag bits.
constexpr uint8_t kIsResponse = 0x01;
constexpr uint8_t kRequestsResponse = 0x02;
constexpr uint8_t kRequestsResponseIfError = 0x04;
constexpr uint8_t kIsActivity = 0x08;
constexpr uint8_t kHasTarget = 0x10;
constexpr uint8_t kHasSource = 0x20;
constexpr uint8_t kHasMoreFlags = 0x80;

/// One Sphero API v2 packet (unescaped, without SOP/EOP/checksum).
struct Packet
{
  uint8_t flags = 0;
  std::optional<uint8_t> target;
  std::optional<uint8_t> source;
  uint8_t did = 0;
  uint8_t cid = 0;
  uint8_t seq = 0;
  std::optional<uint8_t> error;  ///< present on responses
  std::vector<uint8_t> payload;

  bool is_response() const {return (flags & kIsResponse) != 0;}
  bool operator==(const Packet & other) const;
};

/// Complement of the low byte of the sum of an unescaped body.
uint8_t checksum(const std::vector<uint8_t> & body);

std::vector<uint8_t> escape(const std::vector<uint8_t> & data);
Result<std::vector<uint8_t>> unescape(const std::vector<uint8_t> & data);

/// Framed, escaped bytes ready to write to the wire.
std::vector<uint8_t> encode(const Packet & packet);

}  // namespace sphero_rvr_core::protocol
