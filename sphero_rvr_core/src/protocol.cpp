// Copyright (c) 2026 Charly Huang. MIT License.
#include "sphero_rvr_core/protocol.hpp"

#include <numeric>

namespace sphero_rvr_core::protocol
{

namespace
{
constexpr uint8_t kEscapedSop = 0x05;
constexpr uint8_t kEscapedEop = 0x50;
constexpr uint8_t kEscapedEsc = 0x23;

std::vector<uint8_t> body_of(const Packet & p)
{
  std::vector<uint8_t> body{p.flags};
  if (p.flags & kHasTarget) {body.push_back(p.target.value_or(0));}
  if (p.flags & kHasSource) {body.push_back(p.source.value_or(0));}
  body.push_back(p.did);
  body.push_back(p.cid);
  body.push_back(p.seq);
  if (p.flags & kIsResponse) {body.push_back(p.error.value_or(0));}
  body.insert(body.end(), p.payload.begin(), p.payload.end());
  return body;
}
}  // namespace

bool Packet::operator==(const Packet & o) const
{
  return flags == o.flags && target == o.target && source == o.source && did == o.did &&
         cid == o.cid && seq == o.seq && error == o.error && payload == o.payload;
}

uint8_t checksum(const std::vector<uint8_t> & body)
{
  const unsigned sum = std::accumulate(body.begin(), body.end(), 0U);
  return static_cast<uint8_t>(~sum & 0xFFU);
}

std::vector<uint8_t> escape(const std::vector<uint8_t> & data)
{
  std::vector<uint8_t> out;
  out.reserve(data.size());
  for (uint8_t b : data) {
    switch (b) {
      case kSop: out.insert(out.end(), {kEsc, kEscapedSop}); break;
      case kEop: out.insert(out.end(), {kEsc, kEscapedEop}); break;
      case kEsc: out.insert(out.end(), {kEsc, kEscapedEsc}); break;
      default: out.push_back(b);
    }
  }
  return out;
}

Result<std::vector<uint8_t>> unescape(const std::vector<uint8_t> & data)
{
  std::vector<uint8_t> out;
  out.reserve(data.size());
  for (std::size_t i = 0; i < data.size(); ++i) {
    if (data[i] != kEsc) {
      out.push_back(data[i]);
      continue;
    }
    if (++i >= data.size()) {
      return make_error(ErrorCode::kFraming, "escape byte at end of frame");
    }
    switch (data[i]) {
      case kEscapedSop: out.push_back(kSop); break;
      case kEscapedEop: out.push_back(kEop); break;
      case kEscapedEsc: out.push_back(kEsc); break;
      default: return make_error(ErrorCode::kFraming, "invalid escape sequence");
    }
  }
  return out;
}

std::vector<uint8_t> encode(const Packet & packet)
{
  std::vector<uint8_t> body = body_of(packet);
  body.push_back(checksum(body));
  std::vector<uint8_t> frame{kSop};
  const std::vector<uint8_t> escaped = escape(body);
  frame.insert(frame.end(), escaped.begin(), escaped.end());
  frame.push_back(kEop);
  return frame;
}

}  // namespace sphero_rvr_core::protocol
