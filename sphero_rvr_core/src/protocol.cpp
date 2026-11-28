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

Result<Packet> parse_body(const std::vector<uint8_t> & body)
{
  if (body.size() < 5) {
    return make_error(ErrorCode::kUnsupportedHeader, "truncated header");
  }
  const std::size_t end = body.size() - 1;  // exclude checksum
  Packet p;
  p.flags = body[0];
  if (p.flags & kHasMoreFlags) {
    return make_error(ErrorCode::kUnsupportedHeader, "extended flags are not supported");
  }
  std::size_t i = 1;
  const std::size_t needed = 1 + ((p.flags & kHasTarget) ? 1 : 0) +
    ((p.flags & kHasSource) ? 1 : 0) + 3 + ((p.flags & kIsResponse) ? 1 : 0);
  if (end < needed) {
    return make_error(ErrorCode::kUnsupportedHeader, "truncated header");
  }
  if (p.flags & kHasTarget) {p.target = body[i++];}
  if (p.flags & kHasSource) {p.source = body[i++];}
  p.did = body[i++];
  p.cid = body[i++];
  p.seq = body[i++];
  if (p.flags & kIsResponse) {p.error = body[i++];}
  p.payload.assign(body.begin() + static_cast<std::ptrdiff_t>(i),
    body.begin() + static_cast<std::ptrdiff_t>(end));
  return p;
}

std::string error_name(uint8_t code)
{
  static const char * const kNames[] = {
    "success", "bad_did", "bad_cid", "not_yet_implemented", "restricted", "bad_data_length",
    "failed", "bad_data_value", "busy", "bad_tid", "target_unavailable"};
  if (code < sizeof(kNames) / sizeof(kNames[0])) {return kNames[code];}
  static const char kHex[] = "0123456789abcdef";
  return std::string("unknown(0x") + kHex[code >> 4] + kHex[code & 0x0F] + ")";
}

FrameDecoder::FrameDecoder(std::size_t max_frame_length)
: max_frame_length_(max_frame_length) {}

std::vector<Packet> FrameDecoder::feed(const uint8_t * data, std::size_t size)
{
  std::vector<Packet> out;
  for (std::size_t k = 0; k < size; ++k) {
    const uint8_t b = data[k];
    if (b == kSop) {
      if (in_frame_) {++framing_errors_;}
      in_frame_ = true;
      buffer_.clear();
    } else if (!in_frame_) {
      continue;
    } else if (b == kEop) {
      finish(out);
      in_frame_ = false;
    } else {
      buffer_.push_back(b);
      if (buffer_.size() > max_frame_length_) {
        ++framing_errors_;
        in_frame_ = false;
      }
    }
  }
  return out;
}

void FrameDecoder::finish(std::vector<Packet> & out)
{
  auto body = unescape(buffer_);
  if (!body.ok() || body.value().size() < 5) {
    ++framing_errors_;
    return;
  }
  const auto & bytes = body.value();
  const unsigned sum = std::accumulate(bytes.begin(), bytes.end(), 0U);
  if ((sum & 0xFFU) != 0xFFU) {
    ++checksum_errors_;
    return;
  }
  auto packet = parse_body(bytes);
  if (!packet.ok()) {
    ++header_errors_;
    return;
  }
  out.push_back(std::move(packet).value());
}

}  // namespace sphero_rvr_core::protocol
