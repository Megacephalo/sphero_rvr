// Copyright (c) 2026 Charly Huang. MIT License.
#include "sphero_rvr_core/bytes.hpp"

#include <cstring>
#include <string>

namespace sphero_rvr_core
{

ByteWriter & ByteWriter::u8(uint8_t v)
{
  bytes_.push_back(v);
  return *this;
}

ByteWriter & ByteWriter::u16(uint16_t v)
{
  return u8(static_cast<uint8_t>(v >> 8)).u8(static_cast<uint8_t>(v));
}

ByteWriter & ByteWriter::u32(uint32_t v)
{
  return u16(static_cast<uint16_t>(v >> 16)).u16(static_cast<uint16_t>(v));
}

ByteWriter & ByteWriter::i8(int8_t v) {return u8(static_cast<uint8_t>(v));}
ByteWriter & ByteWriter::i16(int16_t v) {return u16(static_cast<uint16_t>(v));}
ByteWriter & ByteWriter::i32(int32_t v) {return u32(static_cast<uint32_t>(v));}

ByteWriter & ByteWriter::f32(float v)
{
  uint32_t bits = 0;
  static_assert(sizeof(bits) == sizeof(v), "float must be 32-bit IEEE-754");
  std::memcpy(&bits, &v, sizeof(bits));
  return u32(bits);
}

ByteWriter & ByteWriter::raw(const std::vector<uint8_t> & data)
{
  bytes_.insert(bytes_.end(), data.begin(), data.end());
  return *this;
}

ByteReader::ByteReader(const std::vector<uint8_t> & data, std::size_t offset)
: data_(data), pos_(offset) {}

Result<uint32_t> ByteReader::read(std::size_t width)
{
  if (remaining() < width) {
    return make_error(
      ErrorCode::kOutOfRange, "need " + std::to_string(width) + " bytes, have " +
      std::to_string(remaining()));
  }
  uint32_t v = 0;
  for (std::size_t i = 0; i < width; ++i) {
    v = (v << 8) | data_[pos_ + i];
  }
  pos_ += width;
  return v;
}

namespace
{
template<typename T>
Result<T> narrow(Result<uint32_t> r)
{
  if (!r.ok()) {return r.error();}
  return static_cast<T>(r.value());
}
}  // namespace

Result<uint8_t> ByteReader::u8() {return narrow<uint8_t>(read(1));}
Result<uint16_t> ByteReader::u16() {return narrow<uint16_t>(read(2));}
Result<uint32_t> ByteReader::u32() {return read(4);}
Result<int8_t> ByteReader::i8() {return narrow<int8_t>(read(1));}
Result<int16_t> ByteReader::i16() {return narrow<int16_t>(read(2));}
Result<int32_t> ByteReader::i32() {return narrow<int32_t>(read(4));}

Result<float> ByteReader::f32()
{
  auto r = read(4);
  if (!r.ok()) {return r.error();}
  float v = 0.0F;
  const uint32_t bits = r.value();
  std::memcpy(&v, &bits, sizeof(v));
  return v;
}

}  // namespace sphero_rvr_core
