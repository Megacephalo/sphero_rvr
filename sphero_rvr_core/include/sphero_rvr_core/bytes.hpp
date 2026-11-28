// Copyright (c) 2026 Charly Huang. MIT License.
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "sphero_rvr_core/result.hpp"

namespace sphero_rvr_core
{

/// Appends big-endian fields to a byte buffer.
class ByteWriter
{
public:
  ByteWriter & u8(uint8_t v);
  ByteWriter & u16(uint16_t v);
  ByteWriter & u32(uint32_t v);
  ByteWriter & i8(int8_t v);
  ByteWriter & i16(int16_t v);
  ByteWriter & i32(int32_t v);
  ByteWriter & f32(float v);
  ByteWriter & raw(const std::vector<uint8_t> & data);

  const std::vector<uint8_t> & bytes() const {return bytes_;}

private:
  std::vector<uint8_t> bytes_;
};

/// Reads big-endian fields; a read that would pass the end fails without consuming bytes.
class ByteReader
{
public:
  explicit ByteReader(const std::vector<uint8_t> & data, std::size_t offset = 0);

  Result<uint8_t> u8();
  Result<uint16_t> u16();
  Result<uint32_t> u32();
  Result<int8_t> i8();
  Result<int16_t> i16();
  Result<int32_t> i32();
  Result<float> f32();

  std::size_t remaining() const {return data_.size() - pos_;}

private:
  Result<uint32_t> read(std::size_t width);

  const std::vector<uint8_t> & data_;
  std::size_t pos_;
};

}  // namespace sphero_rvr_core
