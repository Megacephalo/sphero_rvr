// Copyright (c) 2026 Charly Huang. MIT License.
#pragma once

#include <string>
#include <utility>
#include <variant>

namespace sphero_rvr_core
{

enum class ErrorCode
{
  kOutOfRange,
  kInvalidArgument,
  kFraming,
  kChecksum,
  kUnsupportedHeader,
  kTimeout,
  kDevice,
  kIo,
  kNotFound,
  kPermissionDenied,
  kNotConnected,
};

struct Error
{
  ErrorCode code;
  std::string message;
};

/// Value-or-error result; the core never throws across its public API.
template<typename T>
class Result
{
public:
  Result(T value)  // NOLINT(runtime/explicit): implicit success conversion is intended
  : data_(std::move(value)) {}
  Result(Error error)  // NOLINT(runtime/explicit)
  : data_(std::move(error)) {}

  bool ok() const {return std::holds_alternative<T>(data_);}
  explicit operator bool() const {return ok();}
  const T & value() const & {return std::get<T>(data_);}
  T && value() && {return std::get<T>(std::move(data_));}
  const Error & error() const {return std::get<Error>(data_);}

private:
  std::variant<T, Error> data_;
};

/// Result of an operation that produces no value.
using Status = Result<std::monostate>;

inline Status ok_status() {return Status(std::monostate{});}

inline Error make_error(ErrorCode code, std::string message)
{
  return Error{code, std::move(message)};
}

}  // namespace sphero_rvr_core
