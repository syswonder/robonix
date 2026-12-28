#pragma once

#include <string>

namespace moveit_compat {
// Resolve the spelling provided by the installed MoveIt via argument-dependent lookup.
template <typename T>
auto describe(const T& code, int) -> decltype(std::string(errorCodeToString(code))) {
  return std::string(errorCodeToString(code));
}

template <typename T>
auto describe(const T& code, long) -> decltype(std::string(error_code_to_string(code))) {
  return std::string(error_code_to_string(code));
}

template <typename T>
std::string describe(const T& code, ...) {
  return std::to_string(code.val);
}

template <typename T>
std::string to_string(const T& code) {
  return describe(code, 0);
}
}  // namespace moveit_compat
