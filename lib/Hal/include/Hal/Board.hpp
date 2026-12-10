#pragma once

#include <cstdint>

namespace Hal {

enum class ResetReason
{
  UNKNOWN,
  POWER_ON,
  EXTERNAL_RESET,
  SOFTWARE,
  WATCHDOG,
  PANIC,
  BROWNOUT,
  DEEP_SLEEP,
  OTHER,
};

class Board
{
public:
  static uint32_t getId0();
  static uint32_t getId1();
  static uint32_t getId2();

  static void reset();
  static ResetReason getResetReason();

  static uint32_t getCpuFreq();
  static uint32_t getFreeHeap();
};

bool isUnexpectedReset(ResetReason reason);

/// @brief Unrecoverable error, never returns. On unit tests the handler (if set) is called first.
[[noreturn]] void abort(const char* msg);

#if defined(UNIT_TEST)
using AbortHandler = void (*)(const char* msg);
/// @brief Set handler called by abort(), it must not return (e.g. longjmp). Pass nullptr to restore default.
void setAbortHandler(AbortHandler handler);
#endif

} // namespace Hal
