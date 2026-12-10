#include "Hal/Board.hpp"
#include <cstdlib>

namespace Hal {

#if defined(UNIT_TEST)
static AbortHandler abortHandler = nullptr;

void setAbortHandler(AbortHandler handler)
{
  abortHandler = handler;
}
#endif

void abort(const char* msg)
{
  (void)msg;
#if defined(UNIT_TEST)
  if (abortHandler) abortHandler(msg);
#endif
  std::abort();
}

bool isUnexpectedReset(ResetReason reason)
{
  switch (reason)
  {
    case ResetReason::SOFTWARE:
    case ResetReason::WATCHDOG:
    case ResetReason::PANIC:
      return true;
    default:
      return false;
  }
}

} // namespace Hal