#pragma once

#if defined(ESPFC_SITL)

#include <cstdint>

namespace Hal::Sitl {

// timerfd based periodic timer, fd is readable on each period
class PeriodicTimer
{
public:
  PeriodicTimer() = default;
  PeriodicTimer(const PeriodicTimer&) = delete;
  PeriodicTimer& operator=(const PeriodicTimer&) = delete;
  ~PeriodicTimer();

  bool begin(uint32_t rateHz);
  void end();
  int fd() const
  {
    return _fd;
  }
  /// @brief consume expirations
  /// @return number of periods elapsed since last call, 0 if none
  uint64_t read();

private:
  int _fd = -1;
};

} // namespace Hal::Sitl

#endif
