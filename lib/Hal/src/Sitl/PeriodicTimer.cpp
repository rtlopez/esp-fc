#if defined(ESPFC_SITL)

#include "PeriodicTimer.hpp"
#include <sys/timerfd.h>
#include <unistd.h>

namespace Hal::Sitl {

PeriodicTimer::~PeriodicTimer()
{
  end();
}

bool PeriodicTimer::begin(uint32_t rateHz)
{
  end();
  if (!rateHz) return false;

  _fd = ::timerfd_create(CLOCK_MONOTONIC, TFD_NONBLOCK | TFD_CLOEXEC);
  if (_fd < 0) return false;

  const long periodNs = 1000000000L / rateHz;
  itimerspec spec = {};
  spec.it_interval.tv_sec = periodNs / 1000000000L;
  spec.it_interval.tv_nsec = periodNs % 1000000000L;
  spec.it_value = spec.it_interval;
  if (::timerfd_settime(_fd, 0, &spec, nullptr) < 0)
  {
    end();
    return false;
  }
  return true;
}

void PeriodicTimer::end()
{
  if (_fd >= 0) ::close(_fd);
  _fd = -1;
}

uint64_t PeriodicTimer::read()
{
  uint64_t expirations = 0;
  if (_fd < 0 || ::read(_fd, &expirations, sizeof(expirations)) != static_cast<ssize_t>(sizeof(expirations)))
  {
    return 0;
  }
  return expirations;
}

} // namespace Hal::Sitl

#endif
