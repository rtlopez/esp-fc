#if defined(ESPFC_SITL)

#include "Hal/Time.hpp"
#include <chrono>
#include <thread>

namespace {

const auto startTime = std::chrono::steady_clock::now();

uint64_t elapsedUs()
{
  return std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - startTime).count();
}

} // namespace

extern "C" {

unsigned long micros()
{
  return static_cast<unsigned long>(elapsedUs());
}

unsigned long millis()
{
  return static_cast<unsigned long>(elapsedUs() / 1000);
}

void delay(unsigned long ms)
{
  std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}

void delayMicroseconds(unsigned int us)
{
  std::this_thread::sleep_for(std::chrono::microseconds(us));
}

} // extern "C"

#endif
