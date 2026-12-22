#pragma once

#if defined(ESPFC_SITL)

#include "Context.hpp"
#include "Hal/EscDriver.hpp"
#include "Hal/Sitl/Protocol.hpp"
#include <algorithm>
#include <cstddef>
#include <cstdint>

namespace Hal::Detail {

// sends motor outputs to the simulator, servo role is only recorded
class EscDriverImpl
{
public:
  EscDriverImpl()
  {
    reset();
  }

  bool begin(const EscConfig& conf)
  {
    reset();
    _role = conf.role;
    return true;
  }

  void end() {}

  bool attach(size_t channel, int pin, int pulse)
  {
    _pins[channel] = pin;
    _pulses[channel] = pulse;
    return true;
  }

  void write(size_t channel, int pulse)
  {
    _pulses[channel] = pulse;
  }

  void apply()
  {
    if (_role != ESC_ROLE_MOTOR) return;
    Sitl::MotorPacket packet = {};
    for (size_t i = 0; i < Sitl::MOTOR_COUNT; i++)
    {
      packet.motor[i] = _pins[i] < 0 ? 0.0f : std::clamp((_pulses[i] - PULSE_MIN) / PULSE_RANGE, 0.0f, 1.0f);
    }
    Sitl::getLink().sendMotors(packet);
  }

  int pin(size_t channel) const
  {
    return _pins[channel];
  }

  uint32_t telemetry(size_t channel) const
  {
    return 0;
  }

private:
  static constexpr int PULSE_MIN = 1000;
  static constexpr float PULSE_RANGE = 1000.0f;

  void reset()
  {
    for (size_t i = 0; i < EscDriver::CHANNEL_COUNT; i++)
    {
      _pins[i] = -1;
      _pulses[i] = PULSE_MIN;
    }
  }

  EscRole _role = ESC_ROLE_MOTOR;
  int _pins[EscDriver::CHANNEL_COUNT];
  int _pulses[EscDriver::CHANNEL_COUNT];
};

} // namespace Hal::Detail

#endif
