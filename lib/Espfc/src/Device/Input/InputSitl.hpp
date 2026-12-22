#pragma once

#include "Device/InputDevice.hpp"
#include "Hal/Sitl/Protocol.hpp"
#include <cstddef>
#include <cstdint>

namespace Espfc::Device::Input {

// rc channels delivered by the simulator side over UDP
class InputSitl : public InputDevice
{
public:
  struct Source
  {
    const Hal::Sitl::RcPacket& (*packet)();
    uint32_t (*count)();
    uint32_t (*ageMs)();
  };

  static constexpr uint32_t TIMEOUT_MS = 100;
  static constexpr uint32_t LOST_PERIOD_MS = 20;

  int begin(const Source& source);
  InputStatus update() override;
  uint16_t get(uint8_t i) const override;
  void get(uint16_t* data, size_t len) const override;
  size_t getChannelCount() const override;
  bool needAverage() const override;

private:
  Source _source = {};
  uint16_t _channels[Hal::Sitl::RC_CHANNEL_COUNT] = {};
  uint32_t _count = 0;
  uint32_t _lostSlot = 0;
  bool _received = false;
};

} // namespace Espfc::Device::Input
