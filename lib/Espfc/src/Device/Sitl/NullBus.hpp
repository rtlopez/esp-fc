#pragma once

#include "Hal/BusDevice.hpp"

namespace Espfc::Device::Sitl {

// placeholder bus for virtual devices, the firmware expects every device to have one
class NullBus : public Hal::BusDevice
{
public:
  Hal::BusType getType() const override
  {
    return Hal::BUS_NONE;
  }

  int8_t read(uint8_t devAddr, uint8_t regAddr, uint8_t length, uint8_t* data) override
  {
    return 0;
  }

  int8_t readFast(uint8_t devAddr, uint8_t regAddr, uint8_t length, uint8_t* data) override
  {
    return 0;
  }

  bool write(uint8_t devAddr, uint8_t regAddr, uint8_t length, const uint8_t* data) override
  {
    return false;
  }

  static NullBus& instance()
  {
    static NullBus bus;
    return bus;
  }
};

} // namespace Espfc::Device::Sitl
