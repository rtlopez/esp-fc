#pragma once

#if defined(ESPFC_SITL)

#include "Device/BaroDevice.hpp"

namespace Espfc::Device::Baro {

// virtual barometer fed by the simulator, no bus
class BaroSitl : public BaroDevice
{
public:
  int begin(Hal::BusDevice* bus) override;
  int begin(Hal::BusDevice* bus, uint8_t addr) override;

  BaroDeviceType getType() const override;

  float readTemperature() override;
  float readPressure() override;
  int getDelay(BaroDeviceMode mode) const override;
  void setMode(BaroDeviceMode mode) override;

  bool testConnection() override;
};

} // namespace Espfc::Device::Baro

#endif
