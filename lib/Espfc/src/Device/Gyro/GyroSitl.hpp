#pragma once

#if defined(ESPFC_SITL)

#include "Device/GyroDevice.hpp"

namespace Espfc::Device::Gyro {

// virtual gyro and accelerometer fed by the simulator, no bus
class GyroSitl : public GyroDevice
{
public:
  int begin(Hal::BusDevice* bus) override;
  int begin(Hal::BusDevice* bus, uint8_t addr) override;

  GyroDeviceType getType() const override;

  int readGyro(VectorInt16& v) override;
  int readAccel(VectorInt16& v) override;

  void setDLPFMode(uint8_t mode) override;
  int getRate() const override;
  void setRate(int rate) override;
  bool testConnection() override;
};

} // namespace Espfc::Device::Gyro

#endif
