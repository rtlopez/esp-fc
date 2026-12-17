#if defined(ESPFC_SITL)

#include "GyroSitl.hpp"
#include "Device/Sitl/SensorConvert.hpp"
#include "Device/Sitl/NullBus.hpp"
#include "Hal/Sitl.hpp"

namespace Espfc::Device::Gyro {

int GyroSitl::begin(Hal::BusDevice* bus)
{
  return begin(bus, 0);
}

int GyroSitl::begin(Hal::BusDevice* bus, uint8_t addr)
{
  setBus(&Sitl::NullBus::instance(), 0);
  return 1;
}

GyroDeviceType GyroSitl::getType() const
{
  return GYRO_ICM42688;
}

int GyroSitl::readGyro(VectorInt16& v)
{
  Sitl::convertGyro(Hal::Sitl::state(), v);
  return 1;
}

int GyroSitl::readAccel(VectorInt16& v)
{
  Sitl::convertAccel(Hal::Sitl::state(), v);
  return 1;
}

void GyroSitl::setDLPFMode(uint8_t mode) {}

int GyroSitl::getRate() const
{
  return 1000;
}

void GyroSitl::setRate(int rate) {}

bool GyroSitl::testConnection()
{
  return true;
}

} // namespace Espfc::Device::Gyro

#endif
