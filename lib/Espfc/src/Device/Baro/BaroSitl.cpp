#if defined(ESPFC_SITL)

#include "BaroSitl.hpp"
#include "Device/Sitl/NullBus.hpp"
#include "Hal/Sitl.hpp"
#include <limits>

namespace Espfc::Device::Baro {

constexpr float SITL_TEMPERATURE = 15.0f;

int BaroSitl::begin(Hal::BusDevice* bus)
{
  return begin(bus, 0);
}

int BaroSitl::begin(Hal::BusDevice* bus, uint8_t addr)
{
  setBus(&Sitl::NullBus::instance(), 0);
  return 1;
}

BaroDeviceType BaroSitl::getType() const
{
  return BARO_VIRTUAL;
}

float BaroSitl::readTemperature()
{
  return SITL_TEMPERATURE;
}

float BaroSitl::readPressure()
{
  const double pressure = Hal::Sitl::state().pressure;
  return pressure > 0 ? static_cast<float>(pressure) : std::numeric_limits<float>::quiet_NaN();
}

int BaroSitl::getDelay(BaroDeviceMode mode) const
{
  switch (mode)
  {
    case BARO_MODE_TEMP:
      return 0;
    default:
      return 19500; // like BaroBMP280, gives 50 Hz update rate at 1 kHz gyro
  }
}

void BaroSitl::setMode(BaroDeviceMode mode) {}

bool BaroSitl::testConnection()
{
  return true;
}

} // namespace Espfc::Device::Baro

#endif
