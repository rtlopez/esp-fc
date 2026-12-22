#include "Device/Baro/BaroBMP085.hpp"
#include "Device/Baro/BaroBMP280.hpp"
#include "MockBusDevice.hpp"
#include <ArduinoFake.h>
#include <cmath>
#include <platform.h>
#include <unity.h>

using namespace fakeit;
using namespace Espfc;
using namespace Hal;
using namespace Espfc::Device::Baro;

void test_baro_bmp280_caches_whoami()
{
  MockBusDevice bus;
  bus.readRegs[0xD0] = 0x58;
  BaroBMP280 dev;
  dev.setBus(&bus, 0x76);

  TEST_ASSERT_TRUE(dev.testConnection());

  const auto chipId = dev.getChipId();
  TEST_ASSERT_TRUE(chipId.has_value());
  TEST_ASSERT_EQUAL_HEX8(0x58, chipId.value());
}

static void setUpBmp085(MockBusDevice& bus, BaroBMP085& dev)
{
  Fake(Method(ArduinoFake(), delay));
  bus.readRegs[0xD0] = 0x55;
  bus.readRegs[0xF6] = 0x12; // raw value, non zero
  bus.readRegs[0xF7] = 0x34;
  bus.readRegs[0xF8] = 0x56;
  TEST_ASSERT_EQUAL_INT(1, dev.begin(&bus, 0x77)); // all calibration coefficients are zero
}

void test_baro_bmp085_zero_temperature_divisor_returns_nan()
{
  MockBusDevice bus;
  BaroBMP085 dev;
  setUpBmp085(bus, dev);

  TEST_ASSERT_TRUE(std::isnan(dev.readTemperature()));
}

void test_baro_bmp085_zero_pressure_divisor_returns_nan()
{
  MockBusDevice bus;
  BaroBMP085 dev;
  setUpBmp085(bus, dev);
  dev.setMode(BARO_MODE_PRESS);

  TEST_ASSERT_TRUE(std::isnan(dev.readPressure()));
}

void test_baro_device_get_name()
{
  using Espfc::Device::BaroDevice;
  TEST_ASSERT_EQUAL_STRING("AUTO", BaroDevice::getName(BARO_DEFAULT));
  TEST_ASSERT_EQUAL_STRING("NONE", BaroDevice::getName(BARO_NONE));
  TEST_ASSERT_EQUAL_STRING("VIRTUAL", BaroDevice::getName(BARO_VIRTUAL));
  TEST_ASSERT_EQUAL_STRING("?", BaroDevice::getName(BARO_MAX));
}

int main(int argc, char** argv)
{
  UNITY_BEGIN();
  RUN_TEST(test_baro_bmp280_caches_whoami);
  RUN_TEST(test_baro_bmp085_zero_temperature_divisor_returns_nan);
  RUN_TEST(test_baro_bmp085_zero_pressure_divisor_returns_nan);
  RUN_TEST(test_baro_device_get_name);
  return UNITY_END();
}
