#include "Sensor/BaroSensor.hpp"
#include "Sensor/VoltageSensor.hpp"
#include <ArduinoFake.h>
#include <platform.h>
#include <unity.h>

using namespace fakeit;
using namespace Espfc;
using namespace Espfc::Sensor;

void setUpBattery(Model& model)
{
  model.state.battery.rawVoltage = 2000;
  model.state.battery.voltageUnfiltered = 12.4f;
  model.state.battery.voltage = 12.4f;
  model.state.battery.cellVoltage = 4.1f;
  model.state.battery.percentage = 90.0f;
  model.state.battery.cells = 3;
  model.state.battery.rawCurrent = 1000;
  model.state.battery.currentUnfiltered = 5.5f;
  model.state.battery.current = 5.5f;
}

class FakeBaro : public Device::BaroDevice
{
public:
  int begin(Hal::BusDevice*) override { return 1; }
  int begin(Hal::BusDevice*, uint8_t) override { return 1; }
  DeviceType getType() const override { return BARO_BMP280; }
  float readTemperature() override { return temperature; }
  float readPressure() override { return pressure; }
  int getDelay(BaroDeviceMode) const override { return 0; }
  void setMode(BaroDeviceMode) override {}
  bool testConnection() override { return true; }

  float temperature = 20.0f;
  float pressure = 101325.0f;
};

static void setUpBaro(Model& model, FakeBaro& baro, Sensor::BaroSensor& sensor)
{
  When(Method(ArduinoFake(), micros)).AlwaysReturn(0);
  When(Method(ArduinoFake(), millis)).AlwaysReturn(0);
  model.state.gyro.timer.setRate(1000);
  model.state.baro.dev = &baro;
  model.state.baro.present = true;
  model.config.baro.dev = BARO_BMP280;
  TEST_ASSERT_EQUAL_INT(1, sensor.begin());
}

// init -> temperature -> pressure
static void baroCycle(Sensor::BaroSensor& sensor)
{
  sensor.read();
  sensor.read();
  sensor.read();
}

void test_baro_sensor_nan_keeps_previous_values()
{
  Model model;
  FakeBaro baro;
  Sensor::BaroSensor sensor(model);
  setUpBaro(model, baro, sensor);

  baro.temperature = 25.0f;
  baro.pressure = 100000.0f;
  baroCycle(sensor);
  const auto before = model.state.baro;
  TEST_ASSERT_TRUE(std::isfinite(before.temperature));
  TEST_ASSERT_TRUE(std::isfinite(before.pressure));
  TEST_ASSERT_TRUE(std::isfinite(before.altitude));

  baro.temperature = NAN;
  baro.pressure = NAN;
  sensor.read();
  sensor.read();

  const auto& after = model.state.baro;
  TEST_ASSERT_EQUAL_FLOAT(before.temperature, after.temperature);
  TEST_ASSERT_EQUAL_FLOAT(before.temperatureRaw, after.temperatureRaw);
  TEST_ASSERT_EQUAL_FLOAT(before.pressure, after.pressure);
  TEST_ASSERT_EQUAL_FLOAT(before.pressureRaw, after.pressureRaw);
  TEST_ASSERT_EQUAL_FLOAT(before.altitude, after.altitude);
  TEST_ASSERT_EQUAL_FLOAT(before.vario, after.vario);
}

void test_baro_sensor_recovers_after_nan()
{
  Model model;
  FakeBaro baro;
  Sensor::BaroSensor sensor(model);
  setUpBaro(model, baro, sensor);

  baro.temperature = NAN;
  baro.pressure = NAN;
  baroCycle(sensor);
  baroCycle(sensor);

  baro.temperature = 22.0f;
  baro.pressure = 100500.0f;
  for (int i = 0; i < 50; i++)
  {
    sensor.read();
    sensor.read();
  }

  TEST_ASSERT_TRUE(std::isfinite(model.state.baro.temperature));
  TEST_ASSERT_TRUE(std::isfinite(model.state.baro.pressure));
  TEST_ASSERT_TRUE(std::isfinite(model.state.baro.altitude));
  TEST_ASSERT_TRUE(std::isfinite(model.state.baro.vario));
}

void test_voltage_sensor_adc_change_reset_disabled()
{
  Model model;
  VoltageSensor sensor(model);
  setUpBattery(model);
  model.config.vbat.source = VBAT_SOURCE_NONE;
  model.config.ibat.source = IBAT_SOURCE_NONE;

  sensor.reload(MODEL_CHANGE_ADC);

  TEST_ASSERT_EQUAL_INT16(0, model.state.battery.rawVoltage);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, model.state.battery.voltageUnfiltered);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, model.state.battery.voltage);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, model.state.battery.cellVoltage);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, model.state.battery.percentage);
  TEST_ASSERT_EQUAL_INT8(0, model.state.battery.cells);
  TEST_ASSERT_EQUAL_INT16(0, model.state.battery.rawCurrent);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, model.state.battery.currentUnfiltered);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, model.state.battery.current);
}

void test_voltage_sensor_adc_change_keep_enabled()
{
  Model model;
  VoltageSensor sensor(model);
  setUpBattery(model);
  model.config.vbat.source = VBAT_SOURCE_ADC;
  model.config.ibat.source = IBAT_SOURCE_ADC;

  sensor.reload(MODEL_CHANGE_ADC);

  TEST_ASSERT_EQUAL_INT16(2000, model.state.battery.rawVoltage);
  TEST_ASSERT_EQUAL_FLOAT(12.4f, model.state.battery.voltage);
  TEST_ASSERT_EQUAL_INT8(3, model.state.battery.cells);
  TEST_ASSERT_EQUAL_INT16(1000, model.state.battery.rawCurrent);
  TEST_ASSERT_EQUAL_FLOAT(5.5f, model.state.battery.current);
  TEST_ASSERT_EQUAL_INT8(50, model.state.battery.samples); // cell count redetection
}

void test_voltage_sensor_adc_change_mixed()
{
  Model model;
  VoltageSensor sensor(model);
  setUpBattery(model);
  model.config.vbat.source = VBAT_SOURCE_ADC;
  model.config.ibat.source = IBAT_SOURCE_NONE;

  sensor.reload(MODEL_CHANGE_ADC);

  TEST_ASSERT_EQUAL_FLOAT(12.4f, model.state.battery.voltage);
  TEST_ASSERT_EQUAL_INT16(0, model.state.battery.rawCurrent);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, model.state.battery.current);
}

int main(int argc, char** argv)
{
  UNITY_BEGIN();
  RUN_TEST(test_baro_sensor_nan_keeps_previous_values);
  RUN_TEST(test_baro_sensor_recovers_after_nan);
  RUN_TEST(test_voltage_sensor_adc_change_reset_disabled);
  RUN_TEST(test_voltage_sensor_adc_change_keep_enabled);
  RUN_TEST(test_voltage_sensor_adc_change_mixed);

  return UNITY_END();
}
