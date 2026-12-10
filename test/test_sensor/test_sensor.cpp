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

static void baroRun(Sensor::BaroSensor& sensor, int cycles)
{
  for (int i = 0; i < cycles; i++)
  {
    sensor.read(); // temperature
    sensor.read(); // pressure
  }
}

void test_baro_sensor_nan_holds_last_valid_sample()
{
  Model model;
  FakeBaro baro;
  Sensor::BaroSensor sensor(model);
  setUpBaro(model, baro, sensor);

  baro.temperature = 25.0f;
  baro.pressure = 100000.0f;
  sensor.read(); // init
  baroRun(sensor, 40);
  const auto before = model.state.baro;
  TEST_ASSERT_TRUE(std::isfinite(before.altitude));

  baro.temperature = NAN;
  baro.pressure = NAN;
  baroRun(sensor, 5);

  const auto& after = model.state.baro;
  TEST_ASSERT_EQUAL_FLOAT(before.temperatureRaw, after.temperatureRaw);
  TEST_ASSERT_EQUAL_FLOAT(before.pressureRaw, after.pressureRaw);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, before.temperature, after.temperature);
  TEST_ASSERT_FLOAT_WITHIN(1.0f, before.pressure, after.pressure);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, before.altitude, after.altitude);
  TEST_ASSERT_TRUE(std::fabs(after.vario) < 5.0f);
}

void test_baro_sensor_filter_keeps_converging_during_dropout()
{
  Model model;
  FakeBaro baro;
  Sensor::BaroSensor sensor(model);
  setUpBaro(model, baro, sensor);

  baro.pressure = 100000.0f;
  sensor.read(); // init
  baroRun(sensor, 40);

  baro.pressure = 99000.0f;
  baroRun(sensor, 1);
  TEST_ASSERT_TRUE(model.state.baro.pressure > 99000.0f + 1.0f); // filter did not settle yet

  baro.pressure = NAN;
  baroRun(sensor, 40);

  TEST_ASSERT_EQUAL_FLOAT(99000.0f, model.state.baro.pressureRaw);
  TEST_ASSERT_FLOAT_WITHIN(1.0f, 99000.0f, model.state.baro.pressure);
}

void test_baro_sensor_nan_before_first_valid_sample_is_ignored()
{
  Model model;
  FakeBaro baro;
  Sensor::BaroSensor sensor(model);
  setUpBaro(model, baro, sensor);

  baro.temperature = NAN;
  baro.pressure = NAN;
  sensor.read(); // init
  baroRun(sensor, 3);

  TEST_ASSERT_EQUAL_FLOAT(0.0f, model.state.baro.temperature);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, model.state.baro.pressure);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, model.state.baro.altitude);

  baro.temperature = 22.0f;
  baro.pressure = 100500.0f;
  baroRun(sensor, 50);

  TEST_ASSERT_TRUE(std::isfinite(model.state.baro.temperature));
  TEST_ASSERT_TRUE(std::isfinite(model.state.baro.pressure));
  TEST_ASSERT_TRUE(std::isfinite(model.state.baro.altitude));
  TEST_ASSERT_TRUE(std::isfinite(model.state.baro.vario));
}

static float baroVarioAfterStep(int dropoutCycles)
{
  Model model;
  FakeBaro baro;
  Sensor::BaroSensor sensor(model);
  setUpBaro(model, baro, sensor);

  sensor.read(); // init
  baroRun(sensor, 20);

  baro.pressure = NAN;
  baroRun(sensor, dropoutCycles);

  baro.pressure = 90000.0f; // large step, float noise of the settled altitude is negligible
  baroRun(sensor, 1);
  return model.state.baro.vario;
}

void test_baro_sensor_dropout_does_not_distort_vario()
{
  const float direct = baroVarioAfterStep(0);
  const float afterDropout = baroVarioAfterStep(3);

  TEST_ASSERT_TRUE(std::fabs(direct) > 100.0f);
  TEST_ASSERT_FLOAT_WITHIN(std::fabs(direct) * 0.02f, direct, afterDropout);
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
  RUN_TEST(test_baro_sensor_nan_holds_last_valid_sample);
  RUN_TEST(test_baro_sensor_filter_keeps_converging_during_dropout);
  RUN_TEST(test_baro_sensor_nan_before_first_valid_sample_is_ignored);
  RUN_TEST(test_baro_sensor_dropout_does_not_distort_vario);
  RUN_TEST(test_voltage_sensor_adc_change_reset_disabled);
  RUN_TEST(test_voltage_sensor_adc_change_keep_enabled);
  RUN_TEST(test_voltage_sensor_adc_change_mixed);

  return UNITY_END();
}
