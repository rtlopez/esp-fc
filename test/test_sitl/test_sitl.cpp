#include "Device/Input/InputSitl.hpp"
#include "Device/Sitl/SensorConvert.hpp"
#include "Model.hpp"
#include <unity.h>

using namespace Espfc::Device::Sitl;
using Espfc::INPUT_IDLE;
using Espfc::INPUT_LOST;
using Espfc::INPUT_RECEIVED;
using Espfc::BLACKBOX_DEV_NONE;
using Espfc::BLACKBOX_DEV_VIRTUAL;
using Espfc::Device::Input::InputSitl;
using Espfc::Model;
using Hal::Sitl::StatePacket;

namespace {

Hal::Sitl::RcPacket fakePacket;
uint32_t fakeCount = 0;
uint32_t fakeAge = UINT32_MAX;

const Hal::Sitl::RcPacket& getPacket()
{
  return fakePacket;
}

uint32_t getCount()
{
  return fakeCount;
}

uint32_t getAge()
{
  return fakeAge;
}

void resetSource()
{
  fakePacket = {};
  fakeCount = 0;
  fakeAge = UINT32_MAX;
}

InputSitl::Source source()
{
  return {getPacket, getCount, getAge};
}

} // namespace

void setUp() {}

void tearDown() {}

void test_sitl_protocol_sizes()
{
  TEST_ASSERT_EQUAL(144, sizeof(Hal::Sitl::StatePacket));
  TEST_ASSERT_EQUAL(40, sizeof(Hal::Sitl::RcPacket));
  TEST_ASSERT_EQUAL(16, sizeof(Hal::Sitl::MotorPacket));
}

void test_sitl_to_raw_rounds_and_clamps()
{
  TEST_ASSERT_EQUAL_INT16(0, toRaw(0.0, 0.5));
  TEST_ASSERT_EQUAL_INT16(2, toRaw(1.0, 0.5));
  TEST_ASSERT_EQUAL_INT16(-2, toRaw(-1.0, 0.5));
  TEST_ASSERT_EQUAL_INT16(32767, toRaw(1e9, 0.5));
  TEST_ASSERT_EQUAL_INT16(-32768, toRaw(-1e9, 0.5));
  TEST_ASSERT_EQUAL_INT16(32767, toRaw(1e300, 0.5));
  TEST_ASSERT_EQUAL_INT16(-32768, toRaw(-1e300, 0.5));
}

void test_sitl_gyro_scale()
{
  StatePacket s = {};
  s.gyro[0] = 1.0;
  s.gyro[1] = -1.0;
  s.gyro[2] = 2000.0 * M_PI / 180.0;
  VectorInt16 v;
  convertGyro(s, v);
  TEST_ASSERT_EQUAL_INT16(939, v.x);
  TEST_ASSERT_EQUAL_INT16(-939, v.y);
  TEST_ASSERT_EQUAL_INT16(32767, v.z); // full scale
}

void test_sitl_accel_scale()
{
  StatePacket s = {};
  s.accel[0] = 0.0;
  s.accel[1] = -9.80665;
  s.accel[2] = 9.80665;
  VectorInt16 v;
  convertAccel(s, v);
  TEST_ASSERT_EQUAL_INT16(0, v.x);
  TEST_ASSERT_EQUAL_INT16(-2048, v.y);
  TEST_ASSERT_EQUAL_INT16(2048, v.z); // 1 g at 16 g full scale
}

void test_sitl_accel_saturates()
{
  StatePacket s = {};
  s.accel[0] = 100.0 * 9.80665;
  VectorInt16 v;
  convertAccel(s, v);
  TEST_ASSERT_EQUAL_INT16(32767, v.x);
}

void test_sitl_input_idle_before_first_packet()
{
  resetSource();
  InputSitl input;
  TEST_ASSERT_TRUE(input.begin(source()));
  TEST_ASSERT_EQUAL(INPUT_IDLE, input.update());
  TEST_ASSERT_EQUAL(16, input.getChannelCount());
  TEST_ASSERT_EQUAL_UINT16(1500, input.get(0));
  TEST_ASSERT_EQUAL_UINT16(1000, input.get(2)); // throttle low
}

void test_sitl_input_receives_channels()
{
  resetSource();
  InputSitl input;
  input.begin(source());

  fakePacket.channels[0] = 1200;
  fakePacket.channels[2] = 1800;
  fakePacket.channels[15] = 2000;
  fakeCount = 1;
  fakeAge = 0;
  TEST_ASSERT_EQUAL(INPUT_RECEIVED, input.update());
  TEST_ASSERT_EQUAL(INPUT_IDLE, input.update()); // no new packet

  uint16_t data[16];
  input.get(data, 16);
  TEST_ASSERT_EQUAL_UINT16(1200, data[0]);
  TEST_ASSERT_EQUAL_UINT16(1800, data[2]);
  TEST_ASSERT_EQUAL_UINT16(2000, data[15]);
}

void test_sitl_input_signal_lost_cadence()
{
  resetSource();
  InputSitl input;
  input.begin(source());
  fakeCount = 1;
  fakeAge = 0;
  input.update();

  fakeAge = InputSitl::TIMEOUT_MS - 1;
  TEST_ASSERT_EQUAL(INPUT_IDLE, input.update());

  fakeAge = InputSitl::TIMEOUT_MS;
  TEST_ASSERT_EQUAL(INPUT_LOST, input.update());
  TEST_ASSERT_EQUAL(INPUT_IDLE, input.update()); // same slot

  fakeAge = InputSitl::TIMEOUT_MS + InputSitl::LOST_PERIOD_MS;
  TEST_ASSERT_EQUAL(INPUT_LOST, input.update());
}

void test_sitl_input_recovers_after_loss()
{
  resetSource();
  InputSitl input;
  input.begin(source());
  fakeCount = 1;
  fakeAge = 0;
  input.update();
  fakeAge = 500;
  TEST_ASSERT_EQUAL(INPUT_LOST, input.update());

  fakeCount = 2;
  fakeAge = 0;
  TEST_ASSERT_EQUAL(INPUT_RECEIVED, input.update());
  TEST_ASSERT_EQUAL(INPUT_IDLE, input.update());
}

void test_sitl_input_without_source()
{
  InputSitl input;
  TEST_ASSERT_FALSE(input.begin({}));
  TEST_ASSERT_EQUAL(INPUT_IDLE, input.update());
}

void test_sitl_input_does_not_average()
{
  InputSitl input;
  TEST_ASSERT_FALSE(input.needAverage());
}

void test_sitl_blackbox_enabled_for_virtual_device()
{
  Model model;
  model.config.blackbox.dev = BLACKBOX_DEV_NONE;
  TEST_ASSERT_FALSE(model.blackboxEnabled());
  model.config.blackbox.dev = BLACKBOX_DEV_VIRTUAL;
  TEST_ASSERT_TRUE(model.blackboxEnabled());
}

int main(int argc, char** argv)
{
  UNITY_BEGIN();
  RUN_TEST(test_sitl_protocol_sizes);
  RUN_TEST(test_sitl_to_raw_rounds_and_clamps);
  RUN_TEST(test_sitl_gyro_scale);
  RUN_TEST(test_sitl_accel_scale);
  RUN_TEST(test_sitl_accel_saturates);
  RUN_TEST(test_sitl_input_idle_before_first_packet);
  RUN_TEST(test_sitl_input_receives_channels);
  RUN_TEST(test_sitl_input_signal_lost_cadence);
  RUN_TEST(test_sitl_input_recovers_after_loss);
  RUN_TEST(test_sitl_input_without_source);
  RUN_TEST(test_sitl_input_does_not_average);
  RUN_TEST(test_sitl_blackbox_enabled_for_virtual_device);
  return UNITY_END();
}
