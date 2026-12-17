#include "Device/Sitl/SensorConvert.hpp"
#include <unity.h>

using namespace Espfc::Device::Sitl;
using Hal::Sitl::StatePacket;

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

int main(int argc, char** argv)
{
  UNITY_BEGIN();
  RUN_TEST(test_sitl_protocol_sizes);
  RUN_TEST(test_sitl_to_raw_rounds_and_clamps);
  RUN_TEST(test_sitl_gyro_scale);
  RUN_TEST(test_sitl_accel_scale);
  RUN_TEST(test_sitl_accel_saturates);
  return UNITY_END();
}
