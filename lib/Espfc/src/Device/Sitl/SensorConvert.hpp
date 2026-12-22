#pragma once

#include "Hal/Sitl/Protocol.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <helper_3dmath.hpp>

namespace Espfc::Device::Sitl {

// full scale matches the fixed scale used by GyroSensor and AccelSensor
constexpr double GYRO_LSB = (2000.0 * M_PI / 180.0) / 32768.0; // rad/s
constexpr double ACCEL_LSB = 16.0 * 9.80665 / 32768.0;         // m/s^2

inline int16_t toRaw(double value, double lsb)
{
  return static_cast<int16_t>(std::llround(std::clamp(value / lsb, -32768.0, 32767.0)));
}

// simulator body frame (x forward, y left, z up) to firmware sensor frame
inline void mapAxes(const double in[3], double out[3])
{
  out[0] = in[0];
  out[1] = in[1];
  out[2] = in[2];
}

inline void convertGyro(const Hal::Sitl::StatePacket& state, VectorInt16& v)
{
  double s[3];
  mapAxes(state.gyro, s);
  v.x = toRaw(s[0], GYRO_LSB);
  v.y = toRaw(s[1], GYRO_LSB);
  v.z = toRaw(s[2], GYRO_LSB);
}

inline void convertAccel(const Hal::Sitl::StatePacket& state, VectorInt16& v)
{
  double s[3];
  mapAxes(state.accel, s);
  v.x = toRaw(s[0], ACCEL_LSB);
  v.y = toRaw(s[1], ACCEL_LSB);
  v.z = toRaw(s[2], ACCEL_LSB);
}

} // namespace Espfc::Device::Sitl
