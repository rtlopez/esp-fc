#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace Hal::Sitl {

constexpr size_t MOTOR_COUNT = 4;
constexpr size_t RC_CHANNEL_COUNT = 16;

constexpr uint16_t PORT_MOTOR = 9002; // firmware -> simulator
constexpr uint16_t PORT_STATE = 9003; // simulator -> firmware
constexpr uint16_t PORT_RC = 9004;    // simulator -> firmware

// Raw structs sent over UDP, no framing, receiver validates datagram size.
// Layout is shared with the simulator plugin, keep it stable.

struct StatePacket
{
  double timestamp;      // s
  double gyro[3];        // rad/s, body frame
  double accel[3];       // m/s^2, body frame
  double orientation[4]; // quaternion w, x, y, z
  double velocity[3];    // m/s, earth frame
  double position[3];    // m, earth frame
  double pressure;       // Pa
};

struct RcPacket
{
  double timestamp;                    // s
  uint16_t channels[RC_CHANNEL_COUNT]; // us
};

struct MotorPacket
{
  float motor[MOTOR_COUNT]; // 0.0 - 1.0
};

static_assert(sizeof(StatePacket) == 18 * sizeof(double), "unexpected StatePacket layout");
static_assert(sizeof(RcPacket) == 40, "unexpected RcPacket layout");
static_assert(sizeof(MotorPacket) == 16, "unexpected MotorPacket layout");
static_assert(std::is_trivially_copyable_v<StatePacket> && std::is_trivially_copyable_v<RcPacket> &&
              std::is_trivially_copyable_v<MotorPacket>);

} // namespace Hal::Sitl
