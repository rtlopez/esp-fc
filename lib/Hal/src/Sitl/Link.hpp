#pragma once

#if defined(ESPFC_SITL)

#include "EventLoop.hpp"
#include "Hal/Sitl/Protocol.hpp"
#include "UdpSocket.hpp"
#include <chrono>

namespace Hal::Sitl {

struct LinkConfig
{
  const char* simAddress = "127.0.0.1";
  uint16_t motorPort = PORT_MOTOR;
  uint16_t statePort = PORT_STATE;
  uint16_t rcPort = PORT_RC;
};

// UDP link to the simulator, receives state and rc, sends motors
class Link
{
public:
  Link();

  bool begin(EventLoop& loop, const LinkConfig& conf = LinkConfig());
  void end();

  bool sendMotors(const MotorPacket& packet);

  const StatePacket& state() const
  {
    return _state;
  }
  const RcPacket& rc() const
  {
    return _rc;
  }
  uint32_t stateCount() const
  {
    return _stateCount;
  }
  uint32_t rcCount() const
  {
    return _rcCount;
  }
  /// @return milliseconds since last rc packet, UINT32_MAX if none received
  uint32_t rcAgeMs() const;

private:
  static void onState(int fd, void* arg);
  static void onRc(int fd, void* arg);

  template<typename T>
  static uint32_t drain(UdpSocket& socket, T& packet);

  EventLoop* _loop = nullptr;
  UdpSocket _motorSocket;
  UdpSocket _stateSocket;
  UdpSocket _rcSocket;
  StatePacket _state = {};
  RcPacket _rc = {};
  uint32_t _stateCount = 0;
  uint32_t _rcCount = 0;
  std::chrono::steady_clock::time_point _rcTime;
};

} // namespace Hal::Sitl

#endif
