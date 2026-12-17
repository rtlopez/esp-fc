#if defined(ESPFC_SITL)

#include "Link.hpp"

namespace Hal::Sitl {

Link::Link()
{
  _state.accel[2] = 9.80665;
  _state.orientation[0] = 1.0;
}

bool Link::begin(EventLoop& loop, const LinkConfig& conf)
{
  end();
  _loop = &loop;
  if (_motorSocket.connect(conf.simAddress, conf.motorPort) && _stateSocket.bind(conf.statePort) &&
      _rcSocket.bind(conf.rcPort) && loop.add(_stateSocket.fd(), onState, this) && loop.add(_rcSocket.fd(), onRc, this))
  {
    return true;
  }
  end();
  return false;
}

void Link::end()
{
  if (_loop)
  {
    _loop->remove(_stateSocket.fd());
    _loop->remove(_rcSocket.fd());
  }
  _loop = nullptr;
  _motorSocket.close();
  _stateSocket.close();
  _rcSocket.close();
}

bool Link::sendMotors(const MotorPacket& packet)
{
  return _motorSocket.send(&packet, sizeof(packet)) == static_cast<ssize_t>(sizeof(packet));
}

template<typename T>
uint32_t Link::drain(UdpSocket& socket, T& packet)
{
  uint32_t count = 0;
  T tmp;
  ssize_t n;
  while ((n = socket.recv(&tmp, sizeof(tmp) + 1)) > 0)
  {
    if (n != static_cast<ssize_t>(sizeof(tmp))) continue;
    packet = tmp;
    count++;
  }
  return count;
}

void Link::onState(int, void* arg)
{
  Link* self = static_cast<Link*>(arg);
  self->_stateCount += drain(self->_stateSocket, self->_state);
}

void Link::onRc(int, void* arg)
{
  Link* self = static_cast<Link*>(arg);
  self->_rcCount += drain(self->_rcSocket, self->_rc);
}

} // namespace Hal::Sitl

#endif
