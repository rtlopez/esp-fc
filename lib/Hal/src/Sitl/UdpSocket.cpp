#if defined(ESPFC_SITL)

#include "UdpSocket.hpp"
#include <arpa/inet.h>
#include <cerrno>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

namespace Hal::Sitl {

UdpSocket::~UdpSocket()
{
  close();
}

bool UdpSocket::open()
{
  if (_fd >= 0) return true;
  _fd = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  return _fd >= 0;
}

void UdpSocket::close()
{
  if (_fd >= 0) ::close(_fd);
  _fd = -1;
}

bool UdpSocket::bind(uint16_t port)
{
  if (!open()) return false;
  int reuse = 1;
  ::setsockopt(_fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
  sockaddr_in addr = {};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_ANY);
  addr.sin_port = htons(port);
  if (::bind(_fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0)
  {
    close();
    return false;
  }
  return true;
}

bool UdpSocket::connect(const char* address, uint16_t port)
{
  if (!open()) return false;
  sockaddr_in addr = {};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(port);
  if (::inet_pton(AF_INET, address, &addr.sin_addr) != 1 ||
      ::connect(_fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0)
  {
    close();
    return false;
  }
  return true;
}

ssize_t UdpSocket::recv(void* data, size_t size)
{
  if (_fd < 0) return -1;
  ssize_t n = ::recv(_fd, data, size, 0);
  if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return 0;
  return n;
}

ssize_t UdpSocket::send(const void* data, size_t size)
{
  if (_fd < 0) return -1;
  return ::send(_fd, data, size, MSG_NOSIGNAL);
}

} // namespace Hal::Sitl

#endif
