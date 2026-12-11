#pragma once

#if defined(ESPFC_SITL)

#include <cstddef>
#include <cstdint>
#include <sys/types.h>

namespace Hal::Sitl {

// non-blocking IPv4 datagram socket
class UdpSocket
{
public:
  UdpSocket() = default;
  UdpSocket(const UdpSocket&) = delete;
  UdpSocket& operator=(const UdpSocket&) = delete;
  ~UdpSocket();

  /// @brief listen on all interfaces
  bool bind(uint16_t port);
  /// @brief set fixed peer for send()
  bool connect(const char* addr, uint16_t port);
  void close();
  int fd() const
  {
    return _fd;
  }
  /// @return datagram size, 0 if nothing to read, negative on error
  ssize_t recv(void* data, size_t size);
  ssize_t send(const void* data, size_t size);

private:
  bool open();

  int _fd = -1;
};

} // namespace Hal::Sitl

#endif
