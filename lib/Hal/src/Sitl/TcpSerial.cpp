#if defined(ESPFC_SITL)

#include "TcpSerial.hpp"
#include <algorithm>
#include <arpa/inet.h>
#include <cerrno>
#include <cstdio>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

namespace Hal::Sitl {

template<size_t N>
size_t TcpSerial::Ring<N>::push(const uint8_t* data, size_t len)
{
  len = std::min(len, free());
  for (size_t i = 0; i < len; i++)
  {
    _data[(_head + _size + i) % N] = data[i];
  }
  _size += len;
  return len;
}

template<size_t N>
size_t TcpSerial::Ring<N>::peek(uint8_t* data, size_t len) const
{
  len = std::min(len, _size);
  for (size_t i = 0; i < len; i++)
  {
    data[i] = _data[(_head + i) % N];
  }
  return len;
}

template<size_t N>
size_t TcpSerial::Ring<N>::pop(uint8_t* data, size_t len)
{
  len = peek(data, len);
  _head = (_head + len) % N;
  _size -= len;
  return len;
}

TcpSerial::~TcpSerial()
{
  end();
}

bool TcpSerial::begin(EventLoop& loop, uint16_t port)
{
  end();
  _listenFd = ::socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  if (_listenFd < 0) return false;

  int reuse = 1;
  ::setsockopt(_listenFd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
  sockaddr_in addr = {};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  addr.sin_port = htons(port);
  if (::bind(_listenFd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0 || ::listen(_listenFd, 1) < 0 ||
      !loop.add(_listenFd, onListen, this))
  {
    std::fprintf(stderr, "SITL: cannot listen on TCP port %u\n", port);
    end();
    return false;
  }
  _loop = &loop;
  return true;
}

void TcpSerial::end()
{
  closeClient();
  if (_loop && _listenFd >= 0) _loop->remove(_listenFd);
  if (_listenFd >= 0) ::close(_listenFd);
  _listenFd = -1;
  _loop = nullptr;
}

void TcpSerial::closeClient()
{
  if (_clientFd >= 0)
  {
    if (_loop) _loop->remove(_clientFd);
    ::close(_clientFd);
  }
  _clientFd = -1;
  _rx.clear();
  _tx.clear();
}

void TcpSerial::onListen(int, void* arg)
{
  static_cast<TcpSerial*>(arg)->accept();
}

void TcpSerial::onClient(int, void* arg)
{
  static_cast<TcpSerial*>(arg)->receive();
}

void TcpSerial::accept()
{
  const int fd = ::accept4(_listenFd, nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC);
  if (fd < 0) return;
  closeClient(); // a new connection replaces the previous one
  if (!_loop->add(fd, onClient, this))
  {
    ::close(fd);
    return;
  }
  _clientFd = fd;
}

void TcpSerial::receive()
{
  uint8_t buffer[512];
  const ssize_t n = ::recv(_clientFd, buffer, sizeof(buffer), 0);
  if (n > 0)
  {
    _rx.push(buffer, n); // overflow is dropped
  }
  else if (n == 0 || (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR))
  {
    closeClient();
  }
}

void TcpSerial::flushTx()
{
  while (_clientFd >= 0 && _tx.size())
  {
    uint8_t buffer[512];
    const size_t len = _tx.peek(buffer, sizeof(buffer));
    const ssize_t n = ::send(_clientFd, buffer, len, MSG_NOSIGNAL | MSG_DONTWAIT);
    if (n > 0)
    {
      _tx.pop(buffer, n);
    }
    else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR))
    {
      return;
    }
    else
    {
      closeClient();
    }
  }
}

int TcpSerial::available()
{
  return _rx.size();
}

int TcpSerial::read()
{
  uint8_t c;
  return _rx.pop(&c, 1) ? c : -1;
}

int TcpSerial::peek()
{
  uint8_t c;
  return _rx.peek(&c, 1) ? c : -1;
}

size_t TcpSerial::readMany(uint8_t* data, size_t len)
{
  return _rx.pop(data, len);
}

size_t TcpSerial::write(const uint8_t* data, size_t len)
{
  if (_clientFd < 0) return len; // nobody listens, drop
  flushTx();
  _tx.push(data, len);
  flushTx();
  return len;
}

int TcpSerial::availableForWrite()
{
  flushTx();
  return _tx.free();
}

bool TcpSerial::isTxEmpty()
{
  flushTx();
  return _tx.size() == 0;
}

void TcpSerial::flush()
{
  flushTx();
}

} // namespace Hal::Sitl

#endif
