#pragma once

#if defined(ESPFC_SITL)

#include "EventLoop.hpp"
#include <array>
#include <cstddef>
#include <cstdint>

namespace Hal::Sitl {

constexpr uint16_t PORT_MSP = 5761;

// byte stream over TCP for a single client, bound to loopback only
class TcpSerial
{
public:
  TcpSerial() = default;
  TcpSerial(const TcpSerial&) = delete;
  TcpSerial& operator=(const TcpSerial&) = delete;
  ~TcpSerial();

  bool begin(EventLoop& loop, uint16_t port);
  void end();

  int available();
  int read();
  int peek();
  size_t readMany(uint8_t* data, size_t len);
  size_t write(const uint8_t* data, size_t len);
  int availableForWrite();
  bool isTxEmpty();
  void flush();

private:
  template<size_t N>
  class Ring
  {
  public:
    size_t size() const
    {
      return _size;
    }
    size_t free() const
    {
      return N - _size;
    }
    size_t push(const uint8_t* data, size_t len);
    size_t pop(uint8_t* data, size_t len);
    size_t peek(uint8_t* data, size_t len) const;
    void clear()
    {
      _head = _size = 0;
    }

  private:
    std::array<uint8_t, N> _data;
    size_t _head = 0;
    size_t _size = 0;
  };

  static constexpr size_t BUFFER_SIZE = 4096;

  static void onListen(int fd, void* arg);
  static void onClient(int fd, void* arg);

  void accept();
  void receive();
  void flushTx();
  void closeClient();

  EventLoop* _loop = nullptr;
  int _listenFd = -1;
  int _clientFd = -1;
  Ring<BUFFER_SIZE> _rx;
  Ring<BUFFER_SIZE> _tx;
};

} // namespace Hal::Sitl

#endif
