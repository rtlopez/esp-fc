#pragma once

#if defined(ESPFC_SITL)

#include <cstddef>

namespace Hal::Sitl {

// epoll based, level triggered, handlers must drain their file descriptor
class EventLoop
{
public:
  using Handler = void (*)(int fd, void* arg);

  EventLoop() = default;
  EventLoop(const EventLoop&) = delete;
  EventLoop& operator=(const EventLoop&) = delete;
  ~EventLoop();

  bool begin();
  void end();
  bool add(int fd, Handler handler, void* arg);
  bool remove(int fd);
  /// @brief dispatch pending events, timeoutMs: 0 - do not wait, -1 - wait forever
  /// @return number of dispatched events, negative on error
  int poll(int timeoutMs = 0);

private:
  struct Entry
  {
    int fd = -1;
    Handler handler = nullptr;
    void* arg = nullptr;
  };

  static constexpr size_t MAX_ENTRIES = 16;

  Entry* find(int fd);

  int _epoll = -1;
  Entry _entries[MAX_ENTRIES];
};

} // namespace Hal::Sitl

#endif
