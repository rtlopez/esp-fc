#if defined(ESPFC_SITL)

#include "EventLoop.hpp"
#include <cerrno>
#include <sys/epoll.h>
#include <unistd.h>

namespace Hal::Sitl {

EventLoop::~EventLoop()
{
  end();
}

bool EventLoop::begin()
{
  if (_epoll >= 0) return true;
  _epoll = ::epoll_create1(EPOLL_CLOEXEC);
  return _epoll >= 0;
}

void EventLoop::end()
{
  if (_epoll >= 0) ::close(_epoll);
  _epoll = -1;
  for (auto& e : _entries)
  {
    e = Entry();
  }
}

EventLoop::Entry* EventLoop::find(int fd)
{
  for (auto& e : _entries)
  {
    if (e.fd == fd) return &e;
  }
  return nullptr;
}

bool EventLoop::add(int fd, Handler handler, void* arg)
{
  if (_epoll < 0 || fd < 0 || !handler || find(fd)) return false;
  Entry* slot = find(-1);
  if (!slot) return false;

  epoll_event ev = {};
  ev.events = EPOLLIN;
  ev.data.fd = fd;
  if (::epoll_ctl(_epoll, EPOLL_CTL_ADD, fd, &ev) < 0) return false;

  *slot = {fd, handler, arg};
  return true;
}

bool EventLoop::remove(int fd)
{
  Entry* e = find(fd);
  if (_epoll < 0 || !e) return false;
  ::epoll_ctl(_epoll, EPOLL_CTL_DEL, fd, nullptr);
  *e = Entry();
  return true;
}

int EventLoop::poll(int timeoutMs)
{
  if (_epoll < 0) return -1;

  epoll_event events[MAX_ENTRIES];
  int n = ::epoll_wait(_epoll, events, MAX_ENTRIES, timeoutMs);
  if (n < 0) return errno == EINTR ? 0 : -1;

  int handled = 0;
  for (int i = 0; i < n; i++)
  {
    Entry* e = find(events[i].data.fd);
    if (!e) continue; // removed by a previous handler
    e->handler(e->fd, e->arg);
    handled++;
  }
  return handled;
}

} // namespace Hal::Sitl

#endif
