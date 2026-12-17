#if defined(ESPFC_SITL)

#include "Hal/Sitl.hpp"
#include "Context.hpp"
#include "EventLoop.hpp"
#include "Link.hpp"
#include "PeriodicTimer.hpp"
#include <csignal>

namespace Hal::Sitl {

namespace {

volatile std::sig_atomic_t stopRequested = 0;

void onSignal(int)
{
  stopRequested = 1;
}

struct Tick
{
  PeriodicTimer timer;
  LoopFunction loop = nullptr;
};

EventLoop events;
Link link;
TcpSerial serial;
Tick tick;

void onTick(int, void* arg)
{
  Tick* t = static_cast<Tick*>(arg);
  if (t->timer.read()) t->loop(); // missed periods are skipped, not replayed
}

} // namespace

TcpSerial& getSerial()
{
  return serial;
}

Link& getLink()
{
  return link;
}

const StatePacket& state()
{
  return link.state();
}

const RcPacket& rc()
{
  return link.rc();
}

uint32_t rcCount()
{
  return link.rcCount();
}

uint32_t rcAgeMs()
{
  return link.rcAgeMs();
}

bool begin()
{
  std::signal(SIGINT, onSignal);
  std::signal(SIGTERM, onSignal);
  stopRequested = 0;
  return events.begin() && link.begin(events) && serial.begin(events, PORT_MSP);
}

int run(LoopFunction loop, uint32_t rateHz)
{
  if (!loop) return 1;

  tick.loop = loop;
  if (!tick.timer.begin(rateHz) || !events.add(tick.timer.fd(), onTick, &tick)) return 2;

  while (!stopRequested)
  {
    if (events.poll(-1) < 0) return 3;
  }
  return 0;
}

} // namespace Hal::Sitl

#endif
