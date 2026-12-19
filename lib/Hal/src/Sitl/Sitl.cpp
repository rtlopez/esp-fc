#if defined(ESPFC_SITL)

#include "Hal/Sitl.hpp"
#include "Context.hpp"
#include "EventLoop.hpp"
#include "Link.hpp"
#include "PeriodicTimer.hpp"
#include <csignal>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <string>
#include <string_view>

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
std::string cliScriptText;

void onTick(int, void* arg)
{
  Tick* t = static_cast<Tick*>(arg);
  if (t->timer.read()) t->loop(); // missed periods are skipped, not replayed
}

bool readCliFile(const char* path)
{
  std::ifstream file{path, std::ios::binary};
  if (!file)
  {
    std::fprintf(stderr, "cannot open cli file: %s\n", path);
    return false;
  }
  cliScriptText.assign(std::istreambuf_iterator<char>{file}, std::istreambuf_iterator<char>{});
  return true;
}

bool parseArgs(int argc, char** argv)
{
  for (int i = 1; i < argc; i++)
  {
    if (std::string_view{argv[i]} == "--cli" && i + 1 < argc)
    {
      if (!readCliFile(argv[++i])) return false;
    }
    else
    {
      std::fprintf(stderr, "usage: %s [--cli <file>]\n", argv[0]);
      return false;
    }
  }
  return true;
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

bool begin(int argc, char** argv)
{
  if (!parseArgs(argc, argv)) return false;
  std::signal(SIGINT, onSignal);
  std::signal(SIGTERM, onSignal);
  stopRequested = 0;
  return events.begin() && link.begin(events) && serial.begin(events, PORT_MSP);
}

const char* cliScript()
{
  return cliScriptText.empty() ? nullptr : cliScriptText.c_str();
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
