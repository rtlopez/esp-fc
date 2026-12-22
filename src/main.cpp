#include <Espfc.hpp>
#include <Hal/FastCode.hpp>
#include <Hal/Platform.hpp>
#include <Hal/Task.hpp>

#if defined(ESPFC_SITL)
#include <Hal/Sitl.hpp>
#include <cstdio>
#endif

#if defined(ESPFC_HAL_C_LINKAGE_ENTRY)
// pico expects C-style linkage
extern "C" void setup();
extern "C" void loop();
extern "C" void setup1();
extern "C" void loop1();
#endif

Espfc::Espfc espfc;

#if ESPFC_HAL_CORE_COUNT > 1
#if defined(ESPFC_HAL_FREE_RTOS)

// RTOS multicore, gyro loop is triggered by the hardware timer interrupt
using Hal::Task;

Task::Handle gyroTaskHandle = nullptr;

bool ISR_CODE_ATTR gyroTimerIsr(void* args)
{
  return Task::notifyFromIsr(gyroTaskHandle);
}

void gyroTask(void* pvParameters)
{
  gyroTaskHandle = Task::currentHandle();
  espfc.begin();
  espfc.beginGyroTimer(gyroTimerIsr);
  while (true)
  {
    Task::waitNotify(); // wait for timer isr notification
    espfc.update(true);
  }
}

void pidTask(void* pvParameters)
{
  while (true)
  {
    espfc.updateOther();
  }
}

void setup()
{
  Task::disableIdleWatchdog();
  espfc.load();
  Task::create(gyroTask, "gyroTask", 8192, nullptr, Task::Priority::High, 1);
  Task::create(pidTask, "pidTask", 8192, nullptr, Task::Priority::Low, 0);
  Task::exitCurrent(); // delete arduino loop task
}

void loop() {}

#elif defined(ESPFC_HAL_MULTI_CORE_RP2040)

bool core1_separate_stack = true;
volatile bool setup_done = false;

// RP2040 multicore
// TODO: https://emalliab.wordpress.com/2021/04/18/raspberry-pi-pico-arduino-core-and-timers/
void setup()
{
  espfc.load();
  espfc.begin();
  setup_done = true;
}

void loop()
{
  espfc.update();
}

void setup1()
{
  while (!setup_done)
    ;
}

void loop1()
{
  espfc.updateOther();
}

#else
#error "No RTOS defined for multicore board"
#endif

#else

// single core
void setup()
{
  espfc.load();
  espfc.begin();
}

void loop()
{
  espfc.update();
  espfc.updateOther();
}

#endif

#if defined(ESPFC_SITL)
namespace {

class StdoutSink : public Espfc::Stream::Writable
{
public:
  size_t write(uint8_t c) override
  {
    return std::putc(c, stdout) == EOF ? 0 : 1;
  }
  size_t write(const uint8_t* data, size_t len) override
  {
    return std::fwrite(data, 1, len, stdout);
  }
  int availableForWrite() override
  {
    return 1;
  }
  void flush() override
  {
    std::fflush(stdout);
  }
  bool isTxFifoEmpty() override
  {
    return true;
  }
};

StdoutSink stdoutSink;

} // namespace

int main(int argc, char** argv)
{
  if (!Hal::Sitl::begin(argc, argv)) return 1;
  espfc.load(Hal::Sitl::cliScript(), &stdoutSink);
  espfc.begin();
  return Hal::Sitl::run(loop, 4000);
}
#endif
