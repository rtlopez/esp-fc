#if defined(ESPFC_SITL)

#include "Hal/Serial.hpp"
#include "Context.hpp"

namespace Hal {

static SerialUart uart0(0);

SerialUart* getSerialUart(int index)
{
  return index == 0 ? &uart0 : nullptr;
}

void SerialUart::begin(const SerialDeviceConfig& conf) {}

void SerialUart::updateBaudRate(int baud) {}

int SerialUart::available()
{
  return Sitl::getSerial().available();
}

int SerialUart::read()
{
  return Sitl::getSerial().read();
}

size_t SerialUart::readMany(uint8_t* c, size_t l)
{
  return Sitl::getSerial().readMany(c, l);
}

int SerialUart::peek()
{
  return Sitl::getSerial().peek();
}

void SerialUart::flush()
{
  Sitl::getSerial().flush();
}

size_t SerialUart::write(uint8_t c)
{
  return Sitl::getSerial().write(&c, 1);
}

size_t SerialUart::write(const uint8_t* c, size_t l)
{
  return Sitl::getSerial().write(c, l);
}

int SerialUart::availableForWrite()
{
  return Sitl::getSerial().availableForWrite();
}

bool SerialUart::isTxFifoEmpty()
{
  return Sitl::getSerial().isTxEmpty();
}

} // namespace Hal

#endif
