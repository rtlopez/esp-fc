#if defined(UNIT_TEST)

#include "Hal/Ble.hpp"

namespace Hal {

static BleClient client;
static bool started = false;
static bool enabled = true;
static bool connected = false;

BleClient* getBleClient()
{
  return &client;
}

bool Ble::begin(const char* name)
{
  started = true;
  return true;
}

void Ble::setEnabled(bool en)
{
  if (started) enabled = en;
}

bool Ble::isConnected()
{
  return connected;
}

void Ble::setConnected(bool c)
{
  connected = c;
}

void Ble::getStatus(BleStatus& status)
{
  status.active = started;
  status.enabled = enabled;
  status.connected = connected;
}

void Ble::completeTx() {}

void BleClient::begin(const SerialDeviceConfig& conf) {}

void BleClient::updateBaudRate(int baud) {}

int BleClient::available()
{
  return 0;
}

int BleClient::read()
{
  return -1;
}

size_t BleClient::readMany(uint8_t* c, size_t l)
{
  return 0;
}

int BleClient::peek()
{
  return -1;
}

void BleClient::flush() {}

size_t BleClient::write(uint8_t c)
{
  return 1;
}

size_t BleClient::write(const uint8_t* c, size_t l)
{
  return l;
}

int BleClient::availableForWrite()
{
  return SERIAL_TX_BUF_LEN;
}

bool BleClient::isTxFifoEmpty()
{
  return true;
}

} // namespace Hal

#endif
