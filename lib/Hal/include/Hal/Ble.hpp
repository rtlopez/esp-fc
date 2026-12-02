#pragma once

#include "Hal/Serial.hpp"
#include <cstddef>
#include <cstdint>

namespace Hal {

struct BleStatus
{
  char mac[18] = {0};
  uint16_t mtu = 0;
  bool active = false;
  bool enabled = false;
  bool connected = false;
};

// GATT serial connection, method set compatible with Device::SerialDeviceAdapter.
class BleClient
{
public:
  void begin(const SerialDeviceConfig& conf);
  void updateBaudRate(int baud);
  int available();
  int read();
  size_t readMany(uint8_t* c, size_t l);
  int peek();
  void flush();
  size_t write(uint8_t c);
  size_t write(const uint8_t* c, size_t l);
  int availableForWrite();
  bool isTxFifoEmpty();

private:
  int _peek = -1;
};

// BLE serial bridge exposing Nordic UART Service, recognized by Betaflight App and generic BLE terminals.
class Ble
{
public:
  static bool begin(const char* name);
  // Stops advertising and drops connection when disabled, stack stays initialized for fast resume.
  static void setEnabled(bool enabled);
  static bool isConnected();
  static void getStatus(BleStatus& status);
  static void completeTx();
#if defined(UNIT_TEST)
  static void setConnected(bool connected);
#endif
};

BleClient* getBleClient();

} // namespace Hal
