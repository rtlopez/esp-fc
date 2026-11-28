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

// BLE serial bridge exposing SpeedyBee V2 compatible GATT profile, recognized by Betaflight Configurator.
class Ble
{
public:
  static bool begin(const char* name);
  static void getStatus(BleStatus& status);
  static void completeTx();
};

BleClient* getBleClient();

} // namespace Hal
