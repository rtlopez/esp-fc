#pragma once

#include "Device/SerialDeviceAdapter.hpp"
#include "Hal/Ble.hpp"
#include "Model.hpp"

#ifdef ESPFC_SERIAL_SOFT_1_BLE

namespace Espfc {

class Bluetooth
{
public:
  Bluetooth(Model& model);

  int begin();
  int update();

private:
  Model& _model;
  bool _started;
  bool _armed;
  bool _connected;
  Device::SerialDeviceAdapter<Hal::BleClient> _adapter;
};

} // namespace Espfc

#endif
