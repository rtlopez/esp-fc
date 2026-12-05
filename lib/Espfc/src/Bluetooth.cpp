#include "Bluetooth.hpp"

#ifdef ESPFC_SERIAL_SOFT_1_BLE

namespace Espfc {

Bluetooth::Bluetooth(Model& model)
    : _model(model), _started(false), _armed(false), _connected(false), _adapter(*Hal::getBleClient())
{
}

int Bluetooth::begin()
{
  if (!_model.isFeatureActive(FEATURE_SOFTSERIAL) || !_model.config.serial[SERIAL_SOFT_1].functionMask) return 0;

  _started = Hal::Ble::begin("ESP-FC");
  _model.logger.info().log("BLE START").logln(_started);
  if (!_started) return 0;

  _model.state.serial[SERIAL_SOFT_1].stream = &_adapter;
  return 1;
}

int Bluetooth::update()
{
  if (!_started) return 0;

  const bool connected = Hal::Ble::isConnected();
  if (connected != _connected)
  {
    _connected = connected;
    _model.setArmingDisabled(ARMING_DISABLED_MSP, connected);
  }

  const bool armed = _model.isModeActive(MODE_ARMED);
  if (armed != _armed)
  {
    _armed = armed;
    Hal::Ble::setEnabled(!armed);
  }

  Hal::Ble::completeTx();
  return 1;
}

} // namespace Espfc

#endif
