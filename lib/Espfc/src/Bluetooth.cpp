#include "Bluetooth.hpp"

#ifdef ESPFC_SERIAL_SOFT_1_BLE

namespace Espfc {

Bluetooth::Bluetooth(Model& model): _model(model), _started(false), _adapter(*Hal::getBleClient()) {}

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
  if (_started) Hal::Ble::completeTx();
  return 1;
}

} // namespace Espfc

#endif
