#pragma once

#include "Connect/Cli.hpp"
#include "Connect/MspProcessor.hpp"
#include "Connect/VtxSmartAudio.hpp"
#include "Connect/VtxTramp.hpp"
#include "Model.hpp"
#include "Output/OutputIBUS.hpp"
#include "Sensor/GpsSensor.hpp"
#include "Stream/ReadWritable.hpp"
#include "TelemetryManager.hpp"
#ifdef ESPFC_SERIAL_SOFT_0_WIFI
#include "Wireless.hpp"
#endif
#ifdef ESPFC_SERIAL_SOFT_1_BLE
#include "Bluetooth.hpp"
#endif

namespace Espfc {

class SerialManager
{
public:
  SerialManager(Model& model, TelemetryManager& telemetry);

  int begin();
  int reload(ModelChangeEvent event);
  int update();

  Connect::Cli& getCli()
  {
    return _cli;
  }

private:
  static Stream::ReadWritable* getSerialPortById(SerialPort portId);
  void processMsp(SerialPortState& ss);

  void next()
  {
    _current++;
    if (_current >= SERIAL_UART_COUNT) _current = 0;
  }

  Model& _model;
  size_t _current;

  Connect::MspProcessor _msp;
  Connect::Cli _cli;
  Connect::VtxSmartAudio _vtxSmartAudio;
  Connect::VtxTramp _vtxTramp;
  TelemetryManager& _telemetry;
  Output::OutputIBUS _ibus;
  Sensor::GpsSensor _gps;
#ifdef ESPFC_SERIAL_SOFT_0_WIFI
  Wireless _wireless;
#endif
#ifdef ESPFC_SERIAL_SOFT_1_BLE
  Bluetooth _bluetooth;
#endif
};

} // namespace Espfc
