#include "Sensor/BaroSensor.hpp"
#include "Hal/Time.hpp"
#include <cmath>

namespace Espfc::Sensor {

BaroSensor::BaroSensor(Model& model): _model(model), _baro(nullptr), _state(BARO_STATE_INIT), _wait(0), _counter(0) {}

int BaroSensor::begin()
{
  if (!_model.baroActive() || !_model.state.baro.dev) return 0;

  _baro = _model.state.baro.dev;

  const int delay = _baro->getDelay(BARO_MODE_TEMP) + _baro->getDelay(BARO_MODE_PRESS);
  const int toGyroRate = (delay / _model.state.gyro.timer.interval) + 1; // number of gyro readings per cycle
  const int interval = _model.state.gyro.timer.interval * toGyroRate;
  const int rate = 1000000 / interval;
  _model.state.baro.rate = rate;

  const float dt = 1.0f / rate;
  const float tau = 0.2f; // settles to ~99% within 1s (5 * tau)
  _biasAlpha = 1.0f - expf(-dt / tau);
  _model.state.baro.altitudeBiasSamples = rate;

  reload(MODEL_CHANGE_FILTER);

  _model.logger.info().log("BARO INIT").log(Device::BaroDevice::getName(_baro->getType())).logln(rate);

  _baro->setMode(BARO_MODE_TEMP);

  return 1;
}

int BaroSensor::reload(ModelChangeEvent event)
{
  switch (event)
  {
    case MODEL_CHANGE_FILTER: {
      const int rate = _model.state.baro.rate;
      const auto internalFilter = FILTER_PT1;
      const auto internalCutoff = std::max((rate + 2) / 4, 1);
      _temperatureFilter.begin(FilterConfig(internalFilter, internalCutoff), rate);
      _pressureFilter.begin(FilterConfig(internalFilter, internalCutoff), rate);
      _varioFilter.begin(FilterConfig(internalFilter, internalCutoff), rate);
      break;
    }
    default:
      break;
  }
  return 1;
}

int BaroSensor::update()
{
  int status = read();

  return status;
}

int BaroSensor::read()
{
  if (!_baro || !_model.baroActive()) return 0;

  if (_wait > micros()) return 0;

  Utils::Stats::Measure measure(_model.state.stats, COUNTER_BARO);

  // if(_model.config.debug.mode == DEBUG_BARO)
  // {
  //   _model.state.debug[0] = _state;
  // }

  switch (_state)
  {
    case BARO_STATE_INIT:
      _baro->setMode(BARO_MODE_TEMP);
      _state = BARO_STATE_TEMP_GET;
      _wait = micros() + _baro->getDelay(BARO_MODE_TEMP);
      return 0;
    case BARO_STATE_TEMP_GET:
      readTemperature();
      _baro->setMode(BARO_MODE_PRESS);
      _state = BARO_STATE_PRESS_GET;
      _wait = micros() + _baro->getDelay(BARO_MODE_PRESS);
      _counter = 1;
      return 1;
    case BARO_STATE_PRESS_GET:
      if (readPressure()) updateAltitude();
      if (--_counter > 0)
      {
        _baro->setMode(BARO_MODE_PRESS);
        _state = BARO_STATE_PRESS_GET;
        _wait = micros() + _baro->getDelay(BARO_MODE_PRESS);
      }
      else
      {
        _baro->setMode(BARO_MODE_TEMP);
        _state = BARO_STATE_TEMP_GET;
        _wait = micros() + _baro->getDelay(BARO_MODE_TEMP);
      }
      return 1;
      break;
    default:
      _state = BARO_STATE_INIT;
      break;
  }

  return 0;
}

bool BaroSensor::readTemperature()
{
  auto& baro = _model.state.baro;
  float temp = _baro->readTemperature();
  if (std::isnan(temp))
  {
    if (!_hasTemperature) return false;
    temp = baro.temperatureRaw; // hold last valid sample
  }
  else
  {
    _hasTemperature = true;
    baro.temperatureRaw = temp;
  }
  baro.temperature = _temperatureFilter.update(temp);
  return true;
}

bool BaroSensor::readPressure()
{
  auto& baro = _model.state.baro;
  float press = _baro->readPressure();
  if (std::isnan(press))
  {
    if (!_hasPressure) return false;
    press = baro.pressureRaw; // hold last valid sample
  }
  else
  {
    _hasPressure = true;
    baro.pressureRaw = press;
  }
  baro.pressure = _pressureFilter.update(press);
  return true;
}

void BaroSensor::updateAltitude()
{
  auto& baro = _model.state.baro;

  baro.altitudeRaw = Utils::toAltitude(baro.pressure);
  float altitude = baro.altitudeRaw;

  if (baro.altitudeBiasSamples > 0)
  {
    baro.altitudeBiasSamples--;
    baro.altitudeBias += (altitude - baro.altitudeBias) * _biasAlpha;
  }
  else if (baro.altitudeBiasSamples == 0)
  {
    _model.logger.info().log("BARO BIAS").logln(baro.altitudeBias);
    baro.altitudeBiasSamples--;
  }

  baro.altitudeGround = altitude - baro.altitudeBias;
  baro.altitude = altitude;
  if (_first)
  {
    baro.altitudePrev = altitude;
    _first = false;
  }
  baro.vario = _varioFilter.update((altitude - baro.altitudePrev) * baro.rate);
  baro.altitudePrev = altitude;

  if (_model.config.debug.mode == DEBUG_BARO)
  {
    _model.state.debug[0] = lrintf(baro.vario * 100.0f);     // cm/s
    _model.state.debug[1] = lrintf(baro.pressureRaw * 0.1f); // hPa x 10
    //_model.state.debug[1] = lrintf(baro.pressureRaw - 100000.0f); // Pa - 100000
    _model.state.debug[2] = lrintf(baro.temperatureRaw * 100.f); // deg C x 100
    _model.state.debug[3] = lrintf(baro.altitudeGround * 100.f); // cm
  }
}

} // namespace Espfc::Sensor
