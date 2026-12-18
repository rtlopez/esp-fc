#pragma once

#include "Control/Rates.hpp"
#include "Model.hpp"

namespace Espfc::Control {

class Controller
{
public:
  Controller(Model& model);
  int begin();
  int reload(ModelChangeEvent event);
  int update();

  void outerLoopRobot();
  void innerLoopRobot();
  void outerLoop();
  void innerLoop();
  void updateFaultIntegral();

  inline float getTpaFactor() const;
  inline void resetIterm();
  float calculateSetpointRate(int axis, float input) const;
  float calcualteAltHoldSetpoint() const;

private:
  void reloadFilter();
  void reloadPid();

  Model& _model;
  Rates _rates;
  float _faultDecay; // per-sample multiplier derived from FAULT_DECAY_TAU and loop dt
  Utils::Filter _speedFilter;
};

} // namespace Espfc::Control
