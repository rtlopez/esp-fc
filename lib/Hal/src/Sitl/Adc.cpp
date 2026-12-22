#if defined(ESPFC_SITL)

#include "Hal/Adc.hpp"

namespace Hal {

void Adc::begin(uint8_t pin)
{
  // do nothing
}

uint16_t Adc::read(uint8_t pin)
{
  // do nothing
  return 0;
}

} // namespace Hal

#endif
