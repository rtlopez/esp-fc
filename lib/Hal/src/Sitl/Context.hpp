#pragma once

#if defined(ESPFC_SITL)

#include "Link.hpp"
#include "TcpSerial.hpp"

namespace Hal::Sitl {

/// @brief simulator link shared by SITL device implementations
Link& getLink();

/// @brief MSP serial port available over TCP
TcpSerial& getSerial();

} // namespace Hal::Sitl

#endif
