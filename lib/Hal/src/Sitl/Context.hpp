#pragma once

#if defined(ESPFC_SITL)

#include "Link.hpp"

namespace Hal::Sitl {

/// @brief simulator link shared by SITL device implementations
Link& getLink();

} // namespace Hal::Sitl

#endif
