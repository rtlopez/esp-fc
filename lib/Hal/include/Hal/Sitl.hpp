#pragma once

#include <cstdint>

namespace Hal::Sitl {

using LoopFunction = void (*)();

/// @brief Initialize the simulator link and signal handling, call before run()
/// @return false on error
bool begin();

/// @brief Call loop at a fixed rate, returns on SIGINT/SIGTERM or fatal error.
/// @return 0 on clean exit, non-zero on error
int run(LoopFunction loop, uint32_t rateHz);

} // namespace Hal::Sitl
