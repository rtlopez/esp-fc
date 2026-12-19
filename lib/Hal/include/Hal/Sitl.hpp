#pragma once

#include "Hal/Sitl/Protocol.hpp"
#include <cstdint>

namespace Hal::Sitl {

using LoopFunction = void (*)();

/// @brief Latest state received from the simulator, gravity at rest until the first packet
const StatePacket& state();

/// @brief Latest rc packet received from the simulator side
const RcPacket& rc();

/// @brief Number of rc packets received so far
uint32_t rcCount();

/// @brief Milliseconds since the last rc packet, UINT32_MAX if none was received
uint32_t rcAgeMs();

/// @brief Initialize the simulator link and signal handling, call before run()
/// @param argc argument count, `--cli <file>` loads CLI commands applied by Espfc::load()
/// @return false on error
bool begin(int argc, char** argv);

/// @brief CLI commands loaded from the `--cli` file, nullptr when not provided
const char* cliScript();

/// @brief Call loop at a fixed rate, returns on SIGINT/SIGTERM or fatal error.
/// @return 0 on clean exit, non-zero on error
int run(LoopFunction loop, uint32_t rateHz);

} // namespace Hal::Sitl
