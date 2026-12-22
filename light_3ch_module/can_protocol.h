#pragma once

#include <stdint.h>
#include "module_config.h"
#include "output_manager.h"

namespace CanProtocol {

void begin(uint8_t moduleAddr);

// Auto-detect CAN bus baudrate at boot by listening strictly for valid lighting frames.
// Starts with the persisted Flash spCAN speed, scans all 9 speeds in silent mode on mismatch/silence,
// saves the detected speed to Flash only when absent or changed, and switches to normal mode.
bool detectAndLockBaudRate(uint8_t moduleAddr, ModulePersistentConfig &cfg, LightCommandState &cmd);

// Drain CAN RX FIFO, update lighting states, process configuration requests,
// and maintain communication timeout failsafe state.
void process(uint32_t nowMs, uint8_t moduleAddr, ModulePersistentConfig &cfg, LightCommandState &cmd);

uint8_t  getActiveSpCanIndex();
uint32_t getActiveBaudRateBps();
uint32_t getRxLegacyCount();
uint32_t getRxCfgCount();
uint32_t getTxErrorCount();

} // namespace CanProtocol
