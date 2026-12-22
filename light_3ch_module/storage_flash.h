#pragma once

#include <stdint.h>
#include "module_config.h"

namespace StorageFlash {

// Dual 1 KB Flash pages at the top of 64 KB region (62 KB..64 KB).
// Safe on both STM32F103T8/TB (64 KB / 128 KB) as long as firmware image stays below 0x0800F800.
constexpr uint32_t FLASH_PAGE_A_ADDR     = 0x0800F800UL;
constexpr uint32_t FLASH_PAGE_B_ADDR     = 0x0800FC00UL;
constexpr uint32_t CFG_MAGIC             = 0x4C4D4331UL; // 'LMC1'
constexpr uint16_t CFG_STRUCT_VERSION    = 3;

// Build legacy-compatible default configuration for jumper address 0..15
void buildLegacyDefaults(uint8_t addr, ModulePersistentConfig &cfg);

// Read and validate the newest valid config page; falls back to legacy defaults if empty/corrupt
bool loadConfig(uint8_t addr, ModulePersistentConfig &cfg);

// Compare editable payload with active Flash page and save atomically to alternate page if modified.
bool saveConfig(ModulePersistentConfig &cfg);

// Return initial CAN speed index (0..8) to test first at boot based on persisted Flash value
uint8_t getInitialSpCanIndex(const ModulePersistentConfig &cfg);

// Save detected CAN speed index (0..8) to Flash only if absent or different from active Flash record
bool saveSpCanIfChanged(ModulePersistentConfig &cfg, uint8_t detectedSpCanIdx);

// Returns true if a valid Flash record for the current hardware address exists on Flash
bool hasValidFlashConfig(uint8_t addr);

// Returns true if last Flash save failed
bool hasFlashError();

// CRC-16/CCITT-FALSE utility (poly 0x1021, init 0xFFFF)
uint16_t computeCrc16(const uint8_t *data, uint16_t len);

} // namespace StorageFlash
