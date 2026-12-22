#include "storage_flash.h"
#include <Arduino.h>
#include <stddef.h>
#include <string.h>

extern "C" {
#include "stm32f1xx_hal.h"
}

namespace StorageFlash {

struct OutputChannelConfigV1 {
  uint8_t funcId;
  uint8_t pwmDay;
  uint8_t pwmNight;
  uint8_t fade10ms;
  uint8_t flags;
  uint8_t pwmBrake;
};

struct ModulePersistentConfigV1 {
  uint32_t magic;
  uint16_t structVersion;
  uint8_t  moduleAddr;
  uint8_t  savedSpCan;
  uint32_t seqNumber;
  OutputChannelConfigV1 outputs[NUM_MODULE_OUTPUTS];
  uint16_t localBlinkPeriodMs;
  uint16_t commTimeoutMs;
  uint16_t crc16;
};

static_assert(sizeof(ModulePersistentConfigV1) == 36,
              "Legacy V1 persistent config size mismatch");

struct ModulePersistentConfigV2Unpadded {
  uint32_t magic;
  uint16_t structVersion;
  uint8_t  moduleAddr;
  uint8_t  savedSpCan;
  uint32_t seqNumber;
  OutputChannelConfig outputs[NUM_MODULE_OUTPUTS];
  uint16_t localBlinkPeriodMs;
  uint16_t commTimeoutMs;
  uint16_t crc16;
  uint16_t compilerPad;
};

static_assert(sizeof(ModulePersistentConfigV2Unpadded) == 44,
              "Legacy V2 unpadded persistent config size mismatch");

static bool    s_hasValidFlash      = false;
static bool    s_flashError         = false;
static uint8_t s_fallbackSavedSpCan = 0; // Inherited speed hint if address jumpers changed

static OutputChannelConfig makeOut(uint8_t funcId, uint8_t pwmDay, uint8_t pwmNight,
                                   uint8_t fade10ms, uint8_t flags, uint8_t pwmBrake,
                                   uint8_t turnMixSide = TURN_MIX_NONE, uint8_t pwmTurnMix = 0) {
  OutputChannelConfig out;
  out.funcId      = funcId;
  out.pwmDay      = pwmDay;
  out.pwmNight    = pwmNight;
  out.fade10ms    = fade10ms;
  out.flags       = flags;
  out.pwmBrake    = pwmBrake;
  out.turnMixSide = turnMixSide;
  out.pwmTurnMix  = pwmTurnMix;
  return out;
}

uint16_t computeCrc16(const uint8_t *data, uint16_t len) {
  uint16_t crc = 0xFFFFu;
  for (uint16_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (uint8_t bit = 0; bit < 8; ++bit) {
      if ((crc & 0x8000u) != 0u) {
        crc = static_cast<uint16_t>((crc << 1) ^ 0x1021u);
      } else {
        crc = static_cast<uint16_t>(crc << 1);
      }
    }
  }
  return crc;
}

static uint16_t computeStructCrc16(const ModulePersistentConfig &rec) {
  return computeCrc16(
      reinterpret_cast<const uint8_t *>(&rec),
      static_cast<uint16_t>(offsetof(ModulePersistentConfig, crc16)));
}

static bool isRecordStructValid(const ModulePersistentConfig &rec) {
  if (rec.magic != CFG_MAGIC || rec.structVersion != CFG_STRUCT_VERSION) {
    return false;
  }
  if (rec.moduleAddr > 0x0Fu || rec.savedSpCan > NUM_CAN_BAUDS) {
    return false;
  }
  if (rec.localBlinkPeriodMs < MIN_BLINK_PERIOD_MS || rec.localBlinkPeriodMs > MAX_BLINK_PERIOD_MS ||
      rec.commTimeoutMs < MIN_COMM_TIMEOUT_MS || rec.commTimeoutMs > MAX_COMM_TIMEOUT_MS) {
    return false;
  }
  for (uint8_t i = 0; i < NUM_MODULE_OUTPUTS; ++i) {
    if (rec.outputs[i].funcId >= FUNC_COUNT ||
        rec.outputs[i].turnMixSide >= TURN_MIX_COUNT ||
        (rec.outputs[i].flags & ~0x07u) != 0u) {
      return false;
    }
  }
  return (rec.crc16 == computeStructCrc16(rec));
}

static bool readV1RecordIfValid(uint32_t pageAddr, uint8_t expectedAddr, bool checkAddr,
                                ModulePersistentConfig &outV3) {
  ModulePersistentConfigV1 v1{};
  memcpy(&v1, reinterpret_cast<const void *>(pageAddr), sizeof(v1));
  if (v1.magic != CFG_MAGIC || v1.structVersion != 1u) {
    return false;
  }
  if (v1.moduleAddr > 0x0Fu || (checkAddr && v1.moduleAddr != (expectedAddr & 0x0Fu))) {
    return false;
  }
  if (v1.savedSpCan > NUM_CAN_BAUDS) {
    return false;
  }
  for (uint8_t i = 0; i < NUM_MODULE_OUTPUTS; ++i) {
    if (v1.outputs[i].funcId >= FUNC_COUNT) {
      return false;
    }
  }
  const uint16_t expectedCrc = computeCrc16(
      reinterpret_cast<const uint8_t *>(&v1),
      static_cast<uint16_t>(offsetof(ModulePersistentConfigV1, crc16)));
  if (v1.crc16 != expectedCrc) {
    return false;
  }

  memset(&outV3, 0, sizeof(outV3));
  outV3.magic              = CFG_MAGIC;
  outV3.structVersion      = CFG_STRUCT_VERSION;
  outV3.moduleAddr         = v1.moduleAddr;
  outV3.savedSpCan         = v1.savedSpCan;
  outV3.seqNumber          = v1.seqNumber;
  outV3.localBlinkPeriodMs = v1.localBlinkPeriodMs;
  outV3.commTimeoutMs      = v1.commTimeoutMs;
  for (uint8_t i = 0; i < NUM_MODULE_OUTPUTS; ++i) {
    outV3.outputs[i].funcId      = v1.outputs[i].funcId;
    outV3.outputs[i].pwmDay      = v1.outputs[i].pwmDay;
    outV3.outputs[i].pwmNight    = v1.outputs[i].pwmNight;
    outV3.outputs[i].fade10ms    = v1.outputs[i].fade10ms;
    outV3.outputs[i].flags       = v1.outputs[i].flags;
    outV3.outputs[i].pwmBrake    = v1.outputs[i].pwmBrake;
    outV3.outputs[i].turnMixSide = TURN_MIX_NONE;
    outV3.outputs[i].pwmTurnMix  = 0u;
  }
  outV3.reservedPad = 0u;
  outV3.crc16       = computeStructCrc16(outV3);
  return true;
}

static bool readV2UnpaddedRecordIfValid(uint32_t pageAddr, uint8_t expectedAddr, bool checkAddr,
                                        ModulePersistentConfig &outV3) {
  ModulePersistentConfigV2Unpadded v2{};
  memcpy(&v2, reinterpret_cast<const void *>(pageAddr), sizeof(v2));
  if (v2.magic != CFG_MAGIC || v2.structVersion != 2u) {
    return false;
  }
  if (v2.moduleAddr > 0x0Fu || (checkAddr && v2.moduleAddr != (expectedAddr & 0x0Fu))) {
    return false;
  }
  if (v2.savedSpCan > NUM_CAN_BAUDS || v2.seqNumber == 0UL || v2.seqNumber == 0xFFFFFFFFUL) {
    return false;
  }
  if (v2.localBlinkPeriodMs < MIN_BLINK_PERIOD_MS || v2.localBlinkPeriodMs > MAX_BLINK_PERIOD_MS ||
      v2.commTimeoutMs < MIN_COMM_TIMEOUT_MS || v2.commTimeoutMs > MAX_COMM_TIMEOUT_MS) {
    return false;
  }
  if (v2.crc16 == 0xFFFFu) {
    return false;
  }
  for (uint8_t i = 0; i < NUM_MODULE_OUTPUTS; ++i) {
    if (v2.outputs[i].funcId >= FUNC_COUNT ||
        v2.outputs[i].turnMixSide >= TURN_MIX_COUNT ||
        (v2.outputs[i].flags & ~0x07u) != 0u) {
      return false;
    }
  }

  memset(&outV3, 0, sizeof(outV3));
  outV3.magic              = CFG_MAGIC;
  outV3.structVersion      = CFG_STRUCT_VERSION;
  outV3.moduleAddr         = v2.moduleAddr;
  outV3.savedSpCan         = v2.savedSpCan;
  outV3.seqNumber          = v2.seqNumber;
  outV3.localBlinkPeriodMs = v2.localBlinkPeriodMs;
  outV3.commTimeoutMs      = v2.commTimeoutMs;
  memcpy(outV3.outputs, v2.outputs, sizeof(outV3.outputs));
  outV3.reservedPad        = 0u;
  outV3.crc16              = computeStructCrc16(outV3);
  return true;
}

static bool readLegacyPageIfValid(uint32_t pageAddr, uint8_t expectedAddr, bool checkAddr,
                                    ModulePersistentConfig &outV3, bool *isUnpaddedV2Out = nullptr) {
  if (readV2UnpaddedRecordIfValid(pageAddr, expectedAddr, checkAddr, outV3)) {
    if (isUnpaddedV2Out) *isUnpaddedV2Out = true;
    return true;
  }
  if (readV1RecordIfValid(pageAddr, expectedAddr, checkAddr, outV3)) {
    if (isUnpaddedV2Out) *isUnpaddedV2Out = false;
    return true;
  }
  if (isUnpaddedV2Out) *isUnpaddedV2Out = false;
  return false;
}

static bool isRecordValid(const ModulePersistentConfig &rec, uint8_t expectedAddr) {
  return isRecordStructValid(rec) && (rec.moduleAddr == (expectedAddr & 0x0Fu));
}

static bool payloadsEqual(const ModulePersistentConfig &a, const ModulePersistentConfig &b) {
  if (a.moduleAddr != b.moduleAddr ||
      a.savedSpCan != b.savedSpCan ||
      a.localBlinkPeriodMs != b.localBlinkPeriodMs ||
      a.commTimeoutMs != b.commTimeoutMs) {
    return false;
  }
  return (memcmp(a.outputs, b.outputs, sizeof(a.outputs)) == 0);
}

static bool readPage(uint32_t pageAddr, ModulePersistentConfig &out) {
  memcpy(&out, reinterpret_cast<const void *>(pageAddr), sizeof(ModulePersistentConfig));
  return true;
}

static bool findNewestValidForAddr(uint8_t addr, ModulePersistentConfig &newestOut,
                                   uint32_t *targetPageOut = nullptr, uint32_t *nextSeqOut = nullptr,
                                   bool *migratedFromV2Out = nullptr) {
  const uint8_t cleanAddr = addr & 0x0Fu;
  if (migratedFromV2Out) {
    *migratedFromV2Out = false;
  }

  ModulePersistentConfig pageA;
  ModulePersistentConfig pageB;
  readPage(FLASH_PAGE_A_ADDR, pageA);
  readPage(FLASH_PAGE_B_ADDR, pageB);

  const bool validA = isRecordValid(pageA, cleanAddr);
  const bool validB = isRecordValid(pageB, cleanAddr);

  if (validA && validB) {
    const int32_t diff = static_cast<int32_t>(pageA.seqNumber - pageB.seqNumber);
    newestOut = (diff >= 0) ? pageA : pageB;
    if (targetPageOut) *targetPageOut = (diff >= 0) ? FLASH_PAGE_B_ADDR : FLASH_PAGE_A_ADDR;
    if (nextSeqOut)    *nextSeqOut    = newestOut.seqNumber + 1UL;
    return true;
  }
  if (validA) {
    newestOut = pageA;
    if (targetPageOut) *targetPageOut = FLASH_PAGE_B_ADDR;
    if (nextSeqOut)    *nextSeqOut    = pageA.seqNumber + 1UL;
    return true;
  }
  if (validB) {
    newestOut = pageB;
    if (targetPageOut) *targetPageOut = FLASH_PAGE_A_ADDR;
    if (nextSeqOut)    *nextSeqOut    = pageB.seqNumber + 1UL;
    return true;
  }

  // Transparent migration for V1 (CRC-verified) and V2 unpadded Flash records
  ModulePersistentConfig legA{};
  ModulePersistentConfig legB{};
  bool isV2A = false;
  bool isV2B = false;
  const bool hasLegA = readLegacyPageIfValid(FLASH_PAGE_A_ADDR, cleanAddr, true, legA, &isV2A);
  const bool hasLegB = readLegacyPageIfValid(FLASH_PAGE_B_ADDR, cleanAddr, true, legB, &isV2B);

  if (hasLegA && hasLegB) {
    const int32_t diff = static_cast<int32_t>(legA.seqNumber - legB.seqNumber);
    const bool pickA   = (diff >= 0);
    newestOut = pickA ? legA : legB;
    if (targetPageOut)     *targetPageOut     = pickA ? FLASH_PAGE_B_ADDR : FLASH_PAGE_A_ADDR;
    if (nextSeqOut)        *nextSeqOut        = newestOut.seqNumber + 1UL;
    if (migratedFromV2Out) *migratedFromV2Out = pickA ? isV2A : isV2B;
    return true;
  }
  if (hasLegA) {
    newestOut = legA;
    if (targetPageOut)     *targetPageOut     = FLASH_PAGE_B_ADDR;
    if (nextSeqOut)        *nextSeqOut        = legA.seqNumber + 1UL;
    if (migratedFromV2Out) *migratedFromV2Out = isV2A;
    return true;
  }
  if (hasLegB) {
    newestOut = legB;
    if (targetPageOut)     *targetPageOut     = FLASH_PAGE_A_ADDR;
    if (nextSeqOut)        *nextSeqOut        = legB.seqNumber + 1UL;
    if (migratedFromV2Out) *migratedFromV2Out = isV2B;
    return true;
  }

  if (targetPageOut) *targetPageOut = FLASH_PAGE_A_ADDR;
  if (nextSeqOut)    *nextSeqOut    = 1UL;
  return false;
}

static bool eraseAndWritePage(uint32_t pageAddr, const ModulePersistentConfig &rec) {
  FLASH_EraseInitTypeDef eraseInit;
  eraseInit.TypeErase   = FLASH_TYPEERASE_PAGES;
  eraseInit.Banks       = FLASH_BANK_1;
  eraseInit.PageAddress = pageAddr;
  eraseInit.NbPages     = 1;

  uint32_t pageError = 0;
  IWDG->KR = 0xAAAAU;
  HAL_FLASH_Unlock();

  if (HAL_FLASHEx_Erase(&eraseInit, &pageError) != HAL_OK || pageError != 0xFFFFFFFFUL) {
    HAL_FLASH_Lock();
    IWDG->KR = 0xAAAAU;
    return false;
  }

  const uint16_t *halfWords = reinterpret_cast<const uint16_t *>(&rec);
  const uint16_t count = static_cast<uint16_t>(sizeof(ModulePersistentConfig) / sizeof(uint16_t));
  for (uint16_t i = 0; i < count; ++i) {
    const uint32_t targetAddr = pageAddr + static_cast<uint32_t>(i) * 2UL;
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, targetAddr, halfWords[i]) != HAL_OK) {
      HAL_FLASH_Lock();
      IWDG->KR = 0xAAAAU;
      return false;
    }
  }

  HAL_FLASH_Lock();
  IWDG->KR = 0xAAAAU;

  // Read-back verification against RAM copy
  ModulePersistentConfig verify;
  readPage(pageAddr, verify);
  return (memcmp(&verify, &rec, sizeof(ModulePersistentConfig)) == 0);
}

void buildLegacyDefaults(uint8_t addr, ModulePersistentConfig &cfg) {
  memset(&cfg, 0, sizeof(cfg));
  cfg.magic              = CFG_MAGIC;
  cfg.structVersion      = CFG_STRUCT_VERSION;
  cfg.moduleAddr         = addr & 0x0Fu;
  cfg.savedSpCan         = 0;
  cfg.seqNumber          = 0;
  cfg.localBlinkPeriodMs = DEFAULT_BLINK_PERIOD_MS;
  cfg.commTimeoutMs      = DEFAULT_COMM_TIMEOUT_MS;

  // Presets matching the 16 historical jumper combinations (PA2..PA5 -> addr 0..15)
  const OutputChannelConfig turnR     = makeOut(FUNC_TURN_RIGHT,          0,   255, 0, 0, 0);
  const OutputChannelConfig turnL     = makeOut(FUNC_TURN_LEFT,           0,   255, 0, 0, 0);
  const OutputChannelConfig headFull  = makeOut(FUNC_HEADLIGHT_FULL,      0,   255, 0, 0, 0);
  const OutputChannelConfig headDN    = makeOut(FUNC_HEADLIGHT_DAY_NIGHT, 127, 255, 0, 0, 0);
  const OutputChannelConfig brakeOnly = makeOut(FUNC_BRAKE,               0,   0,   0, 0, 255);
  const OutputChannelConfig tailBrake = makeOut(FUNC_TAIL_BRAKE,          63,  127, 0, 0, 255);
  const OutputChannelConfig horn      = makeOut(FUNC_HORN,                0,   255, 0, 0, 0);
  const OutputChannelConfig disabled  = makeOut(FUNC_DISABLED,            0,   0,   0, 0, 0);

  switch (cfg.moduleAddr) {
    case 0:  cfg.outputs[0] = turnR;     cfg.outputs[1] = headFull;  cfg.outputs[2] = brakeOnly; break;
    case 1:  cfg.outputs[0] = turnR;     cfg.outputs[1] = headDN;    cfg.outputs[2] = tailBrake; break;
    case 2:  cfg.outputs[0] = turnL;     cfg.outputs[1] = headFull;  cfg.outputs[2] = brakeOnly; break;
    case 3:  cfg.outputs[0] = turnL;     cfg.outputs[1] = headDN;    cfg.outputs[2] = tailBrake; break;
    case 4:  cfg.outputs[0] = turnR;     cfg.outputs[1] = headFull;  cfg.outputs[2] = horn;      break;
    case 5:  cfg.outputs[0] = turnR;     cfg.outputs[1] = headDN;    cfg.outputs[2] = horn;      break;
    case 6:  cfg.outputs[0] = turnL;     cfg.outputs[1] = headFull;  cfg.outputs[2] = horn;      break;
    case 7:  cfg.outputs[0] = turnL;     cfg.outputs[1] = headDN;    cfg.outputs[2] = horn;      break;
    case 8:  cfg.outputs[0] = turnR;     cfg.outputs[1] = turnL;     cfg.outputs[2] = headFull;  break;
    case 9:  cfg.outputs[0] = turnR;     cfg.outputs[1] = turnL;     cfg.outputs[2] = headDN;    break;
    case 10: cfg.outputs[0] = turnR;     cfg.outputs[1] = turnL;     cfg.outputs[2] = horn;      break;
    case 11: cfg.outputs[0] = headFull;  cfg.outputs[1] = horn;      cfg.outputs[2] = brakeOnly; break;
    case 12: cfg.outputs[0] = headDN;    cfg.outputs[1] = horn;      cfg.outputs[2] = brakeOnly; break;
    case 13: cfg.outputs[0] = headDN;    cfg.outputs[1] = headFull;  cfg.outputs[2] = brakeOnly; break;
    case 14: cfg.outputs[0] = headDN;    cfg.outputs[1] = headFull;  cfg.outputs[2] = tailBrake; break;
    default: cfg.outputs[0] = disabled;  cfg.outputs[1] = disabled;  cfg.outputs[2] = disabled;  break;
  }

  cfg.reservedPad = 0u;
  cfg.crc16       = computeStructCrc16(cfg);
}

bool loadConfig(uint8_t addr, ModulePersistentConfig &cfg) {
  const uint8_t cleanAddr = addr & 0x0Fu;
  s_fallbackSavedSpCan = 0;

  ModulePersistentConfig newest{};
  bool migratedFromV2 = false;
  if (findNewestValidForAddr(cleanAddr, newest, nullptr, nullptr, &migratedFromV2)) {
    cfg = newest;
    s_hasValidFlash = true;
    if (migratedFromV2) {
      // Immediately promote unpadded V2 record to CRC-16 verified V3 layout in Flash
      saveConfig(cfg);
    }
    return true;
  }

  // If jumpers changed, still reuse any previously learned CAN baudrate from valid V3, V2 or V1 Flash pages
  ModulePersistentConfig pageA;
  ModulePersistentConfig pageB;
  readPage(FLASH_PAGE_A_ADDR, pageA);
  readPage(FLASH_PAGE_B_ADDR, pageB);
  const bool hasV3A = isRecordStructValid(pageA);
  const bool hasV3B = isRecordStructValid(pageB);
  ModulePersistentConfig recA = pageA;
  ModulePersistentConfig recB = pageB;
  const bool validAnyA = hasV3A || readLegacyPageIfValid(FLASH_PAGE_A_ADDR, cleanAddr, false, recA);
  const bool validAnyB = hasV3B || readLegacyPageIfValid(FLASH_PAGE_B_ADDR, cleanAddr, false, recB);

  const bool anyA = validAnyA && (recA.savedSpCan >= 1u) && (recA.savedSpCan <= NUM_CAN_BAUDS);
  const bool anyB = validAnyB && (recB.savedSpCan >= 1u) && (recB.savedSpCan <= NUM_CAN_BAUDS);
  if (anyA && anyB) {
    const int32_t diff = static_cast<int32_t>(recA.seqNumber - recB.seqNumber);
    s_fallbackSavedSpCan = (diff >= 0) ? recA.savedSpCan : recB.savedSpCan;
  } else if (anyA) {
    s_fallbackSavedSpCan = recA.savedSpCan;
  } else if (anyB) {
    s_fallbackSavedSpCan = recB.savedSpCan;
  }

  buildLegacyDefaults(cleanAddr, cfg);
  s_hasValidFlash = false;
  return false;
}

bool saveConfig(ModulePersistentConfig &cfg) {
  const uint8_t cleanAddr = cfg.moduleAddr & 0x0Fu;
  if (cfg.savedSpCan > NUM_CAN_BAUDS) {
    cfg.savedSpCan = 0u;
  }

  ModulePersistentConfig newest{};
  uint32_t targetPage = FLASH_PAGE_A_ADDR;
  uint32_t nextSeq    = 1UL;
  findNewestValidForAddr(cleanAddr, newest, &targetPage, &nextSeq);

  // Only skip erasing/writing Flash when an active V3 record in Flash already holds identical payload
  ModulePersistentConfig pageA;
  ModulePersistentConfig pageB;
  readPage(FLASH_PAGE_A_ADDR, pageA);
  readPage(FLASH_PAGE_B_ADDR, pageB);
  const bool validV3A = isRecordValid(pageA, cleanAddr);
  const bool validV3B = isRecordValid(pageB, cleanAddr);
  if (validV3A || validV3B) {
    const ModulePersistentConfig *activeV3 = nullptr;
    if (validV3A && validV3B) {
      const int32_t diff = static_cast<int32_t>(pageA.seqNumber - pageB.seqNumber);
      activeV3 = (diff >= 0) ? &pageA : &pageB;
    } else {
      activeV3 = validV3A ? &pageA : &pageB;
    }
    if (payloadsEqual(cfg, *activeV3)) {
      cfg.magic         = CFG_MAGIC;
      cfg.structVersion = CFG_STRUCT_VERSION;
      cfg.moduleAddr    = cleanAddr;
      cfg.seqNumber     = activeV3->seqNumber;
      cfg.reservedPad   = 0u;
      cfg.crc16         = activeV3->crc16;
      s_hasValidFlash   = true;
      s_flashError      = false;
      return true;
    }
  }

  cfg.magic         = CFG_MAGIC;
  cfg.structVersion = CFG_STRUCT_VERSION;
  cfg.moduleAddr    = cleanAddr;
  cfg.seqNumber     = nextSeq;
  cfg.reservedPad   = 0u;
  cfg.crc16         = computeStructCrc16(cfg);

  bool ok = eraseAndWritePage(targetPage, cfg);
  if (ok) {
    ok = isRecordValid(*reinterpret_cast<const ModulePersistentConfig *>(targetPage), cleanAddr);
  }
  if (ok) {
    s_hasValidFlash = true;
    s_flashError    = false;
  } else {
    s_flashError = true;
  }
  return ok;
}

uint8_t getInitialSpCanIndex(const ModulePersistentConfig &cfg) {
  if (cfg.savedSpCan >= 1u && cfg.savedSpCan <= NUM_CAN_BAUDS) {
    return static_cast<uint8_t>(cfg.savedSpCan - 1u);
  }
  if (s_fallbackSavedSpCan >= 1u && s_fallbackSavedSpCan <= NUM_CAN_BAUDS) {
    return static_cast<uint8_t>(s_fallbackSavedSpCan - 1u);
  }
  return DEFAULT_SPCAN_INDEX;
}

bool saveSpCanIfChanged(ModulePersistentConfig &cfg, uint8_t detectedSpCanIdx) {
  const uint8_t idx = (detectedSpCanIdx < NUM_CAN_BAUDS) ? detectedSpCanIdx : DEFAULT_SPCAN_INDEX;
  const uint8_t encoded = static_cast<uint8_t>(idx + 1u);

  // Never erase/program Flash if the active Flash record already stores this exact CAN speed
  ModulePersistentConfig newest{};
  if (findNewestValidForAddr(cfg.moduleAddr, newest) && newest.savedSpCan == encoded) {
    cfg.savedSpCan  = encoded;
    s_hasValidFlash = true;
    return true;
  }

  cfg.savedSpCan = encoded;
  return saveConfig(cfg);
}

bool hasValidFlashConfig(uint8_t addr) {
  ModulePersistentConfig dummy{};
  return findNewestValidForAddr(addr, dummy);
}

bool hasFlashError() {
  return s_flashError;
}

} // namespace StorageFlash
