#include "can_protocol.h"
#include <Arduino.h>
#include <STM32_CAN.h>
#include "storage_flash.h"

namespace CanProtocol {

// Preserve STM32_CAN instance name compatible with legacy code
static STM32_CAN s_can(CAN1, DEF);

static uint8_t  s_activeSpCanIndex = DEFAULT_SPCAN_INDEX;
static uint32_t s_lastLegacyRxMs   = 0;
static uint32_t s_lastTxFreeMs     = 0;
static bool     s_hasReceivedOnce  = false;
static uint32_t s_rxLegacyCount    = 0;
static uint32_t s_rxCfgCount       = 0;
static uint32_t s_txErrorCount     = 0;

static constexpr uint8_t  MAX_RX_PER_TICK          = 16;
static constexpr uint32_t OUTPUT_UPDATE_PERIOD_MS  = 10UL;
static constexpr uint32_t CAN_TX_STALL_TIMEOUT_MS  = 150UL;

// 9 CAN baudrates indexed identically to main display spCAN (0..8)
static constexpr uint32_t BAUD_TABLE[NUM_CAN_BAUDS] = {
  10000UL, 20000UL, 50000UL, 75000UL, 100000UL,
  125000UL, 250000UL, 500000UL, 1000000UL
};

// Probe order biased toward the most common VESC/display speeds after testing saved speed
static constexpr uint8_t SCAN_ORDER[NUM_CAN_BAUDS] = {
  6u, // 250 kbps
  5u, // 125 kbps
  7u, // 500 kbps
  8u, // 1000 kbps
  4u, // 100 kbps
  3u, // 75 kbps
  2u, // 50 kbps
  1u, // 20 kbps
  0u  // 10 kbps
};

static uint32_t spCanToBps(uint8_t spCanIdx) {
  return (spCanIdx < NUM_CAN_BAUDS) ? BAUD_TABLE[spCanIdx] : BAUD_TABLE[DEFAULT_SPCAN_INDEX];
}

static void configureFilterBank0AcceptAll() {
  // Force hardware filter Bank 0 to accept-all (32-bit mask, FIFO0) directly via registers
  // so STM32_CAN::start() cannot leave filters uninitialized after a hot-plug HAL error.
  CAN1->FMR   |= CAN_FMR_FINIT;
  CAN1->FA1R  &= ~1UL;
  CAN1->FS1R  |= 1UL;
  CAN1->FM1R  &= ~1UL;
  CAN1->FFA1R &= ~1UL;
  CAN1->sFilterRegister[0].FR1 = 0UL;
  CAN1->sFilterRegister[0].FR2 = 0UL;
  CAN1->FA1R  |= 1UL;
  CAN1->FMR   &= ~CAN_FMR_FINIT;
}

static void drainHardwareFifo0AndRing() {
  // bxCAN FIFO0 holds up to 3 hardware mailboxes; cap iterations defensively
  for (uint8_t i = 0; i < 8u && ((CAN1->RF0R & CAN_RF0R_FMP0) != 0UL); ++i) {
    CAN1->RF0R |= CAN_RF0R_RFOM0;
  }
  CAN_message_t discard{};
  while (s_can.read(discard)) {
  }
}

static bool isHardwareConfiguredHealthy() {
  if ((CAN1->MCR & (CAN_MCR_INRQ | CAN_MCR_SLEEP)) != 0UL) {
    return false;
  }
  if ((CAN1->MSR & (CAN_MSR_INAK | CAN_MSR_SLAK)) != 0UL) {
    return false;
  }
  if ((CAN1->FA1R & 1UL) == 0UL || (CAN1->IER & CAN_IER_FMPIE0) == 0UL) {
    return false;
  }
  return true;
}

static bool applyBitTimingRegisters(uint16_t prescaler, uint8_t bs1, uint8_t bs2,
                                    uint8_t sjw, bool silentMode) {
  CAN1->MCR &= ~CAN_MCR_SLEEP;
  const uint32_t wakeStartMs = millis();
  while ((CAN1->MSR & CAN_MSR_SLAK) != 0UL) {
    if ((millis() - wakeStartMs) > 10UL) {
      break;
    }
  }

  const uint32_t enterStartMs = millis();
  CAN1->MCR |= CAN_MCR_INRQ;
  while ((CAN1->MSR & CAN_MSR_INAK) == 0UL) {
    if ((millis() - enterStartMs) > 50UL) {
      CAN1->MCR &= ~CAN_MCR_INRQ;
      return false;
    }
  }

  const uint32_t modeBits = silentMode ? CAN_BTR_SILM : 0UL;
  const uint32_t btr = modeBits |
      (static_cast<uint32_t>((sjw - 1U) & 0x03U) << CAN_BTR_SJW_Pos) |
      (static_cast<uint32_t>((bs2 - 1U) & 0x07U) << CAN_BTR_TS2_Pos) |
      (static_cast<uint32_t>((bs1 - 1U) & 0x0FU) << CAN_BTR_TS1_Pos) |
      (static_cast<uint32_t>((prescaler - 1U) & 0x3FFU) << CAN_BTR_BRP_Pos);
  CAN1->BTR = btr;

  // Enforce standard CAN auto-retransmission and automatic bus-off recovery
  CAN1->MCR &= ~CAN_MCR_NART;
  CAN1->MCR |= CAN_MCR_ABOM;

  configureFilterBank0AcceptAll();
  drainHardwareFifo0AndRing();
  CAN1->IER |= (CAN_IER_FMPIE0 | CAN_IER_TMEIE);

  CAN1->MCR &= ~CAN_MCR_INRQ;
  const uint32_t exitStartMs = millis();
  while ((CAN1->MSR & CAN_MSR_INAK) != 0UL) {
    if ((millis() - exitStartMs) > 50UL) {
      return false;
    }
  }

  drainHardwareFifo0AndRing();
  CAN1->ESR = CAN_ESR_LEC;
  return true;
}

static bool applyCustomCanBitTiming(uint8_t spCanIdx, uint32_t bps, bool silentMode) {
  const uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();

  uint16_t presc = 0;
  uint8_t  bs1   = 13;
  uint8_t  bs2   = 2;
  uint8_t  sjw   = 1;

  if (pclk1 == 36000000UL) {
    switch (spCanIdx) {
      case 8: presc = 3;   bs1 = 9;  bs2 = 2; sjw = 1; break; // 1000k: 12 TQ, SP 83.3%
      case 7: presc = 4;   bs1 = 14; bs2 = 3; sjw = 2; break; //  500k: 18 TQ, SP 83.3%
      case 6: presc = 9;   bs1 = 13; bs2 = 2; sjw = 1; break; //  250k: 16 TQ, SP 87.5%
      case 5: presc = 18;  bs1 = 13; bs2 = 2; sjw = 1; break; //  125k: 16 TQ, SP 87.5%
      case 4: presc = 24;  bs1 = 12; bs2 = 2; sjw = 1; break; //  100k: 15 TQ, SP 86.7%
      case 3: presc = 30;  bs1 = 13; bs2 = 2; sjw = 1; break; //   75k: 16 TQ, SP 87.5%
      case 2: presc = 45;  bs1 = 13; bs2 = 2; sjw = 1; break; //   50k: 16 TQ, SP 87.5%
      case 1: presc = 120; bs1 = 12; bs2 = 2; sjw = 1; break; //   20k: 15 TQ, SP 86.7%
      case 0: presc = 225; bs1 = 13; bs2 = 2; sjw = 1; break; //   10k: 16 TQ, SP 87.5%
      default: break;
    }
  } else if (pclk1 == 32000000UL) {
    // STM32F103TBU6 default HSI clock (64 MHz sys / 32 MHz APB1):
    // 16 TQ with BS1=13, BS2=2 (SP 87.5%) hits 0.00% error on 8 of 9 speeds.
    switch (spCanIdx) {
      case 8: presc = 2;   bs1 = 13; bs2 = 2; sjw = 1; break; // 1000k: 16 TQ, 0.00%
      case 7: presc = 4;   bs1 = 13; bs2 = 2; sjw = 1; break; //  500k: 16 TQ, 0.00%
      case 6: presc = 8;   bs1 = 13; bs2 = 2; sjw = 1; break; //  250k: 16 TQ, 0.00%
      case 5: presc = 16;  bs1 = 13; bs2 = 2; sjw = 1; break; //  125k: 16 TQ, 0.00%
      case 4: presc = 20;  bs1 = 13; bs2 = 2; sjw = 1; break; //  100k: 16 TQ, 0.00%
      case 3: presc = 25;  bs1 = 13; bs2 = 3; sjw = 2; break; //   75k: 17 TQ, +0.39%, SP 82.4%
      case 2: presc = 40;  bs1 = 13; bs2 = 2; sjw = 1; break; //   50k: 16 TQ, 0.00%
      case 1: presc = 100; bs1 = 13; bs2 = 2; sjw = 1; break; //   20k: 16 TQ, 0.00%
      case 0: presc = 200; bs1 = 13; bs2 = 2; sjw = 1; break; //   10k: 16 TQ, 0.00%
      default: break;
    }
  }

  if (presc == 0) {
    uint32_t bestErr = 0xFFFFFFFFUL;
    for (uint8_t candTq = 16; candTq >= 10; --candTq) {
      const uint32_t denom = bps * static_cast<uint32_t>(candTq);
      if (denom == 0UL) {
        continue;
      }
      const uint32_t p = (pclk1 + (denom / 2UL)) / denom;
      if (p < 1UL || p > 1024UL) {
        continue;
      }
      const uint32_t actual = pclk1 / (p * static_cast<uint32_t>(candTq));
      const uint32_t err    = (actual > bps) ? (actual - bps) : (bps - actual);
      if (err < bestErr) {
        bestErr = err;
        presc   = static_cast<uint16_t>(p);
        bs2     = (candTq >= 14u) ? 2u : 1u;
        bs1     = static_cast<uint8_t>(candTq - 1u - bs2);
        if (bs1 > 16u) {
          bs1 = 16u;
          bs2 = static_cast<uint8_t>(candTq - 1u - bs1);
        }
        sjw = 1u;
        if (err == 0UL) {
          break;
        }
      }
    }
  }

  if (presc > 0) {
    return applyBitTimingRegisters(presc, bs1, bs2, sjw, silentMode);
  }
  return false;
}

static bool setCanSpeedByIndex(uint8_t spCanIdx, bool silentMode) {
  const uint8_t cleanIdx = (spCanIdx < NUM_CAN_BAUDS) ? spCanIdx : DEFAULT_SPCAN_INDEX;
  s_activeSpCanIndex     = cleanIdx;
  const uint32_t bps     = spCanToBps(cleanIdx);
  return applyCustomCanBitTiming(cleanIdx, bps, silentMode);
}

static bool isValidLightingFrame(const CAN_message_t &rxMsg) {
  if (rxMsg.flags.extended == 0 || rxMsg.flags.remote != 0) {
    return false;
  }

  // Accept all 8 lighting/turn-active bits in buf[3] on 0x00002000 broadcast frames
  if (rxMsg.id == CAN_ID_LEGACY_LIGHT) {
    return (rxMsg.len == 4u) &&
           (rxMsg.buf[0] == 0u) &&
           (rxMsg.buf[1] == 0u) &&
           (rxMsg.buf[2] == 0u);
  }

  // Or genuine module configuration commands addressed by the display (version 1)
  if ((rxMsg.id & CAN_EXT_CFG_MASK) == CAN_EXT_CFG_BASE) {
    if (rxMsg.len < 2u || rxMsg.len > 8u || rxMsg.buf[0] != CAN_CFG_PROTO_VER) {
      return false;
    }
    const uint8_t cmdCode = static_cast<uint8_t>((rxMsg.id >> 4) & 0x0Fu);
    return (cmdCode == MOD_CMD_PING) ||
           (cmdCode == MOD_CMD_GET_CFG) ||
           (cmdCode == MOD_CMD_SET_OUT) ||
           (cmdCode == MOD_CMD_SET_GLOBAL);
  }

  return false;
}

static uint32_t buildCfgCanId(ModCfgCmd cmd, uint8_t addr) {
  return CAN_EXT_CFG_BASE | (static_cast<uint32_t>(cmd & 0x0Fu) << 4) | static_cast<uint32_t>(addr & 0x0Fu);
}

static void abortStalledTxIfNeeded(uint32_t nowMs) {
  constexpr uint32_t ALL_TME = (CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2);
  if ((CAN1->TSR & ALL_TME) == ALL_TME) {
    s_lastTxFreeMs = nowMs;
    return;
  }
  if ((nowMs - s_lastTxFreeMs) >= CAN_TX_STALL_TIMEOUT_MS) {
    CAN1->TSR      = CAN_TSR_ABRQ0 | CAN_TSR_ABRQ1 | CAN_TSR_ABRQ2;
    s_lastTxFreeMs = nowMs;
    ++s_txErrorCount;
  }
}

static void sendFrame(uint32_t id, uint8_t len, const uint8_t *payload) {
  abortStalledTxIfNeeded(millis());
  CAN_message_t txMsg{};
  txMsg.id             = id;
  txMsg.flags.extended = 1;
  txMsg.flags.remote   = 0;
  txMsg.len            = (len > 8u) ? 8u : len;
  for (uint8_t i = 0; i < txMsg.len; ++i) {
    txMsg.buf[i] = payload[i];
  }
  if (!s_can.write(txMsg)) {
    ++s_txErrorCount;
  }
}

static void sendAck(uint8_t addr, uint8_t ackedCmd, uint8_t target, ModAckCode code) {
  uint8_t buf[4] = { CAN_CFG_PROTO_VER, ackedCmd, target, static_cast<uint8_t>(code) };
  sendFrame(buildCfgCanId(MOD_CMD_ACK, addr), sizeof(buf), buf);
}

static void sendPong(uint8_t addr, uint8_t seq, const ModulePersistentConfig &cfg, const LightCommandState &cmd) {
  uint8_t statusFlags = 0;
  if (StorageFlash::hasValidFlashConfig(addr)) {
    statusFlags |= 0x01u;
  }
  if (cmd.commAlive) {
    statusFlags |= 0x02u;
  }
  if (StorageFlash::hasFlashError()) {
    statusFlags |= 0x04u;
  }

  uint8_t buf[8] = {
    CAN_CFG_PROTO_VER,
    seq,
    MOD_FW_MAJOR,
    MOD_FW_MINOR,
    statusFlags,
    0x07u, // Capabilities bitmask: OUT1, OUT2, OUT3 all PWM + fade capable
    static_cast<uint8_t>((cfg.crc16 >> 8) & 0xFFu),
    static_cast<uint8_t>(cfg.crc16 & 0xFFu)
  };
  sendFrame(buildCfgCanId(MOD_CMD_PONG, addr), sizeof(buf), buf);
}

static void handleLegacyFrame(uint32_t nowMs, const CAN_message_t &rxMsg, LightCommandState &cmd) {
  if (rxMsg.len < 4u) {
    return;
  }
  const uint8_t bits = rxMsg.buf[3];
  cmd.brake           = (bits & LBIT_BRAKE)      != 0u;
  cmd.headlight       = (bits & LBIT_HEADLIGHT)  != 0u;
  cmd.turnRight       = (bits & LBIT_TURN_RIGHT) != 0u;
  cmd.turnLeft        = (bits & LBIT_TURN_LEFT)  != 0u;
  cmd.turnRightActive = ((bits & LBIT_TURN_RIGHT_ACTIVE) != 0u) || cmd.turnRight;
  cmd.turnLeftActive  = ((bits & LBIT_TURN_LEFT_ACTIVE)  != 0u) || cmd.turnLeft;
  cmd.horn            = (bits & LBIT_HORN)       != 0u;
  cmd.highBeam        = (bits & LBIT_HIGH_BEAM)  != 0u;
  cmd.commAlive       = true;

  s_lastLegacyRxMs  = nowMs;
  s_hasReceivedOnce = true;
  ++s_rxLegacyCount;
}

static void handleConfigFrame(uint8_t moduleAddr, const CAN_message_t &rxMsg,
                              ModulePersistentConfig &cfg, const LightCommandState &cmd) {
  const uint8_t cmdCode    = static_cast<uint8_t>((rxMsg.id >> 4) & 0x0Fu);
  const uint8_t targetAddr = static_cast<uint8_t>(rxMsg.id & 0x0Fu);
  if (targetAddr != (moduleAddr & 0x0Fu)) {
    return;
  }
  if (rxMsg.len < 2u) {
    return;
  }
  if (rxMsg.buf[0] != CAN_CFG_PROTO_VER) {
    sendAck(moduleAddr, cmdCode, rxMsg.buf[1], MOD_ACK_ERR_VERSION);
    return;
  }

  ++s_rxCfgCount;

  switch (cmdCode) {
    case MOD_CMD_PING:
      sendPong(moduleAddr, rxMsg.buf[1], cfg, cmd);
      break;

    case MOD_CMD_GET_CFG: {
      const uint8_t target = rxMsg.buf[1];
      if (target < NUM_MODULE_OUTPUTS) {
        const OutputChannelConfig &o = cfg.outputs[target];
        const uint8_t packedFlags = static_cast<uint8_t>((o.flags & 0x07u) | ((o.turnMixSide & 0x03u) << 3));
        uint8_t buf[8] = {
          CAN_CFG_PROTO_VER,
          target,
          o.funcId,
          o.pwmDay,
          o.pwmNight,
          o.fade10ms,
          packedFlags,
          o.pwmBrake
        };
        sendFrame(buildCfgCanId(MOD_CMD_CFG_RESP, moduleAddr), sizeof(buf), buf);
      } else if (target == 0xFEu) {
        uint8_t buf[8] = {
          CAN_CFG_PROTO_VER,
          0xFEu,
          cfg.outputs[0].turnMixSide,
          cfg.outputs[0].pwmTurnMix,
          cfg.outputs[1].turnMixSide,
          cfg.outputs[1].pwmTurnMix,
          cfg.outputs[2].turnMixSide,
          cfg.outputs[2].pwmTurnMix
        };
        sendFrame(buildCfgCanId(MOD_CMD_CFG_RESP, moduleAddr), sizeof(buf), buf);
      } else if (target == 0xFFu) {
        uint8_t buf[8] = {
          CAN_CFG_PROTO_VER,
          0xFFu,
          static_cast<uint8_t>((cfg.localBlinkPeriodMs >> 8) & 0xFFu),
          static_cast<uint8_t>(cfg.localBlinkPeriodMs & 0xFFu),
          static_cast<uint8_t>((cfg.commTimeoutMs >> 8) & 0xFFu),
          static_cast<uint8_t>(cfg.commTimeoutMs & 0xFFu),
          MOD_FW_MAJOR,
          MOD_FW_MINOR
        };
        sendFrame(buildCfgCanId(MOD_CMD_CFG_RESP, moduleAddr), sizeof(buf), buf);
      } else {
        sendAck(moduleAddr, cmdCode, target, MOD_ACK_ERR_TARGET);
      }
      break;
    }

    case MOD_CMD_SET_OUT: {
      const uint8_t target = rxMsg.buf[1];
      if ((target & 0xF0u) == 0x10u) {
        const uint8_t outIdx = static_cast<uint8_t>(target & 0x0Fu);
        if (outIdx >= NUM_MODULE_OUTPUTS) {
          sendAck(moduleAddr, cmdCode, target, MOD_ACK_ERR_TARGET);
          break;
        }
        if (rxMsg.len < 4u) {
          sendAck(moduleAddr, cmdCode, target, MOD_ACK_ERR_RANGE);
          break;
        }
        const uint8_t mixSide = rxMsg.buf[2];
        if (mixSide >= TURN_MIX_COUNT) {
          sendAck(moduleAddr, cmdCode, target, MOD_ACK_ERR_RANGE);
          break;
        }
        cfg.outputs[outIdx].turnMixSide = mixSide;
        cfg.outputs[outIdx].pwmTurnMix  = rxMsg.buf[3];
        OutputManager::onConfigChanged(cfg);
        const bool saved = StorageFlash::saveConfig(cfg);
        sendAck(moduleAddr, cmdCode, target, saved ? MOD_ACK_OK : MOD_ACK_ERR_FLASH);
        break;
      }

      if (rxMsg.len < 8u) {
        sendAck(moduleAddr, cmdCode, target, MOD_ACK_ERR_RANGE);
        break;
      }
      if (target >= NUM_MODULE_OUTPUTS) {
        sendAck(moduleAddr, cmdCode, target, MOD_ACK_ERR_TARGET);
        break;
      }
      const uint8_t funcId = rxMsg.buf[2];
      if (funcId >= FUNC_COUNT) {
        sendAck(moduleAddr, cmdCode, target, MOD_ACK_ERR_FUNC);
        break;
      }

      OutputChannelConfig &o = cfg.outputs[target];
      o.funcId   = funcId;
      o.pwmDay   = rxMsg.buf[3];
      o.pwmNight = rxMsg.buf[4];
      o.fade10ms = rxMsg.buf[5];
      o.flags    = rxMsg.buf[6] & 0x07u;
      const uint8_t packedSide = static_cast<uint8_t>((rxMsg.buf[6] >> 3) & 0x03u);
      if (packedSide < TURN_MIX_COUNT) {
        o.turnMixSide = packedSide;
      }
      o.pwmBrake = rxMsg.buf[7];

      OutputManager::onConfigChanged(cfg);
      const bool saved = StorageFlash::saveConfig(cfg);
      sendAck(moduleAddr, cmdCode, target, saved ? MOD_ACK_OK : MOD_ACK_ERR_FLASH);
      break;
    }

    case MOD_CMD_SET_GLOBAL: {
      if (rxMsg.len < 6u) {
        sendAck(moduleAddr, cmdCode, 0xFFu, MOD_ACK_ERR_RANGE);
        break;
      }
      const uint8_t action = rxMsg.buf[5];
      if (action == 2u) {
        // Explicit reset to historical defaults while keeping learned CAN speed
        StorageFlash::buildLegacyDefaults(moduleAddr, cfg);
        cfg.savedSpCan = static_cast<uint8_t>(s_activeSpCanIndex + 1u);
        OutputManager::onConfigChanged(cfg);
        const bool saved = StorageFlash::saveConfig(cfg);
        sendAck(moduleAddr, cmdCode, 0xFFu, saved ? MOD_ACK_OK : MOD_ACK_ERR_FLASH);
        break;
      }

      const uint16_t blinkMs = static_cast<uint16_t>((static_cast<uint16_t>(rxMsg.buf[1]) << 8) | rxMsg.buf[2]);
      const uint16_t toMs    = static_cast<uint16_t>((static_cast<uint16_t>(rxMsg.buf[3]) << 8) | rxMsg.buf[4]);
      if (blinkMs < MIN_BLINK_PERIOD_MS || blinkMs > MAX_BLINK_PERIOD_MS ||
          toMs < MIN_COMM_TIMEOUT_MS || toMs > MAX_COMM_TIMEOUT_MS) {
        sendAck(moduleAddr, cmdCode, 0xFFu, MOD_ACK_ERR_RANGE);
        break;
      }

      cfg.localBlinkPeriodMs = blinkMs;
      cfg.commTimeoutMs      = toMs;
      bool saved = true;
      if (action == 1u) {
        saved = StorageFlash::saveConfig(cfg);
      }
      sendAck(moduleAddr, cmdCode, 0xFFu, saved ? MOD_ACK_OK : MOD_ACK_ERR_FLASH);
      break;
    }

    default:
      break;
  }
}

static void dispatchValidRxFrame(uint32_t nowMs, uint8_t moduleAddr, const CAN_message_t &rxMsg,
                                 ModulePersistentConfig &cfg, LightCommandState &cmd) {
  if (rxMsg.flags.extended == 0 || rxMsg.flags.remote != 0) {
    return;
  }
  if (rxMsg.id == CAN_ID_LEGACY_LIGHT) {
    handleLegacyFrame(nowMs, rxMsg, cmd);
  } else if ((rxMsg.id & CAN_EXT_CFG_MASK) == CAN_EXT_CFG_BASE) {
    handleConfigFrame(moduleAddr, rxMsg, cfg, cmd);
  }
}

static uint32_t getProbeWindowMs(uint8_t candIdx, bool silentMode, bool allowEarlyAbort) {
  if (!allowEarlyAbort) {
    if (silentMode) {
      if (candIdx == 0u) return 180UL; // 10 kbps
      if (candIdx == 1u) return 140UL; // 20 kbps
      return 130UL;                    // 50k..1000k: persisted speed silent check
    }
    if (candIdx == 0u) return 160UL;
    if (candIdx == 1u) return 110UL;
    return 90UL;                       // NORMAL fallback for display-alone bus
  }
  if (candIdx == 0u) return 150UL;     // 10 kbps
  if (candIdx == 1u) return 80UL;      // 20 kbps
  return 65UL;                         // 50k..1000k (covers 50 ms lighting broadcast)
}

static bool probeBaudIndex(uint8_t candIdx, bool silentMode, bool allowEarlyAbort,
                           uint8_t moduleAddr, ModulePersistentConfig &cfg,
                           LightCommandState &cmd, uint32_t &lastOutputTickMs) {
  setCanSpeedByIndex(candIdx, silentMode);

  uint32_t windowMs            = getProbeWindowMs(candIdx, silentMode, allowEarlyAbort);
  const uint32_t startMs       = millis();
  bool     sawAnyValidCanFrame = false;
  bool     extendedForWait     = false;
  bool     syncResetDone       = false;
  uint32_t lastErrWindowMs     = startMs;
  uint8_t  prevRec             = 0u;
  uint8_t  errWindows          = 0u;
  CAN_message_t rxMsg{};

  while ((millis() - startMs) < windowMs) {
    IWDG->KR = 0xAAAAU;
    const uint32_t nowMs = millis();

    // Keep PWM/DRL outputs serviced smoothly at 100 Hz while scanning
    if ((nowMs - lastOutputTickMs) >= OUTPUT_UPDATE_PERIOD_MS) {
      lastOutputTickMs = nowMs;
      OutputManager::update(nowMs, cfg, cmd);
    }

    uint8_t count = 0;
    while (count < MAX_RX_PER_TICK && s_can.read(rxMsg)) {
      ++count;
      sawAnyValidCanFrame = true;

      if (isValidLightingFrame(rxMsg)) {
        const CAN_message_t lockedMsg = rxMsg;
        if (silentMode) {
          setCanSpeedByIndex(candIdx, false);
        }
        // Persist detected speed only if Flash had none or held a different speed
        StorageFlash::saveSpCanIfChanged(cfg, candIdx);
        dispatchValidRxFrame(nowMs, moduleAddr, lockedMsg, cfg, cmd);

        // Drain any remaining queued messages already sitting at the locked speed
        uint8_t drainCount = 0;
        while (drainCount < MAX_RX_PER_TICK && s_can.read(rxMsg)) {
          ++drainCount;
          dispatchValidRxFrame(nowMs, moduleAddr, rxMsg, cfg, cmd);
        }
        return true;
      }

      // A hardware-valid non-lighting frame (e.g. VESC status) confirms this baudrate is live:
      // extend once to wait for the slower 50 ms / 120 ms lighting frame instead of hopping away.
      if (!extendedForWait) {
        extendedForWait = true;
        const uint32_t extTarget = (candIdx == 0u) ? 200UL : 140UL;
        if (windowMs < extTarget) {
          windowMs = extTarget;
        }
      }
    }

    // Early-abort on non-persisted scan candidates only after sync settle and repeated error windows
    if (allowEarlyAbort && !sawAnyValidCanFrame) {
      const uint32_t elapsed = nowMs - startMs;
      if (elapsed >= 3UL) {
        if (!syncResetDone) {
          syncResetDone   = true;
          CAN1->ESR       = CAN_ESR_LEC;
          prevRec         = static_cast<uint8_t>((CAN1->ESR & CAN_ESR_REC_Msk) >> CAN_ESR_REC_Pos);
          lastErrWindowMs = nowMs;
        } else if ((nowMs - lastErrWindowMs) >= 8UL) {
          const uint32_t esr = CAN1->ESR;
          const uint8_t  rec = static_cast<uint8_t>((esr & CAN_ESR_REC_Msk) >> CAN_ESR_REC_Pos);
          const uint8_t  lec = static_cast<uint8_t>((esr & CAN_ESR_LEC_Msk) >> CAN_ESR_LEC_Pos);
          const bool rxMismatchLec = (lec == 1u || lec == 2u || lec == 6u); // Stuff / Form / CRC

          if ((esr & CAN_ESR_BOFF) != 0UL || (rec > prevRec && rxMismatchLec)) {
            ++errWindows;
            if (errWindows >= 2u) {
              return false;
            }
          } else {
            errWindows = 0u;
          }
          prevRec         = rec;
          lastErrWindowMs = nowMs;
          CAN1->ESR       = CAN_ESR_LEC;
        }
      }
    }
  }

  return false;
}

void begin(uint8_t moduleAddr) {
  (void)moduleAddr;
  s_can.setAutoBusOffRecovery(true);
  s_can.enableSilentMode(true);
  s_can.begin(true);
  s_can.setBaudRate(250000UL);

  // Recover once cleanly if initial hot-plug HAL init tripped over bus noise
  if (!isHardwareConfiguredHealthy()) {
    s_can.end();
    delay(5);
    s_can.setAutoBusOffRecovery(true);
    s_can.enableSilentMode(true);
    s_can.begin(true);
    s_can.setBaudRate(250000UL);
  }

  s_activeSpCanIndex = DEFAULT_SPCAN_INDEX;
  s_lastLegacyRxMs   = 0;
  s_lastTxFreeMs     = millis();
  s_hasReceivedOnce  = false;
  s_rxLegacyCount    = 0;
  s_rxCfgCount       = 0;
  s_txErrorCount     = 0;
}

bool detectAndLockBaudRate(uint8_t moduleAddr, ModulePersistentConfig &cfg, LightCommandState &cmd) {
  const uint8_t initialIdx = StorageFlash::getInitialSpCanIndex(cfg);
  uint32_t lastOutputTickMs = millis();

  for (;;) {
    IWDG->KR = 0xAAAAU;
    // 1) Test persisted baudrate first in SILENT mode (never disturbs active VESC traffic)
    if (probeBaudIndex(initialIdx, true, false, moduleAddr, cfg, cmd, lastOutputTickMs)) {
      return true;
    }

    // 2) Fallback on persisted baudrate in NORMAL mode (if display is alone without VESC to ACK)
    if (probeBaudIndex(initialIdx, false, false, moduleAddr, cfg, cmd, lastOutputTickMs)) {
      return true;
    }

    // 3) Scan remaining candidate baudrates strictly in SILENT mode
    for (uint8_t i = 0; i < NUM_CAN_BAUDS; ++i) {
      const uint8_t candIdx = SCAN_ORDER[i];
      if (candIdx == initialIdx) {
        continue;
      }
      if (probeBaudIndex(candIdx, true, true, moduleAddr, cfg, cmd, lastOutputTickMs)) {
        return true;
      }
    }
  }
}

void process(uint32_t nowMs, uint8_t moduleAddr, ModulePersistentConfig &cfg, LightCommandState &cmd) {
  if (!isHardwareConfiguredHealthy()) {
    setCanSpeedByIndex(s_activeSpCanIndex, false);
  }
  abortStalledTxIfNeeded(nowMs);

  CAN_message_t rxMsg{};
  uint8_t count = 0;

  while (count < MAX_RX_PER_TICK && s_can.read(rxMsg)) {
    ++count;
    dispatchValidRxFrame(nowMs, moduleAddr, rxMsg, cfg, cmd);
  }

  // Timeout failsafe: turn off transient commands if master display goes silent
  if (s_hasReceivedOnce && cmd.commAlive) {
    if ((nowMs - s_lastLegacyRxMs) > cfg.commTimeoutMs) {
      cmd.brake           = false;
      cmd.headlight       = false;
      cmd.turnRight       = false;
      cmd.turnLeft        = false;
      cmd.turnRightActive = false;
      cmd.turnLeftActive  = false;
      cmd.horn            = false;
      cmd.highBeam        = false;
      cmd.commAlive       = false;
    }
  }
}

uint8_t getActiveSpCanIndex() {
  return s_activeSpCanIndex;
}

uint32_t getActiveBaudRateBps() {
  return spCanToBps(s_activeSpCanIndex);
}

uint32_t getRxLegacyCount() {
  return s_rxLegacyCount;
}

uint32_t getRxCfgCount() {
  return s_rxCfgCount;
}

uint32_t getTxErrorCount() {
  return s_txErrorCount;
}

} // namespace CanProtocol
