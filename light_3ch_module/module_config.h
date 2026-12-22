#pragma once

#include <Arduino.h>
#include <stddef.h>
#include <stdint.h>

// Firmware version reported via CAN discovery (V1.4)
constexpr uint8_t MOD_FW_MAJOR = 1;
constexpr uint8_t MOD_FW_MINOR = 4;

// Address input pins (external pull-down resistors mounted on PCB)
constexpr uint32_t PIN_ADDR_BIT3 = PA2; // MSB (in1)
constexpr uint32_t PIN_ADDR_BIT2 = PA3; // (in2)
constexpr uint32_t PIN_ADDR_BIT1 = PA4; // (in3)
constexpr uint32_t PIN_ADDR_BIT0 = PA5; // LSB (in4)

// Power output pins (PA7_ALT1 routes OUT2 PWM to TIM3_CH2 to avoid TIM1 conflict with PA8)
constexpr uint8_t NUM_MODULE_OUTPUTS = 3;
constexpr uint32_t PIN_OUT_BASE[NUM_MODULE_OUTPUTS] = { PA6, PA7, PA8 };
constexpr uint32_t PIN_OUT_PWM[NUM_MODULE_OUTPUTS]  = { PA6, PA7_ALT1, PA8 };

// CAN bus configuration & protocol constants (9 speeds shared with main display spCAN 0..8)
constexpr uint8_t  NUM_CAN_BAUDS         = 9;
constexpr uint8_t  DEFAULT_SPCAN_INDEX   = 6; // 250000 bps
constexpr uint32_t MOD_CAN_BITRATE       = 250000UL;
constexpr uint32_t CAN_ID_LEGACY_LIGHT   = 0x00002000UL;
constexpr uint32_t CAN_EXT_CFG_BASE      = 0x00100000UL;
constexpr uint32_t CAN_EXT_CFG_MASK      = 0xFFFFFF00UL;
constexpr uint8_t  CAN_CFG_PROTO_VER     = 1;

// Config protocol command nibbles (bits 7..4 of 29-bit CAN ID, bits 3..0 = node addr 0..15)
enum ModCfgCmd : uint8_t {
  MOD_CMD_PING       = 0x1,
  MOD_CMD_PONG       = 0x2,
  MOD_CMD_GET_CFG    = 0x3,
  MOD_CMD_CFG_RESP   = 0x4,
  MOD_CMD_SET_OUT    = 0x5,
  MOD_CMD_SET_GLOBAL = 0x6,
  MOD_CMD_ACK        = 0x7
};

// Protocol ACK error codes
enum ModAckCode : uint8_t {
  MOD_ACK_OK              = 0,
  MOD_ACK_ERR_VERSION     = 1,
  MOD_ACK_ERR_TARGET      = 2,
  MOD_ACK_ERR_FUNC        = 3,
  MOD_ACK_ERR_FLASH       = 4,
  MOD_ACK_ERR_RANGE       = 5
};

// Legacy 0x2000 light bitfield positions (buf[3])
constexpr uint8_t LBIT_BRAKE             = (1u << 0);
constexpr uint8_t LBIT_HEADLIGHT         = (1u << 1);
constexpr uint8_t LBIT_TURN_RIGHT        = (1u << 2);
constexpr uint8_t LBIT_TURN_LEFT         = (1u << 3);
constexpr uint8_t LBIT_HORN              = (1u << 4);
constexpr uint8_t LBIT_HIGH_BEAM         = (1u << 5);
constexpr uint8_t LBIT_TURN_RIGHT_ACTIVE = (1u << 6); // Continuous right turn switch active
constexpr uint8_t LBIT_TURN_LEFT_ACTIVE  = (1u << 7); // Continuous left turn switch active

// Turn signal mix side per output channel
enum TurnMixSide : uint8_t {
  TURN_MIX_NONE  = 0,
  TURN_MIX_RIGHT = 1,
  TURN_MIX_LEFT  = 2,
  TURN_MIX_COUNT = 3
};

// Configurable lighting function per output channel
enum LightFuncId : uint8_t {
  FUNC_DISABLED            = 0,
  FUNC_TURN_LEFT           = 1,
  FUNC_TURN_RIGHT          = 2,
  FUNC_TAIL_BRAKE          = 3, // Day=pwmDay, Night=pwmNight, Brake=pwmBrake (priority)
  FUNC_BRAKE               = 4, // Off=0, Brake=pwmBrake
  FUNC_HEADLIGHT_DAY_NIGHT = 5, // Day=pwmDay, Night=pwmNight (+ high beam boost)
  FUNC_HEADLIGHT_FULL      = 6, // Off=pwmDay, Night=pwmNight (+ high beam boost)
  FUNC_HIGH_BEAM           = 7, // HighBeam bit 5 -> pwmNight
  FUNC_HORN                = 8, // Horn bit 4 -> pwmNight
  FUNC_DRL_ALWAYS          = 9, // Always active at pwmDay (or pwmNight if night > day)
  FUNC_COUNT               = 10
};

// Output behavior flags
constexpr uint8_t OUT_FLAG_INVERT         = 0x01;
constexpr uint8_t OUT_FLAG_LOCAL_BLINK    = 0x02;
constexpr uint8_t OUT_FLAG_HIGHBEAM_BOOST = 0x04;

// Timing defaults & limits
constexpr uint16_t DEFAULT_BLINK_PERIOD_MS = 500;
constexpr uint16_t MIN_BLINK_PERIOD_MS     = 200;
constexpr uint16_t MAX_BLINK_PERIOD_MS     = 2000;

constexpr uint16_t DEFAULT_COMM_TIMEOUT_MS = 1500;
constexpr uint16_t MIN_COMM_TIMEOUT_MS     = 300;
constexpr uint16_t MAX_COMM_TIMEOUT_MS     = 10000;

struct OutputChannelConfig {
  uint8_t funcId;
  uint8_t pwmDay;
  uint8_t pwmNight;
  uint8_t fade10ms;    // 0 = instant; N = N*10 ms for 0..255 full sweep
  uint8_t flags;
  uint8_t pwmBrake;
  uint8_t turnMixSide; // TurnMixSide (0=None, 1=Right, 2=Left)
  uint8_t pwmTurnMix;  // 0=Turn off when mixed turn signal is active, 1..255=blink at this PWM
};

struct ModulePersistentConfig {
  uint32_t magic;              // 0x4C4D4331 ("LMC1")
  uint16_t structVersion;      // 3
  uint8_t  moduleAddr;         // 0..15 latched at boot from PA2..PA5
  uint8_t  savedSpCan;         // 0 = unset/legacy V1.2, 1..9 = spCAN index (0..8) + 1
  uint32_t seqNumber;          // Monotonic sequence counter for dual-page wear-leveling
  OutputChannelConfig outputs[NUM_MODULE_OUTPUTS]; // 24 bytes
  uint16_t localBlinkPeriodMs; // Non-blocking local blink half-period/period (ms)
  uint16_t commTimeoutMs;      // Failsafe timeout if no CAN light frame (ms)
  uint16_t reservedPad;        // Explicit 4-byte alignment padding (always 0)
  uint16_t crc16;              // CRC-16/CCITT-FALSE over all preceding bytes
};

static_assert(sizeof(OutputChannelConfig) == 8,
              "OutputChannelConfig must be 8 bytes");
static_assert(sizeof(ModulePersistentConfig) == 44,
              "ModulePersistentConfig must be 44 bytes");
static_assert(offsetof(ModulePersistentConfig, crc16) == sizeof(ModulePersistentConfig) - sizeof(uint16_t),
              "crc16 must be at the end of ModulePersistentConfig with no trailing padding");
static_assert((sizeof(ModulePersistentConfig) % 2) == 0,
              "ModulePersistentConfig size must be even for halfword Flash writes");
