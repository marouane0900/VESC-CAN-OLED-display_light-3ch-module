#include "output_manager.h"
#include <Arduino.h>

namespace OutputManager {

static uint32_t s_currentQ8[NUM_MODULE_OUTPUTS]    = {0, 0, 0};
static uint32_t s_startQ8[NUM_MODULE_OUTPUTS]      = {0, 0, 0};
static uint32_t s_targetQ8[NUM_MODULE_OUTPUTS]     = {0, 0, 0};
static uint32_t s_transStartMs[NUM_MODULE_OUTPUTS] = {0, 0, 0};
static int16_t  s_lastWritten[NUM_MODULE_OUTPUTS]  = {-1, -1, -1};
static bool     s_wasMixing[NUM_MODULE_OUTPUTS]    = {false, false, false};
static uint32_t s_lastBlinkToggleMs                = 0;
static bool     s_localBlinkState                  = true;
static bool     s_prevAnyTurn                      = false;

static void writeOutputPin(uint8_t ch, uint8_t value) {
  if (ch >= NUM_MODULE_OUTPUTS) {
    return;
  }
  const int16_t val16 = static_cast<int16_t>(value);
  if (val16 == s_lastWritten[ch]) {
    return;
  }

  analogWrite(PIN_OUT_PWM[ch], value);
  s_lastWritten[ch] = val16;
}

static uint8_t computeBasePwm(const OutputChannelConfig &outCfg,
                              const LightCommandState &eff,
                              bool localBlinkOn) {
  switch (outCfg.funcId) {
    case FUNC_DISABLED:
      return 0;

    case FUNC_TURN_LEFT: {
      const bool active = ((outCfg.flags & OUT_FLAG_LOCAL_BLINK) != 0u)
          ? (eff.turnLeftActive && localBlinkOn)
          : eff.turnLeft;
      return active ? outCfg.pwmNight : 0u;
    }

    case FUNC_TURN_RIGHT: {
      const bool active = ((outCfg.flags & OUT_FLAG_LOCAL_BLINK) != 0u)
          ? (eff.turnRightActive && localBlinkOn)
          : eff.turnRight;
      return active ? outCfg.pwmNight : 0u;
    }

    case FUNC_TAIL_BRAKE:
      // Absolute priority for brake light over tail/day states
      if (eff.brake) {
        return outCfg.pwmBrake;
      }
      return eff.headlight ? outCfg.pwmNight : outCfg.pwmDay;

    case FUNC_BRAKE:
      if (eff.brake) {
        return outCfg.pwmBrake;
      }
      return eff.headlight ? outCfg.pwmNight : outCfg.pwmDay;

    case FUNC_HEADLIGHT_DAY_NIGHT:
    case FUNC_HEADLIGHT_FULL: {
      if (((outCfg.flags & OUT_FLAG_HIGHBEAM_BOOST) != 0) && eff.highBeam) {
        return 255;
      }
      return eff.headlight ? outCfg.pwmNight : outCfg.pwmDay;
    }

    case FUNC_HIGH_BEAM:
      return eff.highBeam ? outCfg.pwmNight : outCfg.pwmDay;

    case FUNC_HORN:
      return eff.horn ? outCfg.pwmNight : 0;

    case FUNC_DRL_ALWAYS:
      return (eff.headlight && outCfg.pwmNight > outCfg.pwmDay) ? outCfg.pwmNight : outCfg.pwmDay;

    default:
      return 0;
  }
}

static uint8_t computeTargetPwm(const OutputChannelConfig &outCfg,
                                const LightCommandState &cmd,
                                bool localBlinkOn) {
  const LightCommandState eff = cmd.commAlive
      ? cmd
      : LightCommandState{false, false, false, false, false, false, false, false, false};

  if (outCfg.turnMixSide == TURN_MIX_RIGHT && eff.turnRightActive) {
    if (outCfg.pwmTurnMix == 0u) {
      return 0u;
    }
    const bool pulseOn = ((outCfg.flags & OUT_FLAG_LOCAL_BLINK) != 0u) ? localBlinkOn : eff.turnRight;
    return pulseOn ? outCfg.pwmTurnMix : 0u;
  }

  if (outCfg.turnMixSide == TURN_MIX_LEFT && eff.turnLeftActive) {
    if (outCfg.pwmTurnMix == 0u) {
      return 0u;
    }
    const bool pulseOn = ((outCfg.flags & OUT_FLAG_LOCAL_BLINK) != 0u) ? localBlinkOn : eff.turnLeft;
    return pulseOn ? outCfg.pwmTurnMix : 0u;
  }

  return computeBasePwm(outCfg, eff, localBlinkOn);
}

static uint8_t findTurnChannelFade10ms(const ModulePersistentConfig &cfg, uint8_t mixSide) {
  const uint8_t preferredFunc = (mixSide == TURN_MIX_RIGHT)
      ? static_cast<uint8_t>(FUNC_TURN_RIGHT)
      : static_cast<uint8_t>(FUNC_TURN_LEFT);

  for (uint8_t ch = 0; ch < NUM_MODULE_OUTPUTS; ++ch) {
    if (cfg.outputs[ch].funcId == preferredFunc && cfg.outputs[ch].fade10ms > 0u) {
      return cfg.outputs[ch].fade10ms;
    }
  }
  for (uint8_t ch = 0; ch < NUM_MODULE_OUTPUTS; ++ch) {
    const uint8_t f = cfg.outputs[ch].funcId;
    if ((f == FUNC_TURN_RIGHT || f == FUNC_TURN_LEFT) && cfg.outputs[ch].fade10ms > 0u) {
      return cfg.outputs[ch].fade10ms;
    }
  }
  return 0u;
}

static uint8_t getEffectiveFade10ms(uint8_t chIdx, const ModulePersistentConfig &cfg,
                                    const LightCommandState &cmd, bool &wasMixing) {
  const OutputChannelConfig &outCfg = cfg.outputs[chIdx];
  const bool mixConfigured = (outCfg.turnMixSide == TURN_MIX_RIGHT || outCfg.turnMixSide == TURN_MIX_LEFT) &&
                             (outCfg.pwmTurnMix > 0u);
  const bool mixActiveNow = cmd.commAlive &&
      ((outCfg.turnMixSide == TURN_MIX_RIGHT && cmd.turnRightActive) ||
       (outCfg.turnMixSide == TURN_MIX_LEFT  && cmd.turnLeftActive));

  if (mixConfigured && (mixActiveNow || wasMixing)) {
    if (mixActiveNow) {
      wasMixing = true;
    }
    const uint8_t turnFade = findTurnChannelFade10ms(cfg, outCfg.turnMixSide);
    return (turnFade > 0u) ? turnFade : outCfg.fade10ms;
  }

  wasMixing = false;
  return outCfg.fade10ms;
}

void begin(const ModulePersistentConfig &cfg) {
  analogWriteResolution(8);
  const uint32_t bootMs = millis();
  for (uint8_t i = 0; i < NUM_MODULE_OUTPUTS; ++i) {
    // Attach hardware Timer PWM once at boot so AF_PP mapping is never broken on config updates
    analogWrite(PIN_OUT_PWM[i], 0);
    s_currentQ8[i]    = 0;
    s_startQ8[i]      = 0;
    s_targetQ8[i]     = 0;
    s_transStartMs[i] = bootMs;
    s_lastWritten[i]  = 0;
    s_wasMixing[i]    = false;
  }
  s_lastBlinkToggleMs = bootMs;
  s_localBlinkState   = true;
  s_prevAnyTurn       = false;
  onConfigChanged(cfg);
}

void onConfigChanged(const ModulePersistentConfig &cfg) {
  (void)cfg;
  for (uint8_t i = 0; i < NUM_MODULE_OUTPUTS; ++i) {
    // Force immediate PWM rewrite without detaching the GPIO from its hardware timer AF
    s_lastWritten[i] = -1;
  }
}

void update(uint32_t nowMs, const ModulePersistentConfig &cfg, const LightCommandState &cmd) {
  // Non-blocking local blink clock (stays synced continuously while either turn switch is active)
  const bool anyTurn = cmd.commAlive && (cmd.turnLeft || cmd.turnRight || cmd.turnLeftActive || cmd.turnRightActive);
  if (anyTurn && !s_prevAnyTurn) {
    s_localBlinkState   = true;
    s_lastBlinkToggleMs = nowMs;
  } else if (anyTurn) {
    const uint16_t halfPeriodMs = (cfg.localBlinkPeriodMs >= 2u) ? (cfg.localBlinkPeriodMs / 2u) : 250u;
    if ((nowMs - s_lastBlinkToggleMs) >= halfPeriodMs) {
      s_lastBlinkToggleMs = nowMs;
      s_localBlinkState   = !s_localBlinkState;
    }
  } else {
    s_localBlinkState = false;
  }
  s_prevAnyTurn = anyTurn;

  for (uint8_t i = 0; i < NUM_MODULE_OUTPUTS; ++i) {
    const OutputChannelConfig &outCfg = cfg.outputs[i];
    const uint8_t targetRaw  = computeTargetPwm(outCfg, cmd, s_localBlinkState);
    const uint8_t targetPwm  = ((outCfg.flags & OUT_FLAG_INVERT) != 0) ? static_cast<uint8_t>(255u - targetRaw) : targetRaw;
    const uint32_t targetQ8  = static_cast<uint32_t>(targetPwm) << 8;
    const uint8_t  effFade10 = getEffectiveFade10ms(i, cfg, cmd, s_wasMixing[i]);

    if (effFade10 == 0u) {
      s_currentQ8[i]    = targetQ8;
      s_startQ8[i]      = targetQ8;
      s_targetQ8[i]     = targetQ8;
      s_transStartMs[i] = nowMs;
      s_wasMixing[i]    = false;
    } else {
      if (targetQ8 != s_targetQ8[i]) {
        s_startQ8[i]      = s_currentQ8[i];
        s_targetQ8[i]     = targetQ8;
        s_transStartMs[i] = nowMs;
      }

      const uint32_t durationMs = static_cast<uint32_t>(effFade10) * 10UL;
      const uint32_t elapsedMs  = nowMs - s_transStartMs[i];
      if (elapsedMs >= durationMs || s_currentQ8[i] == s_targetQ8[i]) {
        s_currentQ8[i] = s_targetQ8[i];
        const bool mixActiveNow = cmd.commAlive &&
            ((outCfg.turnMixSide == TURN_MIX_RIGHT && cmd.turnRightActive) ||
             (outCfg.turnMixSide == TURN_MIX_LEFT  && cmd.turnLeftActive));
        if (!mixActiveNow) {
          s_wasMixing[i] = false;
        }
      } else if (s_targetQ8[i] > s_startQ8[i]) {
        const uint32_t span = s_targetQ8[i] - s_startQ8[i];
        s_currentQ8[i]      = s_startQ8[i] + ((span * elapsedMs) / durationMs);
      } else {
        const uint32_t span = s_startQ8[i] - s_targetQ8[i];
        s_currentQ8[i]      = s_startQ8[i] - ((span * elapsedMs) / durationMs);
      }
    }

    const uint8_t outPwm = static_cast<uint8_t>((s_currentQ8[i] + 128UL) >> 8);
    writeOutputPin(i, outPwm);
  }
}

uint8_t getCurrentPwm(uint8_t channelIdx) {
  if (channelIdx >= NUM_MODULE_OUTPUTS) {
    return 0;
  }
  return static_cast<uint8_t>((s_currentQ8[channelIdx] + 128UL) >> 8);
}

} // namespace OutputManager
