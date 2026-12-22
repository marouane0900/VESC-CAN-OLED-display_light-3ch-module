#pragma once

#include <stdint.h>
#include "module_config.h"

struct LightCommandState {
  bool brake;
  bool headlight;
  bool turnRight;
  bool turnLeft;
  bool turnRightActive;
  bool turnLeftActive;
  bool horn;
  bool highBeam;
  bool commAlive;
};

namespace OutputManager {

void begin(const ModulePersistentConfig &cfg);
void onConfigChanged(const ModulePersistentConfig &cfg);
void update(uint32_t nowMs, const ModulePersistentConfig &cfg, const LightCommandState &cmd);
uint8_t getCurrentPwm(uint8_t channelIdx);

} // namespace OutputManager
