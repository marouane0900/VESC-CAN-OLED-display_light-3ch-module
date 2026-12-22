/**
 * @file trott_vesc_can_module_V1.4_anti.ino
 * @brief Module d'eclairage CAN modulaire avec auto-detection de debit et mix clignotant pour STM32F103TBU6.
 *
 * - PA2..PA5 : entree d'adresse binaire 4 bits (0..15) avec pull-down externes PCB.
 * - PA6 (OUT1), PA7/PA7_ALT1 (OUT2), PA8 (OUT3) : sorties configurables PWM + fade.
 * - Compatibilite 100% preservee avec les trames historiques 0x2000 et les
 *   configurations d'origine 0..14 si aucune surcharge Flash n'est enregistree.
 * - Protocole de decouverte/configuration etendu sur 0x00100000 | (cmd << 4) | addr.
 * - Auto-detection rapide du debit CAN au demarrage (trames d'eclairage uniquement),
 *   avec test prioritaire du dernier debit sauvegarde et ecriture Flash uniquement
 *   en cas de changement.
 */

#include <Arduino.h>
#include "module_config.h"
#include "storage_flash.h"
#include "output_manager.h"
#include "can_protocol.h"

static uint8_t                g_moduleAddr = 0;
static ModulePersistentConfig g_config{};
static LightCommandState      g_cmdState{};
static uint32_t               g_lastOutputTickMs = 0;

static constexpr uint32_t OUTPUT_UPDATE_PERIOD_MS = 10;

static void initWatchdog1000ms() {
  // LSI ~40 kHz / 32 = 1250 Hz (min ~667 ms @ 60 kHz, typ ~1000 ms)
  IWDG->KR  = 0x5555U;
  IWDG->PR  = 3U;
  IWDG->RLR = 1250U;
  IWDG->KR  = 0xAAAAU;
  IWDG->KR  = 0xCCCCU;
}

static inline void kickWatchdog() {
  IWDG->KR = 0xAAAAU;
}

static uint8_t sampleAddressPins() {
  // PCB dispose deja de resistances de pull-down externes sur PA2..PA5
  const uint8_t b3 = (digitalRead(PIN_ADDR_BIT3) == HIGH) ? 1u : 0u;
  const uint8_t b2 = (digitalRead(PIN_ADDR_BIT2) == HIGH) ? 1u : 0u;
  const uint8_t b1 = (digitalRead(PIN_ADDR_BIT1) == HIGH) ? 1u : 0u;
  const uint8_t b0 = (digitalRead(PIN_ADDR_BIT0) == HIGH) ? 1u : 0u;
  return static_cast<uint8_t>((b3 << 3) | (b2 << 2) | (b1 << 1) | b0);
}

static uint8_t readAddressJumpers() {
  uint8_t prev = sampleAddressPins();
  uint8_t stableCount = 1u;

  for (uint8_t attempt = 0; attempt < 25u; ++attempt) {
    delay(2);
    const uint8_t curr = sampleAddressPins();
    if (curr == prev) {
      ++stableCount;
      if (stableCount >= 5u) {
        return curr;
      }
    } else {
      prev = curr;
      stableCount = 1u;
    }
  }
  return prev;
}

void setup() {
  pinMode(PIN_ADDR_BIT3, INPUT);
  pinMode(PIN_ADDR_BIT2, INPUT);
  pinMode(PIN_ADDR_BIT1, INPUT);
  pinMode(PIN_ADDR_BIT0, INPUT);

  // Stabilisation alimentation 12V -> 3.3V / transceiver CAN lors du branchement a chaud
  delay(25);
  g_moduleAddr = readAddressJumpers();

  StorageFlash::loadConfig(g_moduleAddr, g_config);
  OutputManager::begin(g_config);
  CanProtocol::begin(g_moduleAddr);
  initWatchdog1000ms();

  // Teste d'abord la derniere frequence CAN sauvegardee en Flash, puis boucle sur
  // les 9 debits supportes jusqu'a reception d'une trame d'eclairage valide.
  CanProtocol::detectAndLockBaudRate(g_moduleAddr, g_config, g_cmdState);

  g_lastOutputTickMs = millis();
}

void loop() {
  kickWatchdog();
  const uint32_t nowMs = millis();

  // Vidage FIFO CAN et traitement des commandes + requetes de config
  CanProtocol::process(nowMs, g_moduleAddr, g_config, g_cmdState);

  // Rafraichissement des sorties PWM / fondu non bloquant a 100 Hz
  if ((nowMs - g_lastOutputTickMs) >= OUTPUT_UPDATE_PERIOD_MS) {
    g_lastOutputTickMs = nowMs;
    OutputManager::update(nowMs, g_config, g_cmdState);
  }
}
