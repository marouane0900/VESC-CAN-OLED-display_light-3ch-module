# VESC-CAN-OLED-display — 3-Channel CAN Light Module

Modular 3-channel lighting controller firmware for the [VESC-CAN-OLED-display](https://github.com/marouane0900/VESC-CAN-OLED-display) ecosystem, built around the **STM32F103TBU6**.

Multiple modules can share the same CAN bus (up to 16 addressable nodes, `0..15`), receiving real-time lighting commands from the main OLED display while supporting full over-CAN configuration saved in internal Flash.

---

## Features (v1.4)

- **3 independent PWM power outputs** (`OUT1`, `OUT2`, `OUT3`) running non-blocking updates at **100 Hz** with:
  - 10 selectable lighting functions per channel (disabled, left/right turn signal, tail+brake, brake only, headlight day/night, headlight on/off, high beam, horn, DRL always-on).
  - Separate `pwmDay`, `pwmNight`, and `pwmBrake` levels (`0..255`).
  - Smooth total-sweep fade (`fade10ms × 10 ms` for a full `0..255` transition).
  - Configurable output inversion (`OUT_FLAG_INVERT`), local blinking (`OUT_FLAG_LOCAL_BLINK`), and high-beam boost (`OUT_FLAG_HIGHBEAM_BOOST`).
  - **Turn-signal mix / repeat** (`turnMixSide`, `pwmTurnMix`): keep normal output (`NONE`), turn off while the selected turn signal is active (`0`), or blink synchronized with the turn signal at custom PWM (`1..255`) inheriting its fade.
- **4-bit hardware node addressing (`0..15`)** via jumpers/DIP switches on `PA2..PA5` (external PCB pull-downs) with boot-time debouncing.
- **Automatic CAN bitrate detection** across all 9 bitrates shared with the main display (`10k`, `20k`, `50k`, `75k`, `100k`, `125k`, `250k`, `500k`, `1M`):
  - Probes the last saved bitrate first, then cycles through common speeds.
  - Filters strictly on valid lighting frames (`0x00002000` / `0x00100000`) so VESC telemetry frames on the bus do not cause false locks during hot-plugging.
  - Persists the locked bitrate in Flash only when it changes.
- **Remote discovery & configuration over CAN** (`0x00100000 | (cmd << 4) | addr`) directly from the OLED display menu (`Eclairage & Mod -> Scanner Mods`).
- **Dual-page wear-leveled Flash storage** (`0x0800F800` / `0x0800FC00`) using explicit 4-byte alignment, monotonic sequence counters, **CRC-16/CCITT-FALSE** verification, read-back checks, and automatic migration from V1/V2 Flash records.
- **Safety & reliability**:
  - Configurable communication failsafe timeout (`300..10000 ms`, default `1500 ms`).
  - Hardware Independent Watchdog (`IWDG`, ~1000 ms) refreshed across main loop, autobaud probing, and Flash erase/write.

---

## Hardware & Pinout

- **MCU**: STM32F103TBU6 (compatible with 64 KB / 128 KB STM32F103 variants; firmware stays well below `0x0800F800`)
- **CAN Interface**: Native `CAN1` (`STM32_CAN`, default pin mapping `DEF` — `PA11` RX / `PA12` TX)

| Signal | Pin | Notes |
| --- | --- | --- |
| `ADDR_BIT3` (MSB) | `PA2` | Node address jumper bit 3 (external pull-down) |
| `ADDR_BIT2` | `PA3` | Node address jumper bit 2 (external pull-down) |
| `ADDR_BIT1` | `PA4` | Node address jumper bit 1 (external pull-down) |
| `ADDR_BIT0` (LSB) | `PA5` | Node address jumper bit 0 (external pull-down) |
| `OUT1` | `PA6` | PWM power output 1 |
| `OUT2` | `PA7` (`PA7_ALT1`) | PWM power output 2 (routed to `TIM3_CH2` to avoid `TIM1` conflict with `PA8`) |
| `OUT3` | `PA8` | PWM power output 3 |

---

## Factory Default Presets (Addresses `0..15`)

When no valid Flash override is stored for the module's hardware address, the firmware applies legacy-compatible presets automatically:

| Addr | OUT1 (`PA6`) | OUT2 (`PA7`) | OUT3 (`PA8`) |
| :---: | --- | --- | --- |
| `0` | Turn Right | Headlight On/Off | Brake Only |
| `1` | Turn Right | Headlight Day/Night | Tail + Brake |
| `2` | Turn Left | Headlight On/Off | Brake Only |
| `3` | Turn Left | Headlight Day/Night | Tail + Brake |
| `4` | Turn Right | Headlight On/Off | Horn |
| `5` | Turn Right | Headlight Day/Night | Horn |
| `6` | Turn Left | Headlight On/Off | Horn |
| `7` | Turn Left | Headlight Day/Night | Horn |
| `8` | Turn Right | Turn Left | Headlight On/Off |
| `9` | Turn Right | Turn Left | Headlight Day/Night |
| `10` | Turn Right | Turn Left | Horn |
| `11` | Headlight On/Off | Horn | Brake Only |
| `12` | Headlight Day/Night | Horn | Brake Only |
| `13` | Headlight Day/Night | Headlight On/Off | Brake Only |
| `14` | Headlight Day/Night | Headlight On/Off | Tail + Brake |
| `15` | Disabled | Disabled | Disabled |

---

## CAN Protocol Summary

### Legacy Lighting Frame — Extended ID `0x00002000`

Byte `buf[3]` carries the lighting bitfield:

| Bit | Constant | Meaning |
| :---: | --- | --- |
| `0` | `LBIT_BRAKE` | Brake light active |
| `1` | `LBIT_HEADLIGHT` | Headlight / night mode active |
| `2` | `LBIT_TURN_RIGHT` | Right turn blink phase |
| `3` | `LBIT_TURN_LEFT` | Left turn blink phase |
| `4` | `LBIT_HORN` | Horn active |
| `5` | `LBIT_HIGH_BEAM` | High beam active |
| `6` | `LBIT_TURN_RIGHT_ACTIVE` | Continuous right turn switch active (for turn mix) |
| `7` | `LBIT_TURN_LEFT_ACTIVE` | Continuous left turn switch active (for turn mix) |

### Extended Configuration Protocol — `0x00100000 | (cmd << 4) | addr`

| `cmd` | Name | Description |
| :---: | --- | --- |
| `0x1` | `MOD_CMD_PING` | Discovery ping |
| `0x2` | `MOD_CMD_PONG` | Discovery response (firmware version & status) |
| `0x3` | `MOD_CMD_GET_CFG` | Read active module configuration |
| `0x4` | `MOD_CMD_CFG_RESP` | Multi-frame configuration response |
| `0x5` | `MOD_CMD_SET_OUT` | Update one output channel and save to Flash |
| `0x6` | `MOD_CMD_SET_GLOBAL` | Update blink period / comm timeout (or factory reset) |
| `0x7` | `MOD_CMD_ACK` | Command acknowledgement / error code |

---

## Source Layout

- `light_3ch_module/light_3ch_module.ino` — Setup, jumper debouncing, `IWDG`, and 100 Hz output loop
- `light_3ch_module/module_config.h` — Pinout, CAN protocol IDs, enums, and persistent Flash structs
- `light_3ch_module/can_protocol.h/.cpp` — Autobaud detection, bxCAN filter setup, legacy + extended config protocol
- `light_3ch_module/output_manager.h/.cpp` — Output functions, turn-signal mix, local blink, and total-sweep fade engine
- `light_3ch_module/storage_flash.h/.cpp` — Dual-page Flash storage, CRC-16, V1/V2→V3 migration, and default presets
- `light_3ch_module/hal_conf_extra.h` — Enables `HAL_CAN_MODULE_ENABLED` for STM32duino

---

## Build & Flash

### Dependencies
- [Arduino_Core_STM32](https://github.com/stm32duino/Arduino_Core_STM32) (stm32duino)
- [STM32_CAN](https://github.com/pazi88/STM32_CAN) by pazi88

### Arduino IDE 2.0
1. Open `light_3ch_module/light_3ch_module.ino`.
2. Select **Generic STM32F1 series** with part number **STM32F103TBUx** (or matching F103 target with `>= 64 KB` Flash).
3. Flash using an **ST-Link** programmer (`hal_conf_extra.h` automatically enables the HAL CAN module).

### Arduino CLI
```bash
arduino-cli compile --fqbn STMicroelectronics:stm32:GenF1:pnum=GENERIC_F103TBUX --clean --warnings all light_3ch_module
```
> **Note**: Keep the compiled binary below `0x0800F800` (`63,488` bytes) so it never overlaps the two 1 KB Flash configuration pages (`0x0800F800` and `0x0800FC00`).

---

## License

See [LICENSE](LICENSE) for details.
