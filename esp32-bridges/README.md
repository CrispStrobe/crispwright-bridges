# ESP32 BLE Hardware Bridges for CrispWright (EV3 · NXT · RCX · Power Functions · 2.4 GHz)

Hardware BLE bridges that let an **App Store iPad / iPhone** (or any Web Bluetooth / CoreBluetooth client) control older **non-BLE and BLE-advertising-only LEGO & brick hubs** — **EV3** (BT Classic RFCOMM), **NXT** (BT Classic SPP), **RCX** (38 kHz IR), **Power Functions / CaDA / Mould King PF-IR** (38 kHz IR), **Mould King 4.0 / 6.0** (BLE-Advertising 2.4 GHz), and **proprietary 2.4 GHz GFSK** receivers (older CaDA / BK2425 / XN297 via $2 SPI `nRF24L01+`) — over standard **CoreBluetooth BLE GATT**, with **no MFi ExternalAccessory program** required.

## Architecture

```text
  iPad / CrispWright (CoreBluetooth / ScratchLink BLE)
             │
             │  BLE GATT (Nordic UART Service + Control/Status char)
             ▼
  ┌──────────────────────────────────────────────────────────┐
  │  ESP32 Bridge (Arduino-ESP32 / ESP-IDF / PlatformIO)     │
  │  Portable C11 Core: core/bw_bridge_{ev3,nxt,rcx,gatt}.c  │
  └──────────┬──────────────────────┬────────────────────────┘
             │                      │
   Classic-BT SPP (EV3/NXT)    38 kHz IR UART (RCX, 2400-8-O-1)
   [Classic ESP32 dual-mode]   [ESP32 / ESP32-C3 / ESP32-S3]
```

### Supported Targets

| Target | Hub Protocol | MCU / Extra HW | PlatformIO Env |
|---|---|---|---|
| **EV3** | BT Classic RFCOMM/SPP (`uint16le len + payload`) | Classic ESP32 (dual-mode BT+BLE) | `esp32-ev3-bridge` |
| **NXT** | BT Classic SPP, PIN `1234`, idle `KEEP_ALIVE` (`uint16le len + telegram`) | Classic ESP32 (dual-mode BT+BLE) | `esp32-nxt-bridge` |
| **RCX + Power Functions (Dual IR)** | 38 kHz IR: RCX (`2400-8-O-1`, `55 FF 00` + echo filter) **AND** PF RC v1.20 / CaDA / Mould King PF-IR (`0xA5` 18-pulse 38 kHz bursts + 5-frame repeat schedule) | ESP32 / ESP32-C3 / ESP32-S3 + 940 nm IR LED + TSOP4138 | `esp32-rcx-bridge`, `esp32c3-rcx-bridge`, `esp32s3-rcx-bridge` |
| **Mould King 4.0 / 6.0 (2.4 GHz BLE-Adv)** | Raw BLE `0xFFF0` ManufacturerData RF-whitened advertising (iPadOS `CBPeripheralManager` blocks custom ManufacturerData, ESP32 broadcasts it natively) | **Any ESP32 / C3 / S3 — ZERO extra hardware** | `esp32-mk-adv-bridge`, `esp32c3-mk-adv-bridge` |
| **Proprietary 2.4 GHz GFSK (CaDA / XN297 / BK2425)** | Software XN297 bit-reversal, CRC-16, and whitening over SPI `nRF24L01+` (matching CrispWright `cw-board` `nrf24l01` register/air model) | ESP32 + $2 SPI `nRF24L01+` module (6 GPIOs) | `esp32-nrf24-bridge` |

## Unified BLE GATT Profile

Every characteristic UUID is unique within the service so CrispWright's `scratchlink/ble.rs` (`require_unique_notification`) and iPadOS CoreBluetooth work out of the box.

| Role | UUID | Properties | Notes |
|---|---|---|---|
| **Service** | `6e400001-b5a3-f393-e0a9-e50e24dcca9e` | Primary (NUS) | Advertised in scan response |
| **RX** (Client → Hub) | `6e400002-b5a3-f393-e0a9-e50e24dcca9e` | Write / WriteNR | Fragmented BLE writes reassembled by C core |
| **TX** (Hub → Client) | `6e400003-b5a3-f393-e0a9-e50e24dcca9e` | Notify | Automatically chunked to `ATT_MTU - 3` (20..514 B) |
| **Control / Status** | `6e400004-b5a3-f393-e0a9-e50e24dcca9e` | Read / Write / Notify | 12-byte status TLV & runtime target/options |

Advertised local names: `BW-EV3-XXXX`, `BW-NXT-XXXX`, `BW-RCX-XXXX`.

### Control / Status Characteristic

- **Status payload (12 bytes, little-endian):**
  `[version=1, mode (1=EV3,2=NXT,3=RCX), link_state (0..4), rssi_i8, att_mtu_u16, tx_frames_u16, rx_frames_u16, err_count_u16]`
- **Control commands (Write):**
  - `0x01` — Request status notification
  - `0x02 <ASCII name or MAC>` — Set Classic-BT target hub name/address (EV3/NXT)
  - `0x03` — Force reconnect to target hub
  - `0x04` — Reset framing parsers & counters
  - `0x05 <flags>` — Options bitmask (`bit 0`: RCX echo suppression, `bit 1`: RCX 4800 8-N-1 firmware download mode, `bit 2`: NXT idle keepalive)

## RCX 38 kHz IR Wiring

Follows CrispWright's `firmware/ir-tower` algebra:

```text
IR LED drive = carrier(38 kHz) AND NOT(UART TXD)
UART RXD     = TSOP4138 output (active-low burst = serial 0)
```

- **IR LED (940 nm):** Anode via series resistor (e.g. 68–100 Ω) to `BW_RCX_CARRIER_PIN` (38 kHz 50% duty LEDC output), cathode to `BW_RCX_TX_PIN` (or drive via an NPN/MOSFET gate for longer range).
- **IR Receiver:** **TSOP4138** (recommended for both 2400-8-O-1 and 4800-8-N-1 `firmdl3` mode) output wired directly to `BW_RCX_RX_PIN`, decoupled with 100 Ω + 4.7 µF per Vishay datasheet.

## 2.4 GHz RF Wiring (`nRF24L01+`, optional for CaDA / XN297 / BK2425)

- **Mould King 4.0 / 6.0:** **No extra wiring** — uses the ESP32's built-in 2.4 GHz BLE radio (`esp_ble_gap_config_adv_data_raw`) to broadcast `0xFFF0` ManufacturerData RF frames.
- **Proprietary 2.4 GHz GFSK (`esp32-nrf24-bridge`):** Connect a standard 3.3 V `nRF24L01+` module to ESP32 VSPI:
  - `VCC` → 3.3 V (add a 10 µF decoupling cap across VCC/GND), `GND` → GND
  - `SCK` → GPIO 18, `MISO` → GPIO 19, `MOSI` → GPIO 23, `CSN` → GPIO 5, `CE` → GPIO 4

## Building & Flashing (PlatformIO)

```bash
cd esp32-bridges/firmware
pio run -e esp32-ev3-bridge -t upload
pio run -e esp32-nxt-bridge -t upload
pio run -e esp32c3-rcx-bridge -t upload       # Dual RCX + Power Functions 38 kHz IR
pio run -e esp32c3-mk-adv-bridge -t upload    # Mould King 4.0/6.0 BLE-Adv (zero extra HW)
pio run -e esp32-nrf24-bridge -t upload       # Proprietary 2.4 GHz GFSK via SPI nRF24L01+
```

## Pre-Built CI Firmware, Web Serial SLIP Flashing & `esp32sim.wasm`

Every push/PR touching `esp32-bridges/**` and every GitHub Release builds all PlatformIO targets via `.github/workflows/esp32-firmware.yml` and publishes the `esp32-bridge-firmware` artifact (and Release assets on `v*` tags) containing:

- **`<target>-merged.bin`** — Single-file flashable image (offset `0x0`) ready for **CrispWright's Web Serial SLIP flasher** (`esptool`-compatible) in Chrome/Edge with no local toolchain required.
- **`<target>.bin`**, **`<target>-bootloader.bin`**, **`<target>-partitions.bin`** — Individual partition binaries (`0x10000` app, `0x8000` partitions, `0x1000` bootloader on ESP32 or `0x0` on ESP32-C3 / ESP32-S3).
- **`<target>.elf`** — Full ELF image with symbols for loading directly into **CrispWright's `esp32sim.wasm`** in-browser ESP32 simulator.
- **`firmware-manifest.json`** — Schema v1 manifest (`id`, `name`, `chip`, `protocols`, `files[{role, path, sha256, sizeBytes, flashOffset}]`) generated by `esp32-bridges/scripts/generate_firmware_manifest.py`.

To validate target definitions locally or generate a manifest from a build output directory:

```bash
python3 esp32-bridges/scripts/generate_firmware_manifest.py --validate
python3 esp32-bridges/scripts/generate_firmware_manifest.py --dist dist/esp32-firmware --out dist/esp32-firmware/firmware-manifest.json
```

## Host Testing & CrispWright Simulation (No Hardware Needed)

The protocol core (`core/bw_bridge_*.c`) is **zero-allocation freestanding C11** — it compiles with GCC, Clang, PlatformIO, ESP-IDF, and **CrispLLVM** (`esp32` Xtensa LX6 / `esp32c3` RV32 via `labwired-wasm`).

```bash
cd esp32-bridges
make test   # Host C11 unit tests (-std=c11 -Wall -Wextra -Werror)
make sim    # End-to-end CrispWright ScratchLink BLE JSON-RPC simulation
            # driving the compiled C11 core against virtual EV3, NXT, and RCX hubs
```
