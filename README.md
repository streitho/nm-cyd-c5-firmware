# NM-CYD-C5 Firmware (ESP32-C5 Dual-Band Wi-Fi 6 + RF/SDR Waterfall + Acoustic Modem)

Native **ESP-IDF v5.5.6** firmware for the **RockBase / NMTech NM-CYD-C5** (`ESP32-C5HR8`, 240 MHz RISC-V, 16 MB Flash, 8 MB PSRAM, 2.8" 320×240 ST7789 TFT + XPT2046 resistive touch + WS2812 RGB LED + mono speaker amp).

## Features

- **Top Live Telemetry Header:** Real-time `STA <IPv4>` or `AP 192.168.4.1` + live free Internal SRAM & 8 MB PSRAM.
- **`WIFI AP` Tab — Dual-Band 2.4 GHz + 5 GHz Wi-Fi 6 Scanner & Touch Selector:**
  - Scans and lists all nearby **2.4 GHz (`2.4G`)** and **5 GHz (`5G`)** Access Points with channel, RSSI dBm, and signal bars.
  - Tap any AP to connect (open APs join directly; secured APs open an on-screen **touch QWERTY keyboard** and save credentials to NVS).
  - Always-available fallback SoftAP (`NM-CYD-C5` / `cyd12345` @ `192.168.4.1`) + HTTP Web Portal on port `80` (`/`, `/api/sys`, `/setwifi`, `/led`, `/acoustic?msg=...`).
- **`RF/SDR` Tab — 4 Live Hardware RF & Waterfall Modes (Inferno Colormap):**
  - **`CSI IQ`** — Complex **2.4 GHz & 5 GHz OFDM subcarrier I/Q amplitude** trace + scrolling waterfall + **Motion Radar (`MOT %`)** with channel (`CH -`/`CH +`) and band (`2G`/`5G`) tuning.
  - **`WF 2.4G`** — Live promiscuous hopping waterfall across 2412–2472 MHz (ch 1–13) + `pkt/s`.
  - **`WF 5G`** — Live promiscuous hopping waterfall across 5180–5825 MHz (ch 36–165) + `pkt/s`.
  - **`15.4 RF`** — Native **IEEE 802.15.4 hardware Energy Detector** (`esp_ieee802154_energy_detect`) across 2405–2480 MHz (ch 11–26) + raw Zigbee/Thread packet sniffer.
- **`AUDIO` Tab — 16-Tone MFSK Acoustic Data Modem + Live Audio Frequency Waterfall:**
  - **TX (`GPIO 26` LEDC):** Transmits framed 16-tone MFSK data (sync preamble + repeat guard + CRC-8) in **Audible (`1.2–3.9 kHz`)** or **Near-Ultrasonic (`14.5–17.5 kHz`)** bands (`TX HI`, `TX IP`, or HTTP `/acoustic?msg=...`), interoperable with the **FlowAI Studio** Web Audio modem (`streitho/flowai-studio`).
  - **RX (`GPIO 3` ADC1 CH2):** Optional external analog mic/piezo (`12 kSPS`, 128-point Radix-2 FFT) live frequency waterfall + MFSK decoder.
- **`CTRL` Tab:** Hardware info (MAC, HTTP URL, internal temperature sensor, AP counts), **WS2812 RGB LED (`GPIO 27`)** controls, and **3-Point Auto-Orientation Touch Calibration** (solves `swap_xy`, `inv_x`, `inv_y`, and exact ADC margins into NVS).

## Hardware Pinout (`main/board_pins.h`)

| Function | GPIO | Notes |
|---|---|---|
| Shared SPI2 `SCK / MISO / MOSI` | `6 / 2 / 7` | ST7789 TFT + XPT2046 Touch |
| ST7789 `CS / DC / BL` | `23 / 24 / 25` | 320×240 landscape, Active-High BL |
| XPT2046 Touch `CS` | `1` | Shared SPI2, polled (no IRQ) |
| Speaker Amp Audio Out | `26` | LEDC hardware tone TX |
| Optional Analog Mic Input | `3` | ADC1 CH2 (12 kSPS FFT RX) |
| WS2812 RGB LED | `27` | RMT TX (GRB) |

## Build & Flash (ESP-IDF v5.5.6 + Termux)

```bash
source /root/esp-idf/export.sh
idf.py set-target esp32c5
idf.py build
esptool.py --chip esp32c5 merge_bin -o build/nm_cyd_c5_merged.bin \
  --flash_mode dio --flash_freq 80m --flash_size 16MB \
  0x2000 build/bootloader/bootloader.bin \
  0x8000 build/partition_table/partition-table.bin \
  0x10000 build/nm_cyd_c5_firmware.bin

# Flash from Android Termux over USB-OTG:
./flash_c5.sh
```
