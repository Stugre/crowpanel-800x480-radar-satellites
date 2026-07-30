# CrowPanel Radar & Satellite Globe

A live aircraft radar and satellite-tracking globe for the **Elecrow CrowPanel DIS08070H V3.0** — an **ESP32-S3** HMI board with an **800×480 RGB TFT** and GT911 capacitive touch. Built on ESP-IDF + LVGL.

## What it does

**Globe view**
- Rotating 3D point-cloud Earth (drag to orbit, pinch/buttons to zoom)
- Live ISS and Tiangong tracking with ground trails, via [N2YO](https://www.n2yo.com/api/)
- Starlink constellation overlay, propagated from Celestrak orbital elements
- Home location marker, set from a UK postcode

**Radar view**
- Local live aircraft via [airplanes.live](https://airplanes.live) (ADS-B), classified as commercial / private / military / police / air ambulance
- Aircraft ground trails, radar sweep with fading trail
- Tap an aircraft for a detail card: route, schedule, airline branding and logo, destination country flag

**Self-healing SD card cache**
- Once an SD card is present, airline logos and destination-country flags are fetched over Wi-Fi automatically the first time they're needed and cached to the card — no PC round-trip required after initial setup
- Route lookups, aircraft/satellite snapshots, and Starlink orbital data are also cached to SD

**Setup**
- On-device touch keyboard for Wi-Fi credentials and postcode, or connect to the device's setup AP and configure via a web page
- N2YO and Aviationstack API keys (both free tier) are entered the same way — never hardcoded

## Hardware

- ESP32-S3, 8MB PSRAM (octal), 4MB flash
- 800×480 RGB parallel TFT panel
- GT911 capacitive touch (I2C)
- microSD over SPI (onboard slot: MOSI=GPIO11, MISO=GPIO13, SCLK=GPIO12, CS=GPIO10)

## Building

```
idf.py set-target esp32s3
idf.py build
idf.py -p <PORT> flash
```

Requires ESP-IDF (developed against v6.0.1) with the managed components in `main/idf_component.yml` (LVGL, esp_lvgl_port, esp_lcd_touch_gt911, cJSON) — these are fetched automatically on first build.

## First-run setup

1. Flash the firmware and power on. If no Wi-Fi is saved, the device starts its own setup access point (`RadarGlobeSetup`).
2. Connect and enter your Wi-Fi credentials, UK postcode, N2YO API key, and Aviationstack API key via the on-device keyboard or the setup web page.
3. (Optional, for Starlink + airline logos on first boot) Insert a FAT32 SD card and run the host-side catalog builder before first use:
   ```
   python tools/build_sd_catalog.py --sd-root <drive>:\
   ```
   This is a convenience seed only — flags and logos will otherwise populate themselves automatically over Wi-Fi as the device encounters them.

## Project layout

- `main/main.c` — application (display/touch drivers, LVGL UI, Wi-Fi, HTTP fetches, SD cache)
- `main/globe_points.h` — generated land/coastline point cloud for the globe
- `tools/` — host-side Python/PowerShell scripts for seeding the SD card catalog
