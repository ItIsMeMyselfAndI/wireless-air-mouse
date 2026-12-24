# Wireless BLE Air Mouse

An inertial Bluetooth Low Energy (BLE) air mouse powered by an **ESP32** (**Seeed Studio XIAO ESP32-S3** default; also supports ESP32-C3 / ESP32-S3 Super Mini) and an **MPU-6050** 6-axis IMU. Emulates a standard BLE HID mouse for Windows, Linux, macOS, Android, and iOS.

---

## Functionality

- **Inertial Cursor Tracking:** Uses MPU-6050 gyro pitch (`Gy`, with VCC facing East) for vertical movement and yaw (`Gz`) for horizontal movement, smoothed with EMA filtering and deadzone suppression.
- **Buttons & Gestures:**
  - **Left Click (`SW1`):** Debounced click and drag-and-drop.
  - **Right Click (`SW3`):** Debounced click and hold (context menus).
  - **Scroll Mode (`SW2`):** Hold and tilt up/down to scroll (locks cursor while scrolling).
  - **Deep Sleep Gesture:** Hold **Left + Right + Scroll** and shake left/right **3 times** (horizontal yaw) to enter Stage 3 Deep Sleep immediately (both LEDs blink 3×, followed by a 3s input lockout before arming button-wake).
  - **Recalibrate Gesture:** Hold **Left + Right + Scroll** **still** for **3 seconds** (while connected and flat) to recalibrate and update flash offsets.
- **LED Indicators:**
  - **Left LED (`D1` / Calibrated):** Solid ON when active & calibrated; blinks in Stage 1 Rest.
  - **Right LED (`D2` / Click Activity):** Lights up on button press when active; blinks in Stage 2 Standby.
  - **Both LEDs (`D1` + `D2`):** Blink together 3× when entering Stage 3 Deep Sleep, then turn OFF.
  - **Onboard User LED:** Lights up during initial calibration and mirrors button clicks.
- **3-Stage Power Management (Commercial Mouse Style):**
  - **Stage 1 — Light Sleep / Rest (`10s` idle, connected):** Drops scan rate `100 Hz → 20 Hz` and CPU to `80 MHz` (Left LED blinks) while staying connected. Wakes **instantly** on motion or click.
  - **Stage 2 — Standby / Idle (`2 min` idle, connected):** Puts MPU-6050 into **5 Hz accel-only cycle mode** (~20 µA, gyros off; Right LED blinks) while keeping BLE alive. Wakes on a **slight nudge/movement** or click.
  - **Stage 3 — Deep Sleep (`10 min` idle connected, or `2 min` disconnected):** Blinks **both LEDs 3×**, powers down MPU-6050 (~5 µA), stops BLE, and enters **low-power Sleep** with Bluetooth OFF. Wakes on **Left, Right, or Scroll Click**, restores saved calibration offsets, and reconnects BLE automatically.

---

## Board Selection & Pin Routing

Default target in [WirelessAirMouse/WirelessAirMouse.ino](WirelessAirMouse/WirelessAirMouse.ino) is **`BOARD_XIAO_ESP32_S3`** (matching [kicad/CEDD_Mouse/CEDD_finalproject](kicad/CEDD_Mouse/CEDD_finalproject)). To switch boards, toggle the `#define` at the top of the sketch:

```cpp
#define BOARD_XIAO_ESP32_S3
// #define BOARD_ESP32_C3
// #define BOARD_ESP32_S3
```

### Pinout Table

| Function | XIAO ESP32-S3 (Default) | ESP32-C3 Super Mini | ESP32-S3 Super Mini | Notes |
| :--- | :--- | :--- | :--- | :--- |
| **Left Click (`SW1`)** | `D2` (`GPIO 3`) | `GPIO 20` | `GPIO 6` | Switch to `GND` (`INPUT_PULLUP`); Sleep wake |
| **Right Click (`SW3`)** | `D3` (`GPIO 4`) | `GPIO 21` | `GPIO 7` | Switch to `GND` (`INPUT_PULLUP`); Sleep wake |
| **Scroll (`SW2`)** | `D7` (`GPIO 44`) | `GPIO 10` | `GPIO 5` | Switch to `GND` (`INPUT_PULLUP`); Sleep wake |
| **MPU-6050 SDA** | `D4` (`GPIO 5`) | `GPIO 2` | `GPIO 11` | I2C Data |
| **MPU-6050 SCL** | `D5` (`GPIO 6`) | `GPIO 3` | `GPIO 12` | I2C Clock |
| **MPU-6050 VCC / GND** | `3V3` / `GND` | `3V3` / `GND` | `3V3` / `GND` | `AD0` floating/GND → address `0x68` |
| **Calibrated LED (`D1`)** | `D8` (`GPIO 7`) | `GPIO 5` | `GPIO 1` | Via `1kΩ` (`R1`) to `GND` |
| **Click LED (`D2`)** | `D9` (`GPIO 8`) | `GPIO 6` | `GPIO 2` | Via `1kΩ` (`R2`) to `GND` |
| **Onboard Status LED** | `GPIO 21` (Active-LOW) | `GPIO 8` (Active-LOW) | `GPIO 48` (WS2812 RGB) | Calibration & button feedback |

> **PCB Note (XIAO):** On the `CEDD_finalproject` single-sided PCB, bridge `J3` ↔ `J4` with a jumper wire to route `3V3` to the MPU-6050.

---

## Build, Upload & Monitor

### Dependencies
- Board core: **esp32 by Espressif Systems**
- Libraries: **NimBLE-Arduino**, **ESP32-BLE-Mouse**

### CLI (`arduino-cli`)
```bash
# Compile & upload (XIAO ESP32-S3 default — keep CDCOnBoot default/enabled)
arduino-cli compile --upload -p /dev/ttyACM0 --fqbn esp32:esp32:XIAO_ESP32S3 ./WirelessAirMouse

# Serial monitor (rts=off avoids holding ESP32-S3 HWCDC in reset)
arduino-cli monitor -p /dev/ttyACM0 -c baudrate=115200,rts=off
```

*(Arduino IDE: select **XIAO_ESP32S3**, keep **USB CDC On Boot: Enabled**, and open `WirelessAirMouse/WirelessAirMouse.ino`.)*

---

## Pairing & Calibration

1. Power on the mouse — Bluetooth stays **OFF** in sleep mode until you click **Left, Right, or Scroll**.
2. Once clicked, it advertises as **`XIAO ESP32-S3 Air Mouse`** (or `ESP32-C3` / `ESP32-S3 Air Mouse`).
3. Pair via Bluetooth settings on **Windows**, **Linux**, or **Android** (enable Location on Android for BLE discovery).
4. On first-ever connection, keep the mouse flat and still for ~1.5s while the onboard LED is ON; **`D1` turns solid ON** and calibration offsets are saved permanently to internal flash (persisting across disconnects, sleep, and battery unplugs).
5. On future reconnects, wakes, or power-ons, saved calibration offsets are restored automatically. To force a fresh calibration anytime without opening the case, lay the mouse flat and hold **Left + Right + Scroll** still for **3 seconds** while connected (or hold **Scroll + Left** when waking from sleep).

---

## Schematics, Prototypes & Demos

### Seeed Studio XIAO ESP32-S3 (Default)
- **KiCad Project:** [kicad/CEDD_Mouse/CEDD_finalproject](kicad/CEDD_Mouse/CEDD_finalproject)
- **Pin Health Diagnostic Sketch:** [XiaoPinHealthTest/XiaoPinHealthTest.ino](XiaoPinHealthTest/XiaoPinHealthTest.ino)

#### Schematic
![Wireless Air Mouse XIAO ESP32-S3 Schematic](public/schematic_xiao_s3.png)

#### 3D PCB Render

| Front | Back |
| :---: | :---: |
| ![Wireless Air Mouse XIAO ESP32-S3 PCB Front](public/pcb_3d_xiao_s3_front.png) | ![Wireless Air Mouse XIAO ESP32-S3 PCB Back](public/pcb_3d_xiao_s3_back.png) |

### Earlier Super Mini Prototypes

#### ESP32-C3 Super Mini
![Wireless Air Mouse ESP32-C3 Schematic](public/schematic_c3.svg)
![Wireless Air Mouse ESP32-C3 Breadboard Prototype](public/breadboard_c3.jpg)

#### ESP32-S3 Super Mini
![Wireless Air Mouse ESP32-S3 Schematic](public/schematic_s3.svg)
![Wireless Air Mouse ESP32-S3 Breadboard Prototype](public/breadboard_s3.jpg)

### Working Demos

#### Arch Linux
https://github.com/user-attachments/assets/d7c611b4-07c6-410c-aeed-35b9f366da14

#### Windows 11
https://github.com/user-attachments/assets/044e8ecb-bf99-42f8-b70f-0e2770f0f278

---

## Platform Compatibility

| Platform | Status | Notes |
| :--- | :--- | :--- |
| **Windows 10 / 11** | Verified | Native BLE HID mouse, clicks, and scroll. |
| **Linux (Arch / BlueZ)** | Verified | Full tracking, clicks, and scroll. |
| **Android** | Verified | Native BLE pointer, clicks, and scroll. |
| **macOS / iOS** | Untested | Standard BLE HID profile. |
