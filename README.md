# UNO R4 WiFi — 28BYJ-48 Stepper Web Control

Control a **28BYJ-48** stepper motor (via a **ULN2003** driver board) from a phone or
laptop over WiFi, using an **Arduino UNO R4 WiFi**. The board hosts a small web page
with buttons and a live speed slider. Stepping runs on a **hardware timer interrupt**,
so motion stays smooth regardless of network activity.

## Hardware

| Part | Notes |
|------|-------|
| Arduino UNO R4 WiFi | onboard ESP32-S3 provides WiFi |
| 28BYJ-48 stepper (5 V) | unipolar, 5-wire |
| ULN2003 driver board | the small board with the A/B/C/D LEDs |

## Wiring

```
ULN2003        Arduino UNO R4 WiFi
  IN1  ------->  D8
  IN2  ------->  D9
  IN3  ------->  D10
  IN4  ------->  D11
  '-' (GND) --->  GND      (required common ground)
  '+' (5V)  --->  5V
```

Plug the motor's 5-pin connector into the driver's white socket, and keep the small
yellow power jumper installed on the ULN2003 board.

## Setup

1. Open `Stepper_28BYJ48_WiFi/Stepper_28BYJ48_WiFi.ino` in the Arduino IDE.
2. Select board **Arduino UNO R4 WiFi**.
3. Enter your network credentials near the top:
   ```cpp
   const char* WIFI_SSID = "YOUR_WIFI_NAME";
   const char* WIFI_PASS = "YOUR_WIFI_PASSWORD";
   ```
   (Must be a **2.4 GHz** network — the R4's radio does not do 5 GHz.)
4. Upload, then open **Serial Monitor @ 115200**. It prints the IP to open, e.g.
   `>>> Open http://192.168.1.42/`.
5. Type that address into a browser on the **same network**.

If it never connects, update the R4's WiFi firmware via **Tools → Firmware Updater**
and double-check the SSID/password.

## Web controls

- **Run CW / Run CCW / Stop** — continuous rotation.
- **Move by angle** — type degrees and press *Go CW* / *Go CCW*.
- **Jog** — ±10° / ±90° buttons.
- **Speed slider** — 1–15 RPM, applied live.
- **Set Zero** — define the current position as 0°.
- Live status readout (position, speed, mode) polled from `/status`.

## How it works

- **Half-step** drive (8-state sequence): 4096 steps per output-shaft revolution.
- A periodic **FspTimer** interrupt ticks at 10 kHz; a software divider fires exactly
  one step every N ticks, producing evenly spaced pulses independent of HTTP timing.
- **Auto-release**: coils de-energize a short time after each move so the ULN2003
  stays cool at idle.
- A software fallback keeps stepping in `loop()` if a hardware timer can't be claimed.

## HTTP API

The web UI is served from `/`. Motor commands use simple GET requests:

```
/cmd?a=runcw
/cmd?a=runccw
/cmd?a=stop
/cmd?a=cw&v=90        # rotate 90 deg clockwise
/cmd?a=ccw&v=180      # rotate 180 deg counter-clockwise
/cmd?a=rev&v=2        # rotate 2 revolutions
/cmd?a=rpm&v=12       # set speed
/cmd?a=zero           # zero the position
/status               # JSON: {"pos":..,"deg":..,"rpm":..,"mode":".."}
```

## Notes

- The 28BYJ-48 tops out around **15 RPM** at the output shaft; beyond that it stalls.
- Power the driver from **5 V** (not 12 V) to keep the motor and ULN2003 cool.

## License

MIT
