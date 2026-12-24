# GlucoRing

ESP32 WROOM + GC9A01 240×240 companion display for GlucoTrail. Not a medical device, not a replacement for the phone or glucose meter. Do not use insulin estimates to determine doses.

## Installation and settings

Compile the `glucoring` sketch with Arduino ESP32 and GFX Library for Arduino. CI uses ESP32 Arduino 3.2.1 and Arduino_GFX 1.5.9; select ESP32 Dev Module, Huge APP partition. Original SPI wiring is unchanged: DC 2, CS 5, SCLK 18, MOSI 23, reset 4. On boards lacking reset, verify the actual wiring before changing reset to -1.

Open Serial Monitor at 115200, copy the eight-hex-digit Ring ID, then add it under GlucoTrail > Settings > GlucoRing. Up to eight profiles are supported; sync is one-way and a profile can take up to three minutes to reach the ring. No acknowledgement is available. Settings persist in ESP32 NVS. Daytime layout rotation is suspended during scheduled night mode. Time is supplied by the phone; after reboot without time or after an hour without a time packet the display uses daytime settings. A stale or critical reading overrides dimming.

Brightness defaults to software RGB565 colour dimming. For true backlight PWM, confirm the actual display exposes a PWM-compatible control input or use an appropriate transistor driver. Do not power bare LEDs from a GPIO. Define `GLUCORING_BL_PIN` to an unused GPIO that is safe on your particular board (default -1, disabled). Define `GLUCORING_BL_ACTIVE_LOW=1` for a verified active-low driver. Both Arduino 2.x and 3.x LEDC APIs are handled; only 3.x is targeted by CI. No physical PWM wiring is verified.

## BLE protocol

All payloads use the existing 128-bit service UUID and fit the original 12-byte legacy advertising limit. Multi-byte values are little endian.
- v1: existing glucose, status flags, trend, sensor minute and limits. Invalid with sensor minute 65535 means stale at source.
- v2: version, valid flag, uint16 approximate insulin tenths of a unit, uint16 minutes to last tracked dose finish, uint16 phone local minute, four reserved zero bytes.
- v3: version, uint32 Ring ID, packed day/night layout IDs and night enable, day/night brightness percentages, night start/end in 15-minute units, rotation seconds (0/10/30/60), reserved zero.
- Glucose alternates with supplemental frames. No new firmware is required for old displays to continue decoding v1. Glucose and insulin broadcasts are unencrypted and unauthenticated; only enable insulin sharing if acceptable. Ring ID targets settings, not security or sender authentication.
- Insulin is an optional, rough linear estimate from logged fast insulin and user-entered duration, not a validated pharmacokinetic model. No estimate for missing recent duration or stale data. No dosing advice.

## Hardware acceptance

Test all layouts at high, low, warm-up, stale, invalid, and in-range states; disable/re-enable broadcasts; verify day/night crossing midnight and power-cycle persistence; compare displayed insulin and countdown with logged records; verify actual brightness with the correct backlight driver.
