# ESP32-S3 Firmware (Serial CLI)

Minimal PlatformIO project for the Seeed Studio XIAO ESP32-S3 (`seeed_xiao_esp32s3`) with a USB serial command interface.

## Build & Flash

```bash
# Build only
pio run -d firmware

# Build and flash over USB (/dev/ttyACM0)
pio run -d firmware -t upload

# Open the interactive serial monitor (Ctrl+C to exit)
pio device monitor -d firmware
```

If the board enumerates on a different port, override it:

```bash
pio run -d firmware -t upload --upload-port /dev/ttyACM1
pio device monitor -d firmware -p /dev/ttyACM1
```

## Built-in Commands

- `help` — List available commands
- `ping` — Respond with `pong`
- `info` — Print chip, flash, heap, PSRAM, and uptime info
- `echo <text>` — Echo the provided text back
- `bright <0..20>` — Set brightness via I2C (`0x51`, GPIO7/D8 SDA / GPIO8/D9 SCL), accepting decimal `0..20` or hex `0x00..0x14`
- `tone [hz] [ms]` — Play an I2S sine tone (default `475` Hz, `2000` ms; `LRCLK=GPIO3/D2`, `BCLK=GPIO5/D4`, `DOUT=GPIO6/D5`)
- `reboot` — Restart the ESP32-S3

## Adding a Function

1. Add a handler in `firmware/src/main.cpp`:
   ```cpp
   static void cmd_my_fn(const char* args) {
       Serial.printf("Running my_fn with: %s\n", args);
   }
   ```
2. Register it in `kCommands`:
   ```cpp
   {"my_fn", "my_fn [args]", "Description", cmd_my_fn},
   ```
3. Flash with `pio run -d firmware -t upload`.
