#include <Arduino.h>
#include <driver/i2c.h>
#include <driver/i2s.h>
#include <math.h>

// ---------------------------------------------------------------------------
// Hardware configuration (from smart-wakeup-pcb schematic: U1 XIAO-ESP32-S3)
//   I2C_SDA_3V3 -> D8 (SCK)  -> GPIO7
//   I2C_SCL_3V3 -> D9 (MISO) -> GPIO8
//   I2S_LRCLK   -> D2        -> GPIO3
//   I2S_BCLK    -> D4        -> GPIO5
//   I2S_DIN     -> D5        -> GPIO6 (ESP32 DOUT -> MAX98357A DIN)
// ---------------------------------------------------------------------------

static constexpr i2c_port_t kI2cPort = I2C_NUM_0;
static constexpr int kI2cSdaPin = 7;  // GPIO7 (D8)
static constexpr int kI2cSclPin = 8;  // GPIO8 (D9)
static constexpr uint32_t kI2cFreqHz = 100000;
static constexpr uint8_t kI2cAddr = 0x51;

static constexpr i2s_port_t kI2sPort = I2S_NUM_0;
static constexpr int kI2sLrclkPin = 3;  // GPIO3 (D2)
static constexpr int kI2sBclkPin  = 5;  // GPIO5 (D4)
static constexpr int kI2sDoutPin  = 6;  // GPIO6 (D5)
static constexpr uint32_t kI2sSampleRate = 44100;

// ---------------------------------------------------------------------------
// Command table
// ---------------------------------------------------------------------------
// To add a new command:
//   1. Write a function with signature: void cmd_foo(const char* args)
//   2. Add an entry to `kCommands` below.
// ---------------------------------------------------------------------------

using CommandHandler = void (*)(const char* args);

struct Command {
    const char* name;
    const char* usage;
    const char* description;
    CommandHandler handler;
};

static void cmd_help(const char* args);
static void cmd_ping(const char* args);
static void cmd_info(const char* args);
static void cmd_echo(const char* args);
static void cmd_reboot(const char* args);
static void cmd_bright(const char* args);
static void cmd_scan(const char* args);
static void cmd_pins(const char* args);
static void cmd_raw(const char* args);
static void cmd_diag51(const char* args);
static void cmd_clk(const char* args);
static void cmd_tone(const char* args);

static const Command kCommands[] = {
    {"help",   "help",              "List available commands",                     cmd_help},
    {"ping",   "ping",              "Respond with 'pong'",                         cmd_ping},
    {"info",   "info",              "Print chip, memory, and uptime info",         cmd_info},
    {"echo",   "echo <text>",       "Echo the provided text back over serial",     cmd_echo},
    {"pins",   "pins",              "Read raw SDA/SCL logic levels",               cmd_pins},
    {"scan",   "scan",              "Scan I2C bus for ACKing addresses",           cmd_scan},
    {"diag51", "diag51",            "Diagnose 0x51 ACK behavior",                  cmd_diag51},
    {"clk",    "clk <hz>",          "Set I2C clock frequency (e.g. 100000)",       cmd_clk},
    {"raw",    "raw <b0> [b1 ...]", "Write raw hex bytes to 0x51 (STOP at end)",   cmd_raw},
    {"bright", "bright <0..20>",    "Set brightness via I2C (0..20 or 0x00..0x14)", cmd_bright},
    {"tone",   "tone [hz] [ms]",    "Play I2S sine tone (default 475 Hz, 2000 ms)", cmd_tone},
    {"reboot", "reboot",            "Restart the ESP32-S3",                        cmd_reboot},
};

static constexpr size_t kNumCommands = sizeof(kCommands) / sizeof(kCommands[0]);

// ---------------------------------------------------------------------------
// Command implementations
// ---------------------------------------------------------------------------

static void cmd_help(const char* /*args*/) {
    Serial.println("Available commands:");
    for (size_t i = 0; i < kNumCommands; ++i) {
        Serial.printf("  %-14s %s\n", kCommands[i].usage, kCommands[i].description);
    }
}

static void cmd_ping(const char* /*args*/) {
    Serial.println("pong");
}

static void cmd_info(const char* /*args*/) {
    Serial.printf("Chip:       %s (rev %d)\n", ESP.getChipModel(), ESP.getChipRevision());
    Serial.printf("Cores:      %u @ %u MHz\n", ESP.getChipCores(), ESP.getCpuFreqMHz());
    Serial.printf("Flash:      %u bytes\n", ESP.getFlashChipSize());
    Serial.printf("Free heap:  %u / %u bytes\n", ESP.getFreeHeap(), ESP.getHeapSize());
    Serial.printf("PSRAM:      %u / %u bytes\n", ESP.getFreePsram(), ESP.getPsramSize());
    Serial.printf("Uptime:     %lu ms\n", static_cast<unsigned long>(millis()));
}

static void cmd_echo(const char* args) {
    Serial.println(args);
}

static void cmd_reboot(const char* /*args*/) {
    Serial.println("Rebooting...");
    Serial.flush();
    delay(100);
    ESP.restart();
}

static uint32_t g_i2c_freq_hz = kI2cFreqHz;

static bool i2c_init(uint32_t freq_hz = g_i2c_freq_hz) {
    i2c_config_t conf = {};
    conf.mode = I2C_MODE_MASTER;
    conf.sda_io_num = kI2cSdaPin;
    conf.scl_io_num = kI2cSclPin;
    conf.sda_pullup_en = GPIO_PULLUP_ENABLE;
    conf.scl_pullup_en = GPIO_PULLUP_ENABLE;
    conf.master.clk_speed = freq_hz;

    esp_err_t err = i2c_param_config(kI2cPort, &conf);
    if (err != ESP_OK) {
        Serial.printf("i2c_param_config failed: %s\n", esp_err_to_name(err));
        return false;
    }

    err = i2c_driver_install(kI2cPort, conf.mode, 0, 0, 0);
    if (err != ESP_OK) {
        Serial.printf("i2c_driver_install failed: %s\n", esp_err_to_name(err));
        return false;
    }
    g_i2c_freq_hz = freq_hz;
    return true;
}

static esp_err_t i2c_probe(uint8_t addr) {
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (addr << 1) | I2C_MASTER_WRITE, true);
    i2c_master_stop(cmd);
    const esp_err_t err = i2c_master_cmd_begin(kI2cPort, cmd, pdMS_TO_TICKS(50));
    i2c_cmd_link_delete(cmd);
    return err;
}

static void cmd_pins(const char* /*args*/) {
    Serial.printf("GPIO%d (SDA): %d, GPIO%d (SCL): %d, freq: %lu Hz\n",
                  kI2cSdaPin, digitalRead(kI2cSdaPin),
                  kI2cSclPin, digitalRead(kI2cSclPin),
                  static_cast<unsigned long>(g_i2c_freq_hz));
}

static void cmd_scan(const char* /*args*/) {
    Serial.printf("Scanning I2C (SDA=GPIO%d, SCL=GPIO%d, %lu Hz)...\n",
                  kI2cSdaPin, kI2cSclPin, static_cast<unsigned long>(g_i2c_freq_hz));
    int found = 0;
    for (uint8_t addr = 0x01; addr < 0x7F; ++addr) {
        const esp_err_t err = i2c_probe(addr);
        if (err == ESP_OK) {
            Serial.printf("  FOUND 0x%02X\n", addr);
            ++found;
        } else if (err == ESP_ERR_TIMEOUT) {
            Serial.printf("  TIMEOUT at 0x%02X (bus stuck?)\n", addr);
            break;
        }
    }
    Serial.printf("Scan complete: %d device(s) found.\n", found);
}

static void cmd_diag51(const char* /*args*/) {
    auto p = [](const char* name, esp_err_t err) {
        Serial.printf("  %-32s -> %s (%d)\n", name, esp_err_to_name(err), err);
    };
    auto w = [](uint8_t r0, uint8_t r1, uint8_t v, bool repstart) -> esp_err_t {
        i2c_cmd_handle_t cmd = i2c_cmd_link_create();
        i2c_master_start(cmd);
        i2c_master_write_byte(cmd, (kI2cAddr << 1) | I2C_MASTER_WRITE, true);
        i2c_master_write_byte(cmd, r0, true);
        i2c_master_write_byte(cmd, r1, true);
        if (repstart) {
            i2c_master_start(cmd);
        } else {
            i2c_master_stop(cmd);
            esp_err_t e = i2c_master_cmd_begin(kI2cPort, cmd, pdMS_TO_TICKS(100));
            i2c_cmd_link_delete(cmd);
            if (e != ESP_OK) return e;
            cmd = i2c_cmd_link_create();
            i2c_master_start(cmd);
        }
        i2c_master_write_byte(cmd, (kI2cAddr << 1) | I2C_MASTER_WRITE, true);
        i2c_master_write_byte(cmd, v, true);
        i2c_master_stop(cmd);
        esp_err_t e = i2c_master_cmd_begin(kI2cPort, cmd, pdMS_TO_TICKS(100));
        i2c_cmd_link_delete(cmd);
        return e;
    };
    auto w_reg_only = [](uint8_t r0, uint8_t r1) -> esp_err_t {
        i2c_cmd_handle_t cmd = i2c_cmd_link_create();
        i2c_master_start(cmd);
        i2c_master_write_byte(cmd, (kI2cAddr << 1) | I2C_MASTER_WRITE, true);
        i2c_master_write_byte(cmd, r0, true);
        i2c_master_write_byte(cmd, r1, true);
        i2c_master_stop(cmd);
        esp_err_t e = i2c_master_cmd_begin(kI2cPort, cmd, pdMS_TO_TICKS(100));
        i2c_cmd_link_delete(cmd);
        return e;
    };

    Serial.println("diag51:");
    p("1. probe 0x51", i2c_probe(0x51));
    p("2. 00 02 (STOP only)", w_reg_only(0x00, 0x02));
    p("3. 00 04 (STOP only)", w_reg_only(0x00, 0x04));
    p("4. 00 04 RS AA", w(0x00, 0x04, 0xAA, true));
    p("5. 00 02 RS 05", w(0x00, 0x02, 0x05, true));
    delay(10);
    p("6. 00 02 RS 05 (after 10ms)", w(0x00, 0x02, 0x05, true));
    delay(10);
    p("7. 00 04 RS AA (after 10ms)", w(0x00, 0x04, 0xAA, true));
    delay(10);
    p("8. 00 02 STOP 05", w(0x00, 0x02, 0x05, false));
}

static void cmd_clk(const char* args) {
    if (args == nullptr || *args == '\0') {
        Serial.printf("Current I2C clock: %lu Hz\n", static_cast<unsigned long>(g_i2c_freq_hz));
        return;
    }
    const long hz = strtol(args, nullptr, 0);
    if (hz < 1000 || hz > 1000000) {
        Serial.println("Expected clock between 1000 and 1000000 Hz.");
        return;
    }
    i2c_driver_delete(kI2cPort);
    if (i2c_init(static_cast<uint32_t>(hz))) {
        Serial.printf("I2C clock set to %lu Hz\n", static_cast<unsigned long>(g_i2c_freq_hz));
    }
}

static void cmd_raw(const char* args) {
    uint8_t buf[32];
    size_t n = 0;
    const char* p = args;
    while (p != nullptr && *p != '\0' && n < sizeof(buf)) {
        char* end = nullptr;
        const long v = strtol(p, &end, 16);
        if (end == p) {
            break;
        }
        buf[n++] = static_cast<uint8_t>(v & 0xFF);
        p = end;
    }
    if (n == 0) {
        Serial.println("Usage: raw <hex byte> [hex byte ...]");
        return;
    }
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (kI2cAddr << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write(cmd, buf, n, true);
    i2c_master_stop(cmd);
    const esp_err_t err = i2c_master_cmd_begin(kI2cPort, cmd, pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);
    Serial.printf("raw write (%u bytes) to 0x%02X -> %s (%d)\n",
                  static_cast<unsigned>(n), kI2cAddr, esp_err_to_name(err), err);
}

static bool i2c_write_reg_byte(uint8_t reg_hi, uint8_t reg_lo, uint8_t value, const char* label) {
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    // Phase 1: START -> addr(W) -> reg_hi -> reg_lo
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (kI2cAddr << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg_hi, true);
    i2c_master_write_byte(cmd, reg_lo, true);
    // Phase 2: REPSTART -> addr(W) -> value -> STOP
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (kI2cAddr << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, value, true);
    i2c_master_stop(cmd);

    const esp_err_t err = i2c_master_cmd_begin(kI2cPort, cmd, pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);

    if (err != ESP_OK) {
        Serial.printf("I2C error (%s): %s (%d)\n", label, esp_err_to_name(err), err);
        return false;
    }
    return true;
}

static void cmd_bright(const char* args) {
    if (args == nullptr || *args == '\0') {
        Serial.println("Usage: bright <0..20 | 0x00..0x14>");
        return;
    }

    char* end = nullptr;
    const long level = strtol(args, &end, 0);
    while (end != nullptr && (*end == ' ' || *end == '\t')) {
        ++end;
    }
    if (end == args || *end != '\0' || level < 0x00 || level > 0x14) {
        Serial.println("Invalid brightness level. Expected 0..20 (or 0x00..0x14).");
        return;
    }

    const uint8_t brightness = static_cast<uint8_t>(level);

    // Wake quirk: if the lamp is asleep/off, an empty write to 0x51 wakes it
    // (it will NACK this first packet, so ignore the return code).
    (void)i2c_probe(kI2cAddr);
    delay(5);

    const bool ok1 = i2c_write_reg_byte(0x00, 0x02, brightness, "brightness");
    if (ok1) {
        Serial.printf("brightness (0x00,0x02 -> 0x%02X): OK\n", brightness);
    }
    const bool ok2 = i2c_write_reg_byte(0x00, 0x04, 0xAA, "commit");
    if (ok2) {
        Serial.println("commit (0x00,0x04 -> 0xAA): OK");
    }

    if (ok1 && ok2) {
        Serial.printf("Brightness set to 0x%02X (%u)\n", brightness, brightness);
    }
}

static void cmd_tone(const char* args) {
    float freq_hz = 475.0f;
    uint32_t duration_ms = 2000;

    if (args != nullptr && *args != '\0') {
        char* end = nullptr;
        const float parsed_freq = strtof(args, &end);
        if (end != args && parsed_freq > 0.0f && parsed_freq <= 20000.0f) {
            freq_hz = parsed_freq;
            while (*end == ' ' || *end == '\t') {
                ++end;
            }
            if (*end != '\0') {
                char* end2 = nullptr;
                const long parsed_ms = strtol(end, &end2, 10);
                if (end2 != end && parsed_ms > 0 && parsed_ms <= 60000) {
                    duration_ms = static_cast<uint32_t>(parsed_ms);
                }
            }
        } else {
            Serial.println("Usage: tone [freq_hz] [duration_ms]");
            return;
        }
    }

    i2s_config_t i2s_cfg = {};
    i2s_cfg.mode = static_cast<i2s_mode_t>(I2S_MODE_MASTER | I2S_MODE_TX);
    i2s_cfg.sample_rate = kI2sSampleRate;
    i2s_cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
    i2s_cfg.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;
    i2s_cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
    i2s_cfg.intr_alloc_flags = 0;
    i2s_cfg.dma_buf_count = 6;
    i2s_cfg.dma_buf_len = 256;
    i2s_cfg.use_apll = false;
    i2s_cfg.tx_desc_auto_clear = true;

    esp_err_t err = i2s_driver_install(kI2sPort, &i2s_cfg, 0, nullptr);
    if (err != ESP_OK) {
        Serial.printf("i2s_driver_install failed: %s\n", esp_err_to_name(err));
        return;
    }

    i2s_pin_config_t pin_cfg = {};
    pin_cfg.bck_io_num = kI2sBclkPin;
    pin_cfg.ws_io_num = kI2sLrclkPin;
    pin_cfg.data_out_num = kI2sDoutPin;
    pin_cfg.data_in_num = I2S_PIN_NO_CHANGE;

    err = i2s_set_pin(kI2sPort, &pin_cfg);
    if (err != ESP_OK) {
        Serial.printf("i2s_set_pin failed: %s\n", esp_err_to_name(err));
        i2s_driver_uninstall(kI2sPort);
        return;
    }

    Serial.printf("Playing %.1f Hz for %lu ms (BCLK=GPIO%d, LRCLK=GPIO%d, DOUT=GPIO%d)...\n",
                  freq_hz, static_cast<unsigned long>(duration_ms),
                  kI2sBclkPin, kI2sLrclkPin, kI2sDoutPin);

    const uint32_t total_frames = (kI2sSampleRate * duration_ms) / 1000;
    const uint32_t fade_frames = kI2sSampleRate / 100;  // 10 ms fade in/out
    const float amplitude = 8000.0f;
    const float phase_step = (2.0f * static_cast<float>(M_PI) * freq_hz) / static_cast<float>(kI2sSampleRate);

    constexpr size_t kChunkFrames = 256;
    int16_t buf[kChunkFrames * 2];  // stereo L/R interleaved
    float phase = 0.0f;
    uint32_t frame_idx = 0;

    while (frame_idx < total_frames) {
        const size_t n = min(static_cast<uint32_t>(kChunkFrames), total_frames - frame_idx);
        for (size_t i = 0; i < n; ++i) {
            const uint32_t cur = frame_idx + i;
            float env = 1.0f;
            if (cur < fade_frames) {
                env = static_cast<float>(cur) / static_cast<float>(fade_frames);
            } else if (total_frames - cur < fade_frames) {
                env = static_cast<float>(total_frames - cur) / static_cast<float>(fade_frames);
            }
            const int16_t sample = static_cast<int16_t>(sinf(phase) * amplitude * env);
            buf[2 * i] = sample;
            buf[2 * i + 1] = sample;
            phase += phase_step;
            if (phase >= 2.0f * static_cast<float>(M_PI)) {
                phase -= 2.0f * static_cast<float>(M_PI);
            }
        }
        size_t written = 0;
        i2s_write(kI2sPort, buf, n * 2 * sizeof(int16_t), &written, portMAX_DELAY);
        frame_idx += n;
    }

    i2s_zero_dma_buffer(kI2sPort);
    i2s_driver_uninstall(kI2sPort);
    Serial.println("Done.");
}

// ---------------------------------------------------------------------------
// Line parser & dispatcher
// ---------------------------------------------------------------------------

static char line_buf[256];
static size_t line_len = 0;

static void print_prompt() {
    Serial.print("> ");
}

static void handle_line(char* line) {
    // Trim leading whitespace
    while (*line == ' ' || *line == '\t') {
        ++line;
    }

    // Trim trailing whitespace
    size_t len = strlen(line);
    while (len > 0 && (line[len - 1] == ' ' || line[len - 1] == '\t')) {
        line[--len] = '\0';
    }

    if (len == 0) {
        return;
    }

    // Split into command name and args
    char* args = line;
    while (*args != '\0' && *args != ' ' && *args != '\t') {
        ++args;
    }
    if (*args != '\0') {
        *args++ = '\0';
        while (*args == ' ' || *args == '\t') {
            ++args;
        }
    }

    for (size_t i = 0; i < kNumCommands; ++i) {
        if (strcasecmp(line, kCommands[i].name) == 0) {
            kCommands[i].handler(args);
            return;
        }
    }

    Serial.printf("Unknown command: '%s'. Type 'help' for a list of commands.\n", line);
}

static void poll_serial() {
    while (Serial.available() > 0) {
        const char c = static_cast<char>(Serial.read());

        if (c == '\r' || c == '\n') {
            // Handle CRLF cleanly by skipping empty lines from the second char
            if (line_len > 0) {
                line_buf[line_len] = '\0';
                handle_line(line_buf);
                line_len = 0;
                print_prompt();
            }
            continue;
        }

        if (c == '\b' || c == 0x7F) {
            if (line_len > 0) {
                --line_len;
            }
            continue;
        }

        if (line_len < sizeof(line_buf) - 1) {
            line_buf[line_len++] = c;
        }
    }
}

// ---------------------------------------------------------------------------
// Arduino entry points
// ---------------------------------------------------------------------------

void setup() {
    Serial.begin(115200);

    // Initialize I2C bus (GPIO5 SDA, GPIO6 SCL, internal pull-ups enabled)
    i2c_init();

    // Wait briefly for USB CDC host to attach without blocking standalone boot
    const unsigned long start = millis();
    while (!Serial && (millis() - start < 3000)) {
        delay(10);
    }

    Serial.println();
    Serial.println("HF3580 Smart Wakeup - ESP32-S3 Serial CLI");
    Serial.println("Type 'help' for available commands.");
    print_prompt();
}

void loop() {
    poll_serial();
}
