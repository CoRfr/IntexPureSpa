# 2021–2024 Intex PureSpa (`SC-WF20` / `01 02 55 AA`) RF Protocol & Bridge

Newer Wi-Fi Intex PureSpa models (2021–2024 `SC-WF20` wireless-tablet generation, e.g. **28449EP**, and units reported in [Issue #62](https://github.com/Yogui79/IntexPureSpa/issues/62)) still use a **NiceRF LC12s** at **9600 8N1**, but replaced the legacy 8-byte/17-byte CRC16-XMODEM protocol with a **`01 02 55 AA`** framing protocol.

This PR adds full support in **`src/Spa2021/Spa2021.ino`** and **`src/Tools/SearchSpa2021/SearchSpa2021.ino`** without modifying any legacy 2019–2020 sketches (`src/Spa/` remains untouched).

---

## 1. Wire Framing (`01 02 55 AA`)

```text
01 02 55 AA <L> <type> <payload...> <chk>
```

- **Total length:** `5 + L` bytes.
- **Checksum:** `chk = sum(bytes[2 .. 3 + L]) & 0xFF` (starting from `0x55 0xAA`).
- **Direction bit:** bit `0x80` in `<type>` is `1` for **Tablet → Pump** and `0` for **Pump → Tablet**.

### 16-Byte Display & LED Frame (`L=0x0B`, `type=0x01` Pump→Tablet, `0x81` Tablet ACK ~39 ms later)

Sent every **~2.11 s** while the tablet is awake (and immediately following button presses during blinking target-temp / timer edit mode). `Spa2021.ino` waits for a fresh `0B 01` frame between temperature and sanitizer steps to prevent overshooting on stale readings:

| Byte | Meaning |
|---|---|
| `[6..8]` | 3-character LCD right-to-left: `[8][7][6]`. Digits `0..9`, `0x0B='C'`, `0x11='H'`, `0x12='F'`, `0x0D/0x0E='E'`. Examples: `0B 06 03` = `36C`, `11 03 00` = `03H`, `12 12 00` = `OFF`. |
| `[10]` (`ledA`) | `0x08` = Filter, `0x20` = Bubbles, `0x80` = Sanitizer |
| `[11]` (`ledB`) | `0x01` = Power, `0x02` = Panel Auto-Lock (locks after 30 min idle), `0x04` = Heater Standby (green), `0x20` = Heater Heating (red) |
| `[12..13]` | `blinkA`, `blinkB` (matching `ledA`/`ledB` masks during edit/standby blink) |
| `[14]` | `digitBlink` (`0x01` while editing target temp or sanitizer/filter timer) |

### 20-Byte Telemetry Snapshot (`L=0x0F`, `type=0x0B` Pump→Tablet)

Emitted after state changes:

| Byte | Meaning |
|---|---|
| `[8]` | Current water temperature (°C) |
| `[13]` | Filter timer (`0x80` = off) |
| `[14]` | Sanitizer timer (`0x80` = off, `0x84` = 3 h, `0x88` = 5 h) |
| `[16]` | Target temperature (°C) |

### 9-Byte Button Command (`L=0x04`, `type=0x82` Tablet→Pump, `0x02` Pump ACK ~28 ms later)

Payload bytes `[6..7]` are a big-endian 16-bit button bitmask, followed ~65–80 ms later by a release frame (`00 00`):

| Bitmask (`[6] [7]`) | Button |
|---|---|
| `80 00` | Temp + |
| `00 02` | Temp − |
| `00 01` | Heater |
| `08 00` | Filter |
| `02 00` | Sanitizer (cycles `03H → 05H → 08H → OFF → 03H`; pause ~6–9 s to commit) |
| `20 00` | Bubbles |
| `40 00` | Power |
| `04 00` | Lock / Unlock (hold ~4 s; ~105 ms cadence when tablet is asleep, **25 ms burst** when physical tablet is awake/docked because an awake tablet eavesdrops on `04 02` ACKs and injects `04 82 00 00` Release) |
| `00 00` | Release |

### 8-Byte Sleep / Wake Handshake (`L=0x03`, `type=0x8E`/`0x0E`)

- **Tablet asleep (after ~20 min idle):** Tablet sends `01 02 55 AA 03 8E 55 E5` every ~10 s; pump replies `01 02 55 AA 03 0E 55 65`. No `0B 01` status frames are sent while asleep.
- **RF availability timeout (`RF_OFFLINE_MS = 120000`):** `Spa2021.ino` waits 120 s without any valid RF frame before publishing `offline`, preventing false `unavailable` flaps during 10 s sleep polls (trade-off: a real RF/power outage takes 2 minutes to appear as `offline` in Home Assistant).
- **Wake pump:** Sending `01 02 55 AA 03 8E AA 3A` wakes the pump (`01 02 55 AA 03 0E AA BA`). While driving the pump with the physical tablet asleep, `Spa2021.ino` sends a proxy `0B 81` ACK 65 ms after each `0B 01` frame (cancelled if the real tablet ACKs at ~39 ms) to prevent 10×/s retransmission bursts.

---

## 2. Discovering Channel & Network ID (`SearchSpa2021`)

### Key Findings from Field Testing
1. **Valid LC12s channels are `0x00..0x7F` (2400–2527 MHz):** Sweeping past `0x7F` wraps or fails.
2. **Watch for BK2461 harmonic aliases (`Ch ± 0x20`, `Ch ± 0x60`):** An LC12s tuned to `0x0C` can weakly hear a strong nearby spa on `0x6C` (`0x6C - 0x60`), producing sporadic/garbled frames. Always benchmark candidate channels (`bench` command with Wi-Fi OFF) and pick the channel with the strongest, cleanest bursts.
3. **NID low byte shortcut:** On multiple observed 2021–2024 units (e.g. `Ch=0x2C / NID=0xAA2C` in Issue #62 and `Ch=0x6C / NID=0x986C` on 28449EP), `(NID & 0xFF) == Channel`. Checking the 256 IDs `0x00<ch>..0xFF<ch>` first can find your Network ID in minutes before falling back to the full `0x0000..0xFFFF` passive carrier-gated sweep.
4. **Wi-Fi TX self-interference:** Keep ESP32 Wi-Fi OFF during `GPIO32` carrier-LED channel sweeps so +20 dBm Wi-Fi bursts don't create false peaks.

---

## 3. Building & Flashing (PlatformIO)

1. Copy `src/secrets.example.h` → `src/secrets.h` and set your Wi-Fi, MQTT, and (once discovered) `DEFAULT_CHANNEL` / `DEFAULT_NETWORK_ID`. **Note:** ArduinoOTA is disabled by default unless `SPA_OTA_PASSWORD` is explicitly set to a non-empty string in `src/secrets.h` (if upgrading from an earlier build that relied on a default OTA password, define `SPA_OTA_PASSWORD` before flashing so OTA remains enabled). Optional debug MQTT commands (`IntexSpa/cmd/raw_tx`, `IntexSpa/cmd/config`) are disabled by default and can be enabled at compile time with `-DSPA_ENABLE_DEBUG_CMDS`.
2. Build with PlatformIO:

```bash
# Headless ESP32 (Yogui79 default pins: RX2=16, TX2=17, CS=18, SET=19, LED=32)
pio run -e search2021 -t upload
pio run -e spa2021 -t upload

# LilyGO TTGO T-Display V1.1 (ST7789 LCD + pins RX2=25, TX2=33, SET=26, CS=27, LED=32)
pio run -e search2021-ttgo -t upload
pio run -e spa2021-ttgo -t upload
```

See `src/HomeAutomation/HomeAssistant2021/configuration.yaml` for a ready-to-use Home Assistant MQTT configuration (`climate`, `switch`, `binary_sensor`, `sensor`).
