/*
 * Intex PureSpa 2021-2024 (SC-WF20) MQTT-Driven RF Discovery Tool (ESP32 + NiceRF LC12s)
 *
 * Key design:
 *   1. Boot-time pristine WIFI_OFF jobs (`bench`, `sweep`) via NVS `boot_job` so ESP32 2.4 GHz
 *      Wi-Fi never pollutes channel discovery or crashes lwIP/ArduinoOTA on mode toggles.
 *   2. Live `LED_SENSE_PIN` (default GPIO32) carrier-LED health calibration (`ledcheck` or auto
 *      before NID scan): compares 6s on a quiet control channel (`ch-2`) against 6s on the spa
 *      channel with Wi-Fi STA connected (no `client.loop()` during sample windows).
 *   3. Protocol-agnostic carrier-gated Passive Scan as Pass 0 (ideal for 2021-2024 `SC-WF20` /
 *      `01 02 55 AA` models): waits for a settled on-air RF burst on `LED_SENSE_PIN` + 100 ms
 *      post-burst UART drain, advancing immediately on 0 bytes (~2x faster than blind dwell),
 *      holding `id` across short RF pauses (<30s), and auto-falling back to 2400 ms fixed passive
 *      dwell if the LED stops pulsing for >=30s (with auto-recovery if pulses return).
 *   4. Endless multi-strategy fallback loop (combined 2021 active polls in 1 EEPROM write,
 *      19200 baud passive, ch-1 / ch+1 passive, combined legacy polls) + 2600 ms differential
 *      re-verification on any >=1-byte candidate.
 *
 * Build with `-DUSE_TTGO_DISPLAY` for LilyGO TTGO T-Display V1.1 status LCD;
 * omit for headless ESP32 boards (defaults to RX2=16, TX2=17, CS=18, SET=19, LED=32).
 *
 * MQTT commands on `IntexSpa/chsearch/cmd`:
 *   - `sweep` or `sweep:<listen_ms>` -> full 0x00..0x7F WIFI_OFF sweep
 *   - `bench:<hex_csv>:<dwell_ms>[:tickle]` -> e.g. `bench:0A,0B,0C,0D:6000`
 *   - `ledcheck[:<ch_hex>]` -> live 12s Wi-Fi-ON carrier-LED check (quiet ch vs spa ch)
 *   - `sniff:<ch_hex>:<netid_hex>:<ms>[:poll]` -> direct single-ID capture
 *   - `nid:<ch_hex>[:<start_id_hex>[:<pass_idx>]]` -> start/resume endless NID marathon
 *   - `monitor:<ch_hex>:<netid_hex>` -> stream decoded RF frames to `IntexSpa/spa/rx`
 *   - `stop` -> pause active NID marathon / monitor and return to idle
 */

#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <vector>
#include "EspMQTTClient.h"
#ifdef USE_TTGO_DISPLAY
#include <TFT_eSPI.h>
#endif

#if __has_include("secrets.h")
#include "secrets.h"
#elif __has_include("../secrets.h")
#include "../secrets.h"
#elif __has_include("../../secrets.h")
#include "../../secrets.h"
#endif

#ifndef SPA_WIFI_SSID
#define SPA_WIFI_SSID      "YourSSID"
#endif
#ifndef SPA_WIFI_PASSWORD
#define SPA_WIFI_PASSWORD  "YourPassword"
#endif
#ifndef SPA_MQTT_BROKER
#define SPA_MQTT_BROKER    "192.168.1.200"
#endif
#ifndef SPA_MQTT_PORT
#define SPA_MQTT_PORT      1883
#endif
#ifndef SPA_MQTT_USER
#define SPA_MQTT_USER      "intex-spa"
#endif
#ifndef SPA_MQTT_PASSWORD
#define SPA_MQTT_PASSWORD  "changeme"
#endif
#ifndef SPA_OTA_PASSWORD
#warning "SPA_OTA_PASSWORD is not defined - ArduinoOTA is disabled"
#define SPA_OTA_PASSWORD      ""
#endif

#define FW_VERSION            "search2021-v2"
#define NID_STRATEGY_VERSION  "v1"
#define mySerial              Serial2
#ifndef PIN_RX2
#define PIN_RX2               16
#endif
#ifndef PIN_TX2
#define PIN_TX2               17
#endif
#ifndef DO_SET
#define DO_SET                19
#endif
#ifndef DO_CS
#define DO_CS                 18
#endif
#ifndef LED_SENSE_PIN
#define LED_SENSE_PIN         32
#endif
#ifndef TICKLE_PIN
#define TICKLE_PIN            21
#endif
#ifndef BTN_LEFT
#define BTN_LEFT              0
#endif

static const uint8_t NUM_CHANNELS = 128; // 0x00..0x7F

#ifdef USE_TTGO_DISPLAY
TFT_eSPI tft = TFT_eSPI();
#endif
Preferences prefs;

EspMQTTClient client(
  SPA_WIFI_SSID,
  SPA_WIFI_PASSWORD,
  SPA_MQTT_BROKER,
  SPA_MQTT_USER,
  SPA_MQTT_PASSWORD,
  "IntexSpaChSearch",
  SPA_MQTT_PORT
);

enum Mode {
  MODE_IDLE = 0,
  MODE_RUN_NID,
  MODE_MONITOR
};

// Live monitor state (streams full decoded frames on ch/nid to IntexSpa/spa/rx)
static uint8_t  monChannel      = 0x00;
static uint16_t monNetId        = 0x0000;
static uint8_t  monBuf[128];
static size_t   monLen          = 0;
static uint32_t monLastByteMs   = 0;
static uint32_t monLastPubMs    = 0;
static uint32_t monFrameCount   = 0;
static bool     monOnlyChanges  = false;
static String   monLastFrameA   = "";
static String   monLastFrameB   = "";

static Mode     currentMode   = MODE_IDLE;
static String   lastSummary   = "idle (send MQTT cmd)";
static String   lc12Version   = "none";
static uint32_t ackOkCount    = 0;
static uint32_t ackErrCount   = 0;
static String   lastAckDiag   = "none";

// Buffered pristine-RF job report to publish on first MQTT connect
static std::vector<String> pendingLines;
static String              pendingTopic   = "";
static String              pendingSummary = "";

// NID marathon state
static uint8_t  nidChannel      = 0x0C;
static uint32_t nidCurrentId    = 0;
static uint8_t  nidPass         = 0;
static uint32_t nidLoopCount    = 0;
static bool     nidFound        = false;
static uint8_t  nidFoundCh      = 0x0C;
static uint16_t nidFoundId      = 0;
static String   nidFoundHex     = "";
static String   nidFoundRsn     = "";
static uint16_t nidCandidates   = 0;
static uint32_t nidStartMs      = 0;
static uint32_t nidIdsProbed    = 0;
static uint32_t lastMqttMs      = 0;

// GPIO32 carrier-sense gating state
static bool     ledCheckDone      = false;
static bool     quietChannelClean = false;
static bool     ledGateHealthy    = false;
static bool     ledGateActive     = false;
static String   lastLedCheckMsg   = "pending";
static uint32_t gatedBurstCount   = 0;
static uint32_t rfSilentCount     = 0;
static uint8_t  rfSilentStreak    = 0;
static uint8_t  rfResumeStreak    = 0;

static void drainSerial2() {
  while (mySerial.available()) {
    mySerial.read();
  }
}

static uint16_t calcCrcXmodem(const uint8_t *msg, size_t n) {
  uint16_t crc = 0;
  while (n--) {
    crc ^= (uint16_t)(*msg++) << 8;
    for (int i = 0; i < 8; i++) {
      if (crc & 0x8000) crc = (crc << 1) ^ 0x1021;
      else              crc <<= 1;
    }
  }
  return crc;
}

static String toHexStr(const uint8_t *buf, size_t len) {
  String s = "";
  size_t cap = len > 64 ? 64 : len;
  for (size_t i = 0; i < cap; i++) {
    char tmp[4];
    snprintf(tmp, sizeof(tmp), "%02X", buf[i]);
    if (i > 0) s += " ";
    s += tmp;
  }
  if (len > cap) s += " ...";
  return s;
}

static bool otaEnabled = false;

static void logMqtt(const String &msg) {
  Serial.println(msg);
  if (client.isConnected()) {
    client.publish("IntexSpa/nidsearch/log", msg);
  }
}

static String queryLc12Version() {
  uint8_t cmd[18] = {0xAA, 0x5D};
  cmd[17] = 0x07;

  digitalWrite(DO_SET, LOW);
  delay(40);
  mySerial.updateBaudRate(9600);
  drainSerial2();
  mySerial.write(cmd, sizeof(cmd));
  mySerial.flush();

  uint8_t buf[32];
  size_t n = 0;
  uint32_t dl = millis() + 200;
  while ((int32_t)(millis() - dl) < 0 && n < sizeof(buf)) {
    if (mySerial.available()) buf[n++] = (uint8_t)mySerial.read();
  }
  delay(5);
  digitalWrite(DO_SET, HIGH);
  delay(35);
  drainSerial2();

  if (n == 0) return "";
  return toHexStr(buf, n);
}

static bool configureLc12Baud(uint8_t ch, uint16_t netId, uint8_t rfPower, uint8_t baudCode) {
  ch &= 0x7F;
  uint8_t cfg[18] = {
    0xAA, 0x5A,
    0xB9, 0x46,
    (uint8_t)(netId >> 8), (uint8_t)(netId & 0xFF),
    0x00, rfPower,    // 0x00 = +12 dBm max, 0x03 = 0 dBm
    0x00, baudCode,   // 0x04 = 9600, 0x05 = 19200
    0x00, ch,
    0x00, 0x00, 0x00,
    0x12, 0x00,
    0x00
  };
  uint8_t sum = 0;
  for (int i = 0; i < 17; i++) sum += cfg[i];
  cfg[17] = sum;

  for (int attempt = 0; attempt < 2; attempt++) {
    digitalWrite(DO_SET, LOW);
    delay(attempt == 0 ? 35 : 80);
    mySerial.updateBaudRate(9600); // LC12s config mode is ALWAYS 9600 8N1 (must reset on retry!)
    drainSerial2();
    mySerial.write(cfg, sizeof(cfg));
    mySerial.flush();

    uint8_t ack[18];
    size_t got = 0;
    uint32_t dl = millis() + 200;
    while ((int32_t)(millis() - dl) < 0 && got < sizeof(ack)) {
      if (mySerial.available()) ack[got++] = (uint8_t)mySerial.read();
    }
    delay(5); // hold margin after final stop bit before raising SET
    drainSerial2();
    digitalWrite(DO_SET, HIGH);
    delay(35); // BK2461 PLL & transparent RX/TX recovery margin
    if (baudCode == 0x05) mySerial.updateBaudRate(19200);
    drainSerial2();

    if (got == 18 && ack[0] == 0xAA && ack[1] == 0x5B &&
        ack[4] == (uint8_t)(netId >> 8) && ack[5] == (uint8_t)(netId & 0xFF) &&
        ack[11] == ch) {
      ackOkCount++;
      return true;
    }
    lastAckDiag = String("got=") + got + " hex=" + toHexStr(ack, got);
  }
  ackErrCount++;
  return false;
}

static bool configureLc12(uint8_t ch, uint16_t netId, uint8_t rfPower) {
  return configureLc12Baud(ch, netId, rfPower, 0x04);
}

struct DwellStats {
  uint8_t  ch;
  uint16_t totalEdges;
  uint16_t burstCount;
  String   burstLog;
  bool     ackOk;
};

static DwellStats dwellOnChannel(uint8_t ch, uint32_t dwellMs, bool useTickle) {
  DwellStats st;
  st.ch = ch & 0x7F;
  st.totalEdges = 0;
  st.burstCount = 0;
  st.burstLog = "";
  st.ackOk = configureLc12(st.ch, 0x0000, 0x03);

  int last = digitalRead(LED_SENSE_PIN);
  uint32_t start = millis();
  uint32_t nextTickle = start + 400;
  uint32_t nextYield = start + 30;
  uint32_t lastEdgeMs = 0;
  uint32_t burstStartRel = 0;
  uint16_t curBurstEdges = 0;

  while ((uint32_t)(millis() - start) < dwellMs) {
    uint32_t nowMs = millis();
    int now = digitalRead(LED_SENSE_PIN);
    if (now != last) {
      last = now;
      st.totalEdges++;
      if (curBurstEdges == 0) {
        burstStartRel = nowMs - start;
        curBurstEdges = 1;
      } else if (nowMs - lastEdgeMs > 80) {
        st.burstCount++;
        if (st.burstCount <= 12) {
          char b[24];
          snprintf(b, sizeof(b), "@%lums:%ue ", (unsigned long)burstStartRel, curBurstEdges);
          st.burstLog += b;
        }
        burstStartRel = nowMs - start;
        curBurstEdges = 1;
      } else {
        curBurstEdges++;
      }
      lastEdgeMs = nowMs;
    }

    if (useTickle && (int32_t)(nowMs - nextTickle) >= 0) {
      digitalWrite(TICKLE_PIN, !digitalRead(TICKLE_PIN));
      nextTickle = nowMs + 400;
    }
    if ((int32_t)(nowMs - nextYield) >= 0) {
      yield();
      nextYield = nowMs + 30;
    }
    delayMicroseconds(100);
  }

  if (curBurstEdges > 0) {
    st.burstCount++;
    if (st.burstCount <= 12) {
      char b[24];
      snprintf(b, sizeof(b), "@%lums:%ue ", (unsigned long)burstStartRel, curBurstEdges);
      st.burstLog += b;
    }
  }
  digitalWrite(TICKLE_PIN, LOW);
  return st;
}

static void runLedHealthCheck(uint8_t spaCh) {
  spaCh &= 0x7F;
  uint8_t quietCh = (spaCh >= 2) ? (spaCh - 2) : (spaCh + 2);

#ifdef USE_TTGO_DISPLAY
  tft.fillScreen(TFT_BLACK);
  tft.fillRect(0, 0, 240, 24, TFT_DARKCYAN);
  tft.setTextColor(TFT_WHITE, TFT_DARKCYAN);
  tft.setTextSize(2);
  tft.setCursor(4, 4);
  tft.print("GPIO32 LED CHECK");
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setCursor(4, 34);
  tft.printf("Quiet 0x%02X (6s)...\nSpa   0x%02X (6s)...", quietCh, spaCh);
#endif

  if (client.isConnected()) client.loop();
  DwellStats qSt = dwellOnChannel(quietCh, 6000, false);
  if (client.isConnected()) client.loop();
  DwellStats sSt = dwellOnChannel(spaCh, 6000, false);
  if (client.isConnected()) client.loop();

  quietChannelClean = (qSt.burstCount == 0 && qSt.totalEdges <= 1);
  bool spaAlive     = (sSt.burstCount >= 2 && sSt.totalEdges >= 4 && sSt.totalEdges <= 120);
  ledGateHealthy    = (quietChannelClean && spaAlive);
  ledGateActive     = ledGateHealthy;
  ledCheckDone      = true;
  rfSilentStreak    = 0;
  rfResumeStreak    = 0;

  const char *gateTag = "ACTIVE_OK";
  if (!quietChannelClean) {
    gateTag = "FALLBACK_2400MS(QUIET_CH_NOISY)";
  } else if (!spaAlive) {
    gateTag = "FALLBACK_2400MS(SPA_LED_NO_BURSTS)";
  }

  char buf[340];
  snprintf(buf, sizeof(buf),
           "gate=%s spa=0x%02X(edges=%u bursts=%u %s) quiet=0x%02X(edges=%u bursts=%u) wifi_ch=%d rssi=%d",
           gateTag,
           spaCh, sSt.totalEdges, sSt.burstCount,
           sSt.burstLog.length() ? sSt.burstLog.c_str() : "silent",
           quietCh, qSt.totalEdges, qSt.burstCount,
           WiFi.channel(), WiFi.RSSI());
  lastLedCheckMsg = String(buf);

  if (client.isConnected()) {
    client.publish("IntexSpa/nidsearch/led_check", lastLedCheckMsg, true);
  }
  logMqtt(String("LED_CHECK ") + lastLedCheckMsg);
}

static void executePristineBench(const String &spec) {
  String chCsv = "0B,0C,0D,4B,4C,4D,6B,6C,6D";
  uint32_t dwellMs = 15000;
  bool useTickle = false;

  int p1 = spec.indexOf(':');
  if (p1 > 0) {
    int p2 = spec.indexOf(':', p1 + 1);
    if (p2 > 0) {
      chCsv = spec.substring(p1 + 1, p2);
      int p3 = spec.indexOf(':', p2 + 1);
      if (p3 > 0) {
        dwellMs = (uint32_t)strtoul(spec.substring(p2 + 1, p3).c_str(), nullptr, 10);
        String tail = spec.substring(p3 + 1);
        tail.toLowerCase();
        useTickle = (tail.indexOf("tickle") >= 0 || tail == "1");
      } else {
        dwellMs = (uint32_t)strtoul(spec.substring(p2 + 1).c_str(), nullptr, 10);
      }
    } else {
      chCsv = spec.substring(p1 + 1);
    }
  }
  if (dwellMs < 1000) dwellMs = 1000;
  if (dwellMs > 60000) dwellMs = 60000;

  uint8_t chList[32];
  size_t nCh = 0;
  int startIdx = 0;
  while (startIdx < (int)chCsv.length() && nCh < 32) {
    int comma = chCsv.indexOf(',', startIdx);
    String tok = (comma < 0) ? chCsv.substring(startIdx) : chCsv.substring(startIdx, comma);
    tok.trim();
    if (tok.length() > 0) {
      long v = strtol(tok.c_str(), nullptr, 16);
      chList[nCh++] = (uint8_t)(v & 0x7F);
    }
    if (comma < 0) break;
    startIdx = comma + 1;
  }

  pendingLines.clear();
  pendingTopic = "IntexSpa/chsearch/bench_channel";
  uint8_t bestCh = 0;
  uint16_t bestEdges = 0;

  for (size_t i = 0; i < nCh; i++) {
#ifdef USE_TTGO_DISPLAY
    tft.fillScreen(TFT_BLACK);
    tft.fillRect(0, 0, 240, 24, TFT_DARKGREEN);
    tft.setTextColor(TFT_WHITE, TFT_DARKGREEN);
    tft.setTextSize(2);
    tft.setCursor(4, 4);
    tft.printf("BENCH %u/%u 0x%02X", (unsigned)(i + 1), (unsigned)nCh, chList[i]);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.setCursor(4, 34);
    tft.printf("Dwell: %lus\nWiFi: OFF (boot)\nTickle: %s",
               (unsigned long)(dwellMs / 1000), useTickle ? "ON" : "OFF");
#endif

    DwellStats r = dwellOnChannel(chList[i], dwellMs, useTickle);
    if (r.totalEdges > bestEdges) {
      bestEdges = r.totalEdges;
      bestCh = r.ch;
    }

    char line[240];
    snprintf(line, sizeof(line), "ch=0x%02X edges=%u bursts=%u %s",
             r.ch, r.totalEdges, r.burstCount,
             r.burstLog.length() ? r.burstLog.c_str() : "(silent)");
    pendingLines.push_back(String(line));
  }

  char sum[100];
  snprintf(sum, sizeof(sum), "bench_done winner=0x%02X (%u edges in %lums, tickle=%d)",
           bestCh, bestEdges, (unsigned long)dwellMs, useTickle);
  pendingSummary = String(sum);
  lastSummary = pendingSummary;
}

static void executePristineSweep(const String &spec) {
  uint16_t listenMs = 700;
  bool useTickle = (spec.indexOf("tickle") >= 0);
  int p = spec.indexOf(':');
  if (p > 0) {
    uint32_t v = strtoul(spec.substring(p + 1).c_str(), nullptr, 10);
    if (v >= 200 && v <= 10000) listenMs = (uint16_t)v;
  }

  pendingLines.clear();
  pendingTopic = "IntexSpa/chsearch/pass_nonzero";

  uint8_t bestCh = 0;
  uint16_t bestCnt = 0;
  String nz = "";

  for (uint8_t ch = 0; ch < NUM_CHANNELS; ch++) {
    DwellStats st = dwellOnChannel(ch, listenMs, useTickle);
    if (st.totalEdges > bestCnt) {
      bestCnt = st.totalEdges;
      bestCh = ch;
    }
    if (st.totalEdges > 0) {
      char b[24];
      snprintf(b, sizeof(b), "%02X:%u(%ub) ", ch, st.totalEdges, st.burstCount);
      nz += b;
      if (nz.length() > 180) {
        pendingLines.push_back(nz);
        nz = "";
      }
    }
#ifdef USE_TTGO_DISPLAY
    if ((ch & 0x07) == 0 || st.totalEdges > 0) {
      tft.fillScreen(TFT_BLACK);
      tft.fillRect(0, 0, 240, 24, TFT_NAVY);
      tft.setTextColor(TFT_WHITE, TFT_NAVY);
      tft.setTextSize(2);
      tft.setCursor(4, 4);
      tft.printf("SWEEP 0x%02X/7F", ch);
      tft.setTextColor(TFT_GREEN, TFT_BLACK);
      tft.setCursor(4, 34);
      tft.printf("Best: 0x%02X (%u)\nNow:  0x%02X (%u)", bestCh, bestCnt, ch, st.totalEdges);
    }
#endif
  }
  pendingLines.push_back(nz.length() ? nz : String("(all zero)"));

  char sum[96];
  snprintf(sum, sizeof(sum), "sweep_done winner=0x%02X (%u edges, %ums/ch, tickle=%d)",
           bestCh, bestCnt, listenMs, useTickle);
  pendingSummary = String(sum);
  lastSummary = pendingSummary;
}

enum ProbeKind : uint8_t {
  PROBE_PASSIVE_GATED = 0,
  PROBE_ACTIVE_COMBO_2021 = 1,
  PROBE_PASSIVE_FIXED = 2,
  PROBE_ACTIVE_COMBO_LEGACY = 3
};

struct NidStrategy {
  const char *name;
  int8_t      chOffset;
  uint8_t     baudCode;   // 0x04 = 9600, 0x05 = 19200
  ProbeKind   probeKind;
  uint16_t    listenMs;
};

static const NidStrategy STRATEGIES[] = {
  {"passive_gated_9600_ch",    0, 0x04, PROBE_PASSIVE_GATED,       2400},
  {"active_combo2021_9600_ch", 0, 0x04, PROBE_ACTIVE_COMBO_2021,    115},
  {"passive_gated_19200_ch",   0, 0x05, PROBE_PASSIVE_GATED,       2400},
  {"passive_2400ms_9600_ch-1",-1, 0x04, PROBE_PASSIVE_FIXED,       2400},
  {"passive_2400ms_9600_ch+1",+1, 0x04, PROBE_PASSIVE_FIXED,       2400},
  {"active_legacy_9600_ch",    0, 0x04, PROBE_ACTIVE_COMBO_LEGACY,  115}
};
static const uint8_t NUM_STRATEGIES = sizeof(STRATEGIES) / sizeof(STRATEGIES[0]);

static uint8_t effectiveChannel(uint8_t baseCh, const NidStrategy &st) {
  int c = (int)baseCh + (int)st.chOffset;
  if (c < 0) c = 0;
  if (c > 0x7F) c = 0x7F;
  return (uint8_t)c;
}

static void sendPumpPoll(uint8_t firstByte, uint8_t loadingByte) {
  uint8_t pkt[8] = {firstByte, 0x00, 0x00, loadingByte, 0x00, 0x00, 0x00, 0x00};
  uint16_t crc = calcCrcXmodem(pkt, 6);
  pkt[6] = (uint8_t)(crc >> 8);
  pkt[7] = (uint8_t)(crc & 0xFF);
  mySerial.write(pkt, sizeof(pkt));
  mySerial.flush();
}

static const uint8_t POLL_2021_STATIC[8] = {0x01, 0x02, 0x55, 0xAA, 0x03, 0x0E, 0xAA, 0xBA};
static const uint8_t POLL_2021_SHORT[7]  = {0x01, 0x02, 0x55, 0xAA, 0x02, 0x0C, 0x0D};

static void sendPoll2021Static() {
  mySerial.write(POLL_2021_STATIC, sizeof(POLL_2021_STATIC));
  mySerial.flush();
}

static void sendPoll2021Dynamic(uint16_t netId) {
  uint8_t hi = (uint8_t)(netId >> 8);
  // Checksum from Issue #62: (0x55 + 0xAA + 0x03 + 0x0E + hi) & 0xFF == (0x10 + hi) & 0xFF
  uint8_t pkt[8] = {0x01, 0x02, 0x55, 0xAA, 0x03, 0x0E, hi, (uint8_t)((0x10 + hi) & 0xFF)};
  mySerial.write(pkt, sizeof(pkt));
  mySerial.flush();
}

// Clean RX collector: NO `client.loop()` inside active/passive radio windows!
static size_t collectRxClean(uint8_t *rxBuf, size_t curLen, size_t maxLen, uint32_t waitMs) {
  uint32_t dl = millis() + waitMs;
  uint32_t nextYield = millis() + 25;
  while ((int32_t)(millis() - dl) < 0 && curLen < maxLen) {
    if (mySerial.available()) {
      rxBuf[curLen++] = (uint8_t)mySerial.read();
      uint32_t ext = millis() + 85;
      if ((int32_t)(ext - dl) > 0 && curLen < 96) dl = ext;
    }
    uint32_t now = millis();
    if ((int32_t)(now - nextYield) >= 0) {
      yield();
      nextYield = now + 25;
    }
    delayMicroseconds(100);
  }
  return curLen;
}

static size_t probePassiveFixedWindow(uint8_t *rxBuf, size_t maxLen, uint32_t waitMs, bool trackResume) {
  uint32_t start = millis();
  uint32_t dl = start + waitMs;
  uint32_t nextYield = start + 25;
  int lastPin = digitalRead(LED_SENSE_PIN);
  uint16_t edges = 0;
  size_t curLen = 0;

  while ((int32_t)(millis() - dl) < 0 && curLen < maxLen) {
    while (mySerial.available() && curLen < maxLen) {
      rxBuf[curLen++] = (uint8_t)mySerial.read();
      uint32_t ext = millis() + 90;
      if ((int32_t)(ext - dl) > 0 && curLen < 96) dl = ext;
    }
    int pin = digitalRead(LED_SENSE_PIN);
    if (pin != lastPin) {
      lastPin = pin;
      edges++;
    }
    uint32_t now = millis();
    if ((int32_t)(now - nextYield) >= 0) {
      yield();
      nextYield = now + 25;
    }
    delayMicroseconds(100);
  }

  if (trackResume && quietChannelClean && !ledGateActive) {
    if (edges >= 2 && edges <= 48) {
      rfResumeStreak++;
      if (rfResumeStreak >= 3) {
        ledGateActive = true;
        rfSilentStreak = 0;
        rfResumeStreak = 0;
        logMqtt("GPIO32 bursts resumed for 3 consecutive windows -> re-enabling fast carrier-gated mode");
      }
    } else {
      rfResumeStreak = 0;
    }
  }
  return curLen;
}

static size_t probePassiveCarrierGated(uint8_t ch, uint16_t netId, uint8_t *rxBuf, size_t maxLen, bool *holdIdOut) {
  if (holdIdOut) *holdIdOut = false;

  if (!ledGateActive) {
    return probePassiveFixedWindow(rxBuf, maxLen, 2400, true);
  }

  uint32_t start = millis();
  const uint32_t maxWaitMs = 4800; // >2x the 2.11s spa cadence
  uint32_t settleGuardUntil = start + 15; // ignore bursts already in flight when DO_SET rose
  uint32_t nextYield = start + 25;
  uint32_t rxTailDl = 0;
  uint32_t firstEdgeMs = 0;
  uint32_t lastEdgeMs = 0;
  uint16_t cleanEdges = 0;
  int lastPin = digitalRead(LED_SENSE_PIN);
  size_t curLen = 0;

  while (curLen < maxLen) {
    uint32_t now = millis();

    while (mySerial.available() && curLen < maxLen) {
      rxBuf[curLen++] = (uint8_t)mySerial.read();
      rxTailDl = millis() + 90;
    }
    if (curLen > 0) {
      if ((int32_t)(millis() - rxTailDl) >= 0 || curLen >= 96) {
        rfSilentStreak = 0;
        return curLen;
      }
    }

    int pin = digitalRead(LED_SENSE_PIN);
    if (pin != lastPin) {
      lastPin = pin;
      if ((int32_t)(now - settleGuardUntil) < 0) {
        // Packet started before LC12s RX finished settling; let this burst finish and catch the next one
        settleGuardUntil = now + 95;
        cleanEdges = 0;
      } else {
        if (cleanEdges == 0) firstEdgeMs = now;
        cleanEdges++;
        lastEdgeMs = now;
      }
    }

    if (curLen == 0 && cleanEdges >= 2) {
      bool burstQuietDone = ((now - lastEdgeMs) >= 100 && (now - firstEdgeMs) >= 130);
      bool burstCapDone   = ((now - firstEdgeMs) >= 450);
      if (burstQuietDone || burstCapDone) {
        while (mySerial.available() && curLen < maxLen) {
          rxBuf[curLen++] = (uint8_t)mySerial.read();
        }
        if (curLen > 0) {
          curLen = collectRxClean(rxBuf, curLen, maxLen, 90);
        }
        gatedBurstCount++;
        rfSilentStreak = 0;
        return curLen;
      }
    }

    if (curLen == 0 && (now - start) >= maxWaitMs) {
      rfSilentCount++;
      rfSilentStreak++;
      if (rfSilentStreak < 6) {
        if (holdIdOut) *holdIdOut = true;
        if (rfSilentStreak == 2) {
          char wmsg[130];
          snprintf(wmsg, sizeof(wmsg),
                   "GPIO32 saw 0 bursts in 9.6s on ch=0x%02X -> holding id=0x%04X (check spa/tablet)",
                   ch, netId);
          logMqtt(String(wmsg));
        }
      } else {
        ledGateActive = false;
        rfResumeStreak = 0;
        if (holdIdOut) *holdIdOut = true; // re-test this ID immediately using 2400ms fixed dwell
        char fmsg[160];
        snprintf(fmsg, sizeof(fmsg),
                 "WARNING: GPIO32 saw 0 bursts for ~29s on ch=0x%02X at id=0x%04X -> fallback to fixed 2400ms dwell",
                 ch, netId);
        logMqtt(String(fmsg));
      }
      return 0;
    }

    if ((int32_t)(now - nextYield) >= 0) {
      yield();
      nextYield = now + 25;
    }
    delayMicroseconds(80);
  }
  return curLen;
}

static size_t probeNetIdStrat(uint8_t baseCh, const NidStrategy &st, uint16_t netId,
                              uint8_t *rxBuf, size_t maxLen, bool *ackOk, bool *holdIdOut) {
  if (holdIdOut) *holdIdOut = false;
  uint8_t ch = effectiveChannel(baseCh, st);
  bool ok = configureLc12Baud(ch, netId, 0x00, st.baudCode);
  if (ackOk) *ackOk = ok;

  if (st.probeKind == PROBE_PASSIVE_GATED && st.chOffset == 0) {
    return probePassiveCarrierGated(ch, netId, rxBuf, maxLen, holdIdOut);
  }

  if (st.probeKind == PROBE_PASSIVE_FIXED || st.probeKind == PROBE_PASSIVE_GATED) {
    return probePassiveFixedWindow(rxBuf, maxLen, st.listenMs, false);
  }

  if (st.probeKind == PROBE_ACTIVE_COMBO_2021) {
    sendPoll2021Dynamic(netId);
    size_t n = collectRxClean(rxBuf, 0, maxLen, st.listenMs);
    if (n > 0) return n;

    if ((uint8_t)(netId >> 8) != 0xAA) {
      sendPoll2021Static();
      n = collectRxClean(rxBuf, 0, maxLen, st.listenMs);
      if (n > 0) return n;
    }

    mySerial.write(POLL_2021_SHORT, sizeof(POLL_2021_SHORT));
    mySerial.flush();
    return collectRxClean(rxBuf, 0, maxLen, st.listenMs);
  }

  if (st.probeKind == PROBE_ACTIVE_COMBO_LEGACY) {
    sendPumpPoll(ch, 0x80);
    size_t n = collectRxClean(rxBuf, 0, maxLen, st.listenMs);
    if (n > 0) return n;

    sendPumpPoll((uint8_t)(ch + 0x7F), 0x80);
    return collectRxClean(rxBuf, 0, maxLen, st.listenMs);
  }

  return 0;
}

static size_t confirmWindowOnId(uint8_t ch, uint8_t baudCode, uint16_t netId, ProbeKind kind,
                                uint8_t *rxBuf, size_t maxLen) {
  configureLc12Baud(ch, netId, 0x00, baudCode);
  if (kind == PROBE_ACTIVE_COMBO_2021) {
    sendPoll2021Dynamic(netId);
    size_t n = collectRxClean(rxBuf, 0, maxLen, 140);
    if (n > 0) return n;
    sendPoll2021Static();
    n = collectRxClean(rxBuf, 0, maxLen, 140);
    if (n > 0) return n;
  } else if (kind == PROBE_ACTIVE_COMBO_LEGACY) {
    sendPumpPoll(ch, 0x80);
    size_t n = collectRxClean(rxBuf, 0, maxLen, 140);
    if (n > 0) return n;
    sendPumpPoll((uint8_t)(ch + 0x7F), 0x80);
    n = collectRxClean(rxBuf, 0, maxLen, 140);
    if (n > 0) return n;
  }
  // Always listen passively for a full 2600 ms cycle (> 2.11s spa cadence)
  return collectRxClean(rxBuf, 0, maxLen, 2600);
}

static bool parseHexU16(const String &raw, uint16_t &out) {
  String s = raw;
  s.trim();
  if (s.length() == 0) return false;
  char *end = nullptr;
  unsigned long val = strtoul(s.c_str(), &end, 16);
  if (end == s.c_str() || *end != '\0' || val > 0xFFFFUL) return false;
  out = (uint16_t)val;
  return true;
}

static void runSniffCmd(const String &cmd) {
  // Format: sniff:<ch_hex>:<netid_hex>:<ms>[:poll]
  int p1 = cmd.indexOf(':');
  int p2 = cmd.indexOf(':', p1 + 1);
  int p3 = cmd.indexOf(':', p2 + 1);
  if (p1 < 0 || p2 < 0) return;
  uint16_t chVal = 0, nidVal = 0;
  if (!parseHexU16(cmd.substring(p1 + 1, p2), chVal) || chVal > 0x7F ||
      !parseHexU16(p3 > 0 ? cmd.substring(p2 + 1, p3) : cmd.substring(p2 + 1), nidVal)) {
    logMqtt(String("sniff rejected invalid hex: ") + cmd);
    return;
  }
  uint8_t ch = (uint8_t)chVal;
  uint16_t nid = nidVal;
  uint32_t ms = 5000;
  bool doPoll = false;
  if (p3 > 0) {
    int p4 = cmd.indexOf(':', p3 + 1);
    ms = (uint32_t)strtoul((p4 > 0 ? cmd.substring(p3 + 1, p4) : cmd.substring(p3 + 1)).c_str(), nullptr, 10);
    if (p4 > 0) doPoll = (cmd.substring(p4 + 1).indexOf("poll") >= 0);
  }
  if (ms < 500) ms = 500;
  if (ms > 15000) ms = 15000;

  bool ack = configureLc12(ch, nid, 0x00);

  uint8_t rx[128];
  size_t len = 0;
  uint32_t start = millis();
  uint32_t nextPoll = start + 400;
  int lastPin = digitalRead(LED_SENSE_PIN);
  uint16_t edges = 0;

  while ((uint32_t)(millis() - start) < ms && len < sizeof(rx)) {
    if (mySerial.available()) {
      rx[len++] = (uint8_t)mySerial.read();
    }
    int pin = digitalRead(LED_SENSE_PIN);
    if (pin != lastPin) {
      lastPin = pin;
      edges++;
    }
    if (doPoll && (int32_t)(millis() - nextPoll) >= 0) {
      sendPoll2021Dynamic(nid);
      nextPoll = millis() + 1000;
    }
    yield();
  }
  if (client.isConnected()) {
    char msg[260];
    snprintf(msg, sizeof(msg), "ch=0x%02X nid=0x%04X ack=%d ms=%lu edges=%u len=%u hex=%s",
             ch, nid, ack, (unsigned long)ms, edges, (unsigned)len,
             len ? toHexStr(rx, len).c_str() : "(empty)");
    client.publish("IntexSpa/nidsearch/sniff", msg);
  }
}

static bool hasValidSpaCrc(const uint8_t *buf, size_t len, String *outTag) {
  // 1. 2021+ Wi-Fi Intex PureSpa frame with Issue #62 length + checksum:
  //    01 02 55 AA <L> <L-1 payload bytes> <chk>, where chk == sum(buf[off+2 .. off+3+L]) & 0xFF
  if (len >= 6) {
    for (size_t off = 0; off + 5 <= len; off++) {
      if (buf[off] == 0x01 && buf[off + 1] == 0x02 &&
          buf[off + 2] == 0x55 && buf[off + 3] == 0xAA) {
        uint8_t L = buf[off + 4];
        if (L >= 2 && L <= 32 && off + 5 + L <= len) {
          uint8_t sum = 0;
          for (size_t k = off + 2; k < off + 4 + L; k++) sum += buf[k];
          if (sum == buf[off + 4 + L]) {
            if (outTag) *outTag = "wifi2021_chk_ok";
            return true;
          }
        }
        if (outTag) *outTag = "wifi2021_hdr_ok";
        return true;
      }
    }
  }
  // 2. Legacy 17-byte pump status frame (CRC16-XMODEM)
  if (len >= 17) {
    for (size_t off = 0; off + 17 <= len; off++) {
      uint16_t crc = calcCrcXmodem(buf + off, 15);
      uint16_t rx  = ((uint16_t)buf[off + 15] << 8) | buf[off + 16];
      if (crc == rx && (buf[off] != 0x00 || buf[off + 4] != 0x00)) {
        if (outTag) *outTag = "pump17_crc_ok";
        return true;
      }
    }
  }
  // 3. Legacy 8-byte controller poll/cmd frame (CRC16-XMODEM)
  if (len >= 8) {
    for (size_t off = 0; off + 8 <= len; off++) {
      uint16_t crc = calcCrcXmodem(buf + off, 6);
      uint16_t rx  = ((uint16_t)buf[off + 6] << 8) | buf[off + 7];
      if (crc == rx && buf[off] != 0x00) {
        if (outTag) *outTag = "ctrl8_crc_ok";
        return true;
      }
    }
  }
  return false;
}

static void drawIdleScreen() {
#ifdef USE_TTGO_DISPLAY
  if (nidFound) return;
  tft.fillScreen(TFT_BLACK);
  tft.fillRect(0, 0, 240, 24, TFT_PURPLE);
  tft.setTextColor(TFT_WHITE, TFT_PURPLE);
  tft.setTextSize(2);
  tft.setCursor(4, 4);
  tft.print("SPA DISC 2021");

  tft.setTextColor(client.isConnected() ? TFT_GREEN : TFT_YELLOW, TFT_BLACK);
  tft.setCursor(4, 30);
  tft.printf("IP:%s\n", WiFi.localIP().toString().c_str());
  tft.printf("MQTT:%s WCh:%d\n", client.isConnected() ? "OK" : "..", WiFi.channel());

  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setTextSize(1);
  tft.setCursor(4, 78);
  tft.printf("Ver:%s ACK:%lu/%lu\n",
             lc12Version.c_str(), (unsigned long)ackOkCount, (unsigned long)ackErrCount);
  tft.setCursor(4, 94);
  tft.print(lastSummary.substring(0, 38));
  tft.setCursor(4, 114);
  tft.print("Topic: IntexSpa/chsearch/cmd");
#endif
}

static void stepNidScan() {
  if (nidFound) {
    currentMode = MODE_IDLE;
    prefs.putBool("nid_run", false);
    return;
  }

  const NidStrategy &st = STRATEGIES[nidPass % NUM_STRATEGIES];
  uint8_t effCh = effectiveChannel(nidChannel, st);

  // Calibrate GPIO32 LED carrier signal once after boot / strategy entry on base channel
  if (!ledCheckDone && st.probeKind == PROBE_PASSIVE_GATED && st.chOffset == 0) {
    runLedHealthCheck(effCh);
    nidStartMs = millis();
    nidIdsProbed = 0;
  }

  if (nidCurrentId >= 0x10000UL) {
    char msg[170];
    snprintf(msg, sizeof(msg),
             "pass=%u (%s ch=0x%02X) finished 0x0000..0xFFFF: 0 locks (cand=%u bursts=%lu ack_ok=%lu ack_err=%lu)",
             nidPass, st.name, effCh, nidCandidates,
             (unsigned long)gatedBurstCount,
             (unsigned long)ackOkCount, (unsigned long)ackErrCount);
    if (client.isConnected()) {
      client.publish("IntexSpa/nidsearch/sweep_done", msg, true);
    }
    logMqtt(String(msg));

    // Endless marathon: advance to next strategy and reset per-pass counters
    nidPass = (nidPass + 1) % NUM_STRATEGIES;
    if (nidPass == 0) {
      nidLoopCount++;
      prefs.putULong("nid_loop", nidLoopCount);
    }
    nidCurrentId  = 0;
    nidCandidates = 0;
    nidStartMs    = millis();
    nidIdsProbed  = 0;
    prefs.putUChar("nid_pass", nidPass);
    prefs.putULong("next_id", 0);

    const NidStrategy &nxt = STRATEGIES[nidPass];
    if (nxt.probeKind == PROBE_PASSIVE_GATED && nxt.chOffset == 0) {
      runLedHealthCheck(effectiveChannel(nidChannel, nxt));
      nidStartMs = millis();
    }

    char nmsg[140];
    snprintf(nmsg, sizeof(nmsg), "advancing -> loop=%lu pass=%u (%s ch=0x%02X baud=%u gate=%d)",
             (unsigned long)nidLoopCount, nidPass, nxt.name,
             effectiveChannel(nidChannel, nxt),
             nxt.baudCode == 0x05 ? 19200 : 9600, (int)ledGateActive);
    logMqtt(String(nmsg));
    if (client.isConnected()) {
      client.publish("IntexSpa/nidsearch/strategy", nxt.name, true);
    }
    return;
  }

  digitalWrite(TICKLE_PIN, nidCurrentId & 1);

  uint16_t id = (uint16_t)nidCurrentId;
  uint8_t rxBuf[128];
  bool ackOk = false;
  bool holdId = false;
  size_t rxLen = probeNetIdStrat(nidChannel, st, id, rxBuf, sizeof(rxBuf), &ackOk, &holdId);

  if (rxLen > 0) {
    nidCandidates++;
    String hex1 = toHexStr(rxBuf, rxLen);
    String crcTag = "";
    bool crcMatch = hasValidSpaCrc(rxBuf, rxLen, &crcTag);

    char cmsg[240];
    snprintf(cmsg, sizeof(cmsg), "pass=%u(%s) ch=0x%02X id=0x%04X len=%u crc=%s hex=%s",
             nidPass, st.name, effCh, id, (unsigned)rxLen,
             crcMatch ? crcTag.c_str() : "no", hex1.c_str());
    if (client.isConnected()) {
      client.publish("IntexSpa/nidsearch/candidate", cmsg);
      client.loop();
    }
    logMqtt(String("CANDIDATE ") + cmsg);

    // Any >=1-byte hit triggers full 2600ms re-listen + differential control check on (id ^ 0x5555)
    uint8_t reBuf[128];
    size_t reLen = confirmWindowOnId(effCh, st.baudCode, id, st.probeKind, reBuf, sizeof(reBuf));
    if (reLen == 0) {
      reLen = confirmWindowOnId(effCh, st.baudCode, id, st.probeKind, reBuf, sizeof(reBuf));
    }
    uint8_t ctrlBuf[64];
    size_t ctrlLen = confirmWindowOnId(effCh, st.baudCode, id ^ 0x5555, st.probeKind, ctrlBuf, sizeof(ctrlBuf));

    String bestHex = hex1;
    if (reLen > 0) {
      String reTag = "";
      if (hasValidSpaCrc(reBuf, reLen, &reTag)) {
        crcMatch = true;
        crcTag = reTag;
      }
      if (reLen >= rxLen) {
        bestHex = toHexStr(reBuf, reLen);
      }
    }

    char vmsg[180];
    snprintf(vmsg, sizeof(vmsg),
             "VERIFY id=0x%04X reLen=%u ctrlLen=%u crc=%s",
             id, (unsigned)reLen, (unsigned)ctrlLen, crcMatch ? crcTag.c_str() : "diff");
    logMqtt(String(vmsg));

    bool confirmed = (reLen > 0 && ctrlLen == 0);
    if (confirmed && !crcMatch) {
      crcTag = "diff_repeat_ok";
    }

    if (confirmed) {
      nidFound    = true;
      nidFoundCh  = effCh;
      nidFoundId  = id;
      nidFoundHex = bestHex;
      nidFoundRsn = String(st.name) + "/" + crcTag;

      prefs.putBool("nid_run", false);
      prefs.putBool("found", true);
      prefs.putUChar("found_ch", nidFoundCh);
      prefs.putUShort("found_id", nidFoundId);
      prefs.putString("found_hex", nidFoundHex);
      prefs.putString("found_rsn", nidFoundRsn);

      char msg[120];
      snprintf(msg, sizeof(msg), "ch=0x%02X nid=0x%04X (%s)",
               nidFoundCh, nidFoundId, nidFoundRsn.c_str());
      lastSummary = String("FOUND ") + msg;

      if (client.isConnected()) {
        client.publish("IntexSpa/nidsearch/found", msg, true);
        client.publish("IntexSpa/nidsearch/found_hex", nidFoundHex, true);
        client.publish("IntexSpa/chsearch/mode", "found_nid", true);
      }
      logMqtt(String("FOUND! ") + msg + " hex=" + nidFoundHex);

#ifdef USE_TTGO_DISPLAY
      tft.fillScreen(TFT_DARKGREEN);
      tft.setTextColor(TFT_WHITE, TFT_DARKGREEN);
      tft.setTextSize(3);
      tft.setCursor(4, 4);
      tft.println("FOUND NID!");
      tft.setTextSize(2);
      tft.printf("Ch:  0x%02X\nNID: 0x%04X\n", nidFoundCh, nidFoundId);
      tft.setTextSize(1);
      tft.printf("%s\n%s", nidFoundRsn.c_str(), nidFoundHex.substring(0, 34).c_str());
#endif

      currentMode = MODE_IDLE;
      return;
    }
  }

  if (!holdId) {
    nidCurrentId++;
    nidIdsProbed++;
    if ((nidCurrentId & 0x3F) == 0) {
      prefs.putULong("next_id", nidCurrentId);
    }
  }

#ifdef USE_TTGO_DISPLAY
  if ((nidCurrentId & 0x07) == 0 || st.probeKind != PROBE_ACTIVE_COMBO_2021) {
    uint32_t elapsed = (millis() - nidStartMs) / 1000;
    tft.fillScreen(TFT_BLACK);
    uint16_t barCol = !ackOk ? TFT_MAROON : (ledGateActive ? TFT_DARKGREEN : TFT_NAVY);
    tft.fillRect(0, 0, 240, 24, barCol);
    tft.setTextColor(TFT_WHITE, barCol);
    tft.setTextSize(2);
    tft.setCursor(4, 4);
    tft.printf("P%u 0x%02X %s", nidPass, effCh, ledGateActive ? "GATE" : "FIX");
    tft.setTextColor(TFT_CYAN, TFT_BLACK);
    tft.setTextSize(3);
    tft.setCursor(4, 32);
    tft.printf("0x%04X", (unsigned)(nidCurrentId & 0xFFFF));
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.setTextSize(2);
    tft.setCursor(132, 38);
    tft.printf("%4.1f%%", (nidCurrentId * 100.0f) / 65536.0f);
    tft.setTextSize(1);
    tft.setCursor(4, 68);
    tft.printf("%s B:%lu\n", st.name, (unsigned long)gatedBurstCount);
    tft.setTextSize(2);
    tft.setCursor(4, 84);
    tft.printf("t:%02lu:%02lu:%02lu C:%u",
               (unsigned long)(elapsed / 3600),
               (unsigned long)((elapsed % 3600) / 60),
               (unsigned long)(elapsed % 60),
               nidCandidates);
  }
#endif

  if (client.isConnected() && (millis() - lastMqttMs >= 10000)) {
    lastMqttMs = millis();
    uint32_t elapsedMs = millis() - nidStartMs;
    uint32_t avgMs = (nidIdsProbed > 0) ? (elapsedMs / nidIdsProbed) : 0;
    char pbuf[220];
    snprintf(pbuf, sizeof(pbuf),
             "p=%u(%s) ch=0x%02X id=0x%04X (%.2f%%) avg=%lums gate=%d bursts=%lu silent=%lu ack=%lu/%lu cand=%u wch=%d rssi=%d",
             nidPass, st.name, effCh, (unsigned)(nidCurrentId & 0xFFFF),
             (nidCurrentId * 100.0f) / 65536.0f,
             (unsigned long)avgMs,
             (int)ledGateActive,
             (unsigned long)gatedBurstCount,
             (unsigned long)rfSilentCount,
             (unsigned long)ackOkCount, (unsigned long)ackErrCount,
             nidCandidates, WiFi.channel(), WiFi.RSSI());
    client.publish("IntexSpa/nidsearch/progress", pbuf);
    if (ackErrCount > 0) {
      client.publish("IntexSpa/nidsearch/last_ack_diag", lastAckDiag);
    }
  }
}

static void publishMonFrame(const uint8_t *buf, size_t len) {
  if (len == 0) return;
  uint32_t now = millis();
  uint32_t dt = (monLastPubMs > 0) ? (now - monLastPubMs) : 0;
  monLastPubMs = now;
  monFrameCount++;

  String hex = toHexStr(buf, len);
  if (monOnlyChanges && (hex == monLastFrameA || hex == monLastFrameB)) {
    return;
  }
  monLastFrameB = monLastFrameA;
  monLastFrameA = hex;

  String tag = "";
  bool ok = hasValidSpaCrc(buf, len, &tag);
  char msg[280];
  snprintf(msg, sizeof(msg), "+%lums [%u] %s%s%s",
           (unsigned long)dt, (unsigned)len, hex.c_str(),
           ok ? " (" : "", ok ? (tag + ")").c_str() : "");
  if (client.isConnected()) {
    client.publish("IntexSpa/spa/rx", msg);
  }
  Serial.println(msg);

#ifdef USE_TTGO_DISPLAY
  tft.fillScreen(TFT_BLACK);
  tft.fillRect(0, 0, 240, 24, ok ? TFT_DARKGREEN : TFT_NAVY);
  tft.setTextColor(TFT_WHITE, ok ? TFT_DARKGREEN : TFT_NAVY);
  tft.setTextSize(2);
  tft.setCursor(4, 4);
  tft.printf("MON 0x%02X:%04X", monChannel, monNetId);
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.setTextSize(1);
  tft.setCursor(4, 32);
  tft.printf("#%lu +%lums len=%u %s\n", (unsigned long)monFrameCount, (unsigned long)dt, (unsigned)len, ok ? tag.c_str() : "raw");
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setCursor(4, 52);
  tft.println(hex.substring(0, 38));
  if (hex.length() > 38) {
    tft.setCursor(4, 68);
    tft.println(hex.substring(38, 76));
  }
#endif
}

static void stepMonitor() {
  while (mySerial.available()) {
    uint8_t b = (uint8_t)mySerial.read();
    monLastByteMs = millis();
    if (monLen < sizeof(monBuf)) {
      monBuf[monLen++] = b;
    }
    // Split immediately if a complete `01 02 55 AA <L> ...` frame (5 + L bytes) is at buffer start
    if (monLen >= 6 && monBuf[0] == 0x01 && monBuf[1] == 0x02 &&
        monBuf[2] == 0x55 && monBuf[3] == 0xAA) {
      uint8_t L = monBuf[4];
      if (L >= 2 && L <= 32 && monLen >= (size_t)(5 + L)) {
        publishMonFrame(monBuf, 5 + L);
        size_t rem = monLen - (5 + L);
        if (rem > 0) memmove(monBuf, monBuf + 5 + L, rem);
        monLen = rem;
      }
    } else if (monLen >= 4 &&
               monBuf[monLen - 4] == 0x01 && monBuf[monLen - 3] == 0x02 &&
               monBuf[monLen - 2] == 0x55 && monBuf[monLen - 1] == 0xAA &&
               monLen > 4) {
      // Flush any partial prefix before a new `01 02 55 AA` header
      publishMonFrame(monBuf, monLen - 4);
      monBuf[0] = 0x01; monBuf[1] = 0x02; monBuf[2] = 0x55; monBuf[3] = 0xAA;
      monLen = 4;
    } else if (monLen >= 64) {
      publishMonFrame(monBuf, monLen);
      monLen = 0;
    }
  }
  if (monLen > 0 && (millis() - monLastByteMs) >= 25) {
    publishMonFrame(monBuf, monLen);
    monLen = 0;
  }
}

static void startMonitor(uint8_t ch, uint16_t nid) {
  monChannel = ch & 0x7F;
  monNetId = nid;
  monLen = 0;
  monLastPubMs = 0;
  monFrameCount = 0;
  monLastFrameA = "";
  monLastFrameB = "";
  bool ok = configureLc12(monChannel, monNetId, 0x00);
  currentMode = MODE_MONITOR;
  prefs.putBool("nid_run", false);
  prefs.putBool("mon_run", true);
  prefs.putUChar("mon_ch", monChannel);
  prefs.putUShort("mon_nid", monNetId);
  char b[100];
  snprintf(b, sizeof(b), "monitor ch=0x%02X nid=0x%04X ack=%d", monChannel, monNetId, ok);
  lastSummary = String(b);
  logMqtt(String(b));
  if (client.isConnected()) {
    client.publish("IntexSpa/chsearch/mode", b, true);
  }
}

static void handleTxCmd(const String &hexArg) {
  uint8_t tx[64];
  size_t n = 0;
  int hi = -1;
  for (size_t i = 0; i < hexArg.length() && n < sizeof(tx); i++) {
    char c = hexArg[i];
    int v = -1;
    if (c >= '0' && c <= '9') v = c - '0';
    else if (c >= 'a' && c <= 'f') v = 10 + (c - 'a');
    else if (c >= 'A' && c <= 'F') v = 10 + (c - 'A');
    if (v >= 0) {
      if (hi < 0) hi = v;
      else {
        tx[n++] = (uint8_t)((hi << 4) | v);
        hi = -1;
      }
    }
  }
  if (n == 0) return;
  mySerial.write(tx, n);
  mySerial.flush();
  if (client.isConnected()) {
    client.publish("IntexSpa/spa/tx", String("[") + n + "] " + toHexStr(tx, n));
  }
}

static void handleCommand(const String &raw) {
  String cmd = raw;
  cmd.trim();
  if (cmd.length() == 0) return;

  if (client.isConnected()) {
    client.publish("IntexSpa/chsearch/last_cmd", cmd);
  }

  if (cmd.startsWith("stop")) {
    currentMode = MODE_IDLE;
    prefs.putBool("nid_run", false);
    prefs.putBool("mon_run", false);
    lastSummary = "stopped -> idle";
    if (client.isConnected()) client.publish("IntexSpa/chsearch/mode", "idle_ready", true);
    drawIdleScreen();
    return;
  }

  if (cmd.startsWith("monitor")) {
    uint8_t ch = monChannel;
    uint16_t nid = monNetId;
    int p1 = cmd.indexOf(':');
    if (p1 > 0) {
      int p2 = cmd.indexOf(':', p1 + 1);
      uint16_t chVal = 0;
      if (!parseHexU16(p2 > 0 ? cmd.substring(p1 + 1, p2) : cmd.substring(p1 + 1), chVal) || chVal > 0x7F) {
        logMqtt(String("monitor rejected invalid ch hex: ") + cmd);
        return;
      }
      ch = (uint8_t)chVal;
      if (p2 > 0) {
        uint16_t nidVal = 0;
        if (!parseHexU16(cmd.substring(p2 + 1), nidVal)) {
          logMqtt(String("monitor rejected invalid nid hex: ") + cmd);
          return;
        }
        nid = nidVal;
      }
    }
    startMonitor(ch, nid);
    return;
  }

  if (cmd.startsWith("monchange:")) {
    monOnlyChanges = (cmd.substring(10).toInt() != 0);
    logMqtt(String("monOnlyChanges=") + (monOnlyChanges ? "1" : "0"));
    return;
  }

  if (cmd.startsWith("tx:")) {
    handleTxCmd(cmd.substring(3));
    return;
  }

  if (cmd.startsWith("ledcheck")) {
    uint8_t ch = nidChannel;
    int p1 = cmd.indexOf(':');
    if (p1 > 0) {
      uint16_t chVal = 0;
      if (!parseHexU16(cmd.substring(p1 + 1), chVal) || chVal > 0x7F) {
        logMqtt(String("ledcheck rejected invalid ch hex: ") + cmd);
        return;
      }
      ch = (uint8_t)chVal;
    }
    runLedHealthCheck(ch);
    if (currentMode == MODE_IDLE) drawIdleScreen();
    return;
  }

  if (cmd.startsWith("bench") || cmd.startsWith("sweep")) {
    prefs.putString("boot_job", cmd);
    if (client.isConnected()) {
      client.publish("IntexSpa/chsearch/bench_status", String("rebooting into WIFI_OFF for ") + cmd);
      client.publish("IntexSpa/chsearch/mode", "rf_busy_wifi_off", true);
      for (int i = 0; i < 10; i++) {
        client.loop();
        delay(20);
      }
    }
    delay(100);
    ESP.restart();
    return;
  }

  if (cmd.startsWith("sniff:")) {
    currentMode = MODE_IDLE;
    prefs.putBool("nid_run", false);
    prefs.putBool("mon_run", false);
    runSniffCmd(cmd);
    return;
  }

  if (cmd.startsWith("nid:")) {
    int p1 = cmd.indexOf(':');
    int p2 = cmd.indexOf(':', p1 + 1);
    int p3 = (p2 > 0) ? cmd.indexOf(':', p2 + 1) : -1;
    String chStr = (p2 > 0) ? cmd.substring(p1 + 1, p2) : cmd.substring(p1 + 1);
    uint16_t chVal = 0, startVal = 0;
    if (!parseHexU16(chStr, chVal) || chVal > 0x7F) {
      logMqtt(String("nid rejected invalid ch hex: ") + cmd);
      return;
    }
    if (p2 > 0) {
      String idStr = (p3 > 0) ? cmd.substring(p2 + 1, p3) : cmd.substring(p2 + 1);
      if (!parseHexU16(idStr, startVal)) {
        logMqtt(String("nid rejected invalid start_id hex: ") + cmd);
        return;
      }
    }
    nidChannel = (uint8_t)chVal;
    nidCurrentId = (p2 > 0) ? (uint32_t)startVal : 0;
    nidPass = (p3 > 0) ? (uint8_t)(strtoul(cmd.substring(p3 + 1).c_str(), nullptr, 10) % NUM_STRATEGIES) : 0;
    nidFound = false;
    nidCandidates = 0;
    nidIdsProbed = 0;
    ledCheckDone = false;

    prefs.putUChar("nid_ch", nidChannel);
    prefs.putUChar("nid_pass", nidPass);
    prefs.putULong("next_id", nidCurrentId);
    prefs.putBool("nid_run", true);
    prefs.putBool("mon_run", false);
    prefs.putBool("found", false);

    currentMode = MODE_RUN_NID;
    const NidStrategy &st = STRATEGIES[nidPass];
    char b[120];
    snprintf(b, sizeof(b), "marathon start pass=%u(%s) ch=0x%02X from=0x%04X",
             nidPass, st.name, effectiveChannel(nidChannel, st), (unsigned)nidCurrentId);
    logMqtt(String(b));
    if (client.isConnected()) {
      client.publish("IntexSpa/chsearch/mode", b, true);
      client.publish("IntexSpa/nidsearch/strategy", st.name, true);
      char cbuf[8];
      snprintf(cbuf, sizeof(cbuf), "0x%02X", nidChannel);
      client.publish("IntexSpa/nidsearch/channel", cbuf, true);
    }
    nidStartMs = millis();
    return;
  }
}

void onConnectionEstablished() {
  client.publish("IntexSpa/chsearch/online", "1", true);
  client.publish("IntexSpa/chsearch/ip", WiFi.localIP().toString(), true);
  client.publish("IntexSpa/chsearch/lc12s_ver", lc12Version, true);
  client.publish("IntexSpa/chsearch/fw", FW_VERSION, true);

  char bmsg[160];
  snprintf(bmsg, sizeof(bmsg),
           "connected fw=%s ip=%s wch=%d bssid=%s rssi=%d rst=%d mode=%d pass=%u id=0x%04X ota=%s",
           FW_VERSION, WiFi.localIP().toString().c_str(), WiFi.channel(),
           WiFi.BSSIDstr().c_str(), WiFi.RSSI(), (int)esp_reset_reason(),
           (int)currentMode, nidPass, (unsigned)(nidCurrentId & 0xFFFF),
           otaEnabled ? "enabled" : "disabled");
  logMqtt(String(bmsg));

  const NidStrategy &st = STRATEGIES[nidPass % NUM_STRATEGIES];
  client.publish("IntexSpa/chsearch/mode",
                 currentMode == MODE_RUN_NID ? "nid_scanning" :
                 (currentMode == MODE_MONITOR ? "monitoring" : "idle_ready"), true);
  if (currentMode == MODE_RUN_NID) {
    client.publish("IntexSpa/nidsearch/strategy", st.name, true);
  }
  if (ledCheckDone) {
    client.publish("IntexSpa/nidsearch/led_check", lastLedCheckMsg, true);
  }

  client.subscribe("IntexSpa/chsearch/cmd", [](const String &payload) {
    handleCommand(payload);
  });

  if (!pendingLines.empty() || pendingSummary.length() > 0) {
    for (size_t i = 0; i < pendingLines.size(); i++) {
      client.publish(pendingTopic, pendingLines[i]);
      client.loop();
      delay(30);
    }
    if (pendingSummary.length() > 0) {
      client.publish("IntexSpa/chsearch/bench_summary", pendingSummary, true);
    }
    pendingLines.clear();
    pendingSummary = "";
  }

  if (nidFound) {
    char msg[96];
    snprintf(msg, sizeof(msg), "ch=0x%02X nid=0x%04X (%s)",
             nidFoundCh, nidFoundId, nidFoundRsn.c_str());
    client.publish("IntexSpa/nidsearch/found", msg, true);
    client.publish("IntexSpa/nidsearch/found_hex", nidFoundHex, true);
  }
}

void setup() {
  Serial.begin(115200);
  mySerial.begin(9600, SERIAL_8N1, PIN_RX2, PIN_TX2);

  pinMode(DO_SET, OUTPUT);
  pinMode(DO_CS, OUTPUT);
  pinMode(LED_SENSE_PIN, INPUT);
  pinMode(TICKLE_PIN, OUTPUT);
  pinMode(BTN_LEFT, INPUT_PULLUP);

  digitalWrite(TICKLE_PIN, LOW);
  digitalWrite(DO_CS, LOW);
  digitalWrite(DO_SET, HIGH);

  WiFi.mode(WIFI_OFF);
  prefs.begin("spadisc", false);

#ifdef USE_TTGO_DISPLAY
  tft.init();
  tft.setRotation(1);
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setTextSize(2);
  tft.setCursor(4, 4);
  tft.println("LC12s check...");
#endif

  delay(200);
  lc12Version = queryLc12Version();
  bool ack0 = configureLc12(0x00, 0x0000, 0x03);

  String bootJob = prefs.getString("boot_job", "");
  if (bootJob.length() > 0) {
    prefs.putString("boot_job", "");
    if (bootJob.startsWith("bench")) {
      executePristineBench(bootJob);
    } else if (bootJob.startsWith("sweep")) {
      executePristineSweep(bootJob);
    }
  } else {
    bool ok = (lc12Version.length() > 0 && ack0);
    Serial.println(ok ? "LC12s ACK OK!" : "LC12s FAIL!");
#ifdef USE_TTGO_DISPLAY
    tft.fillScreen(ok ? TFT_DARKGREEN : TFT_RED);
    tft.setTextColor(TFT_WHITE, ok ? TFT_DARKGREEN : TFT_RED);
    tft.setCursor(4, 8);
    tft.println(ok ? "LC12s ACK OK!" : "LC12s FAIL!");
#endif
    delay(600);
  }

  nidFound = prefs.getBool("found", false);
  if (prefs.getBool("mon_run", false)) {
    monChannel = prefs.getUChar("mon_ch", 0x00);
    monNetId   = prefs.getUShort("mon_nid", 0x0000);
    configureLc12(monChannel, monNetId, 0x00);
    currentMode = MODE_MONITOR;
  } else if (nidFound) {
    nidFoundCh  = prefs.getUChar("found_ch", 0x0C);
    nidChannel  = nidFoundCh;
    nidFoundId  = prefs.getUShort("found_id", 0);
    nidFoundHex = prefs.getString("found_hex", "");
    nidFoundRsn = prefs.getString("found_rsn", "");
  } else if (prefs.getBool("nid_run", false)) {
    nidChannel = prefs.getUChar("nid_ch", 0x0C);
    String strat = prefs.getString("nid_strat_ver", "");
    if (strat.length() == 0 && prefs.getString("fw_ver", "").startsWith("search2021-v")) {
      // Migrate v1/v2 devices without wiping in-flight marathon progress (same strategy table)
      strat = NID_STRATEGY_VERSION;
      prefs.putString("nid_strat_ver", strat);
    }
    if (strat != NID_STRATEGY_VERSION) {
      // Strategy table changed: start cleanly at 0x0000
      prefs.putString("nid_strat_ver", NID_STRATEGY_VERSION);
      prefs.putUChar("nid_pass", 0);
      prefs.putULong("next_id", 0);
      prefs.putULong("nid_loop", 0);
    }
    nidPass      = prefs.getUChar("nid_pass", 0) % NUM_STRATEGIES;
    nidCurrentId = prefs.getULong("next_id", 0);
    nidLoopCount = prefs.getULong("nid_loop", 0);
    nidStartMs   = millis();
    currentMode  = MODE_RUN_NID;
  } else {
    prefs.putString("nid_strat_ver", NID_STRATEGY_VERSION);
  }

  WiFi.mode(WIFI_STA);
  client.setMaxPacketSize(768);
  const char *otaPass = "" SPA_OTA_PASSWORD;
  if (otaPass[0] != '\0') {
    client.enableOTA(otaPass);
    otaEnabled = true;
  } else {
    Serial.println("ArduinoOTA disabled (SPA_OTA_PASSWORD empty)");
  }
  drawIdleScreen();
}

void loop() {
  client.loop();

  if (currentMode == MODE_MONITOR) {
    stepMonitor();
    return;
  }

  if (currentMode == MODE_RUN_NID) {
    // Wait briefly right after boot for Wi-Fi + MQTT to connect before running initial LED check
    // so `IntexSpa/nidsearch/led_check` and `LED_CHECK` log are published live, with a 12s cap
    // so scanning still runs autonomously even if MQTT broker is unreachable.
    if (!ledCheckDone && !client.isConnected() && millis() < 12000) {
      delay(50);
      return;
    }
    stepNidScan();
    return;
  }

  static uint32_t lastDraw = 0;
  if (millis() - lastDraw > 1500) {
    lastDraw = millis();
    drawIdleScreen();
  }
  if (digitalRead(BTN_LEFT) == LOW) {
    delay(50);
    if (digitalRead(BTN_LEFT) == LOW) {
      prefs.putString("boot_job", "bench");
      ESP.restart();
    }
  }
  delay(10);
}
