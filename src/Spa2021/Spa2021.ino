/*
 * Intex PureSpa 2021-2024 (SC-WF20 / 28449EP, etc.) MQTT Bridge Firmware (ESP32 + NiceRF LC12s)
 *
 * Protocol: 2021-2024 Wi-Fi PureSpa `01 02 55 AA` framing over 9600 8N1 NiceRF LC12s
 *   (see Docs/Protocol_2021_SC-WF20.md and Yogui79/IntexPureSpa Issue #62)
 *   - Frame envelope: 01 02 55 AA <L> <type> <payload...> <chk>
 *     where chk = sum(bytes[2 .. 3+L]) & 0xFF (total length = 5 + L)
 *   - Pump -> Tablet 16B display/LED frame (L=0x0B, type=0x01; tablet ACKs with type=0x81):
 *       [6..8]  3-char display right-to-left (0x0B='C', 0x11='H', 0x12='F', 0..9=digits)
 *       [10]    ledA: 0x08=Filter, 0x20=Bubbles, 0x80=Sanitizer
 *       [11]    ledB: 0x01=Power, 0x02=Panel Locked, 0x04=Heater Standby, 0x20=Heater Heating
 *       [12..13] blinkA / blinkB
 *       [14]    digitBlink (0x01 = target temp / timer editing)
 *   - Pump -> Tablet 20B telemetry snapshot (L=0x0F, type=0x0B):
 *       [8]     current water temp (C)
 *       [13]    filter timer (0x80 = off)
 *       [14]    sanitizer timer (0x80 = off, 0x84 = 3h, 0x88 = 5h)
 *       [16]    target temp (C)
 *   - Sleep / Wake handshake:
 *       03 8E 55 E5 / 03 0E 55 65 = tablet asleep (10s slow poll)
 *       03 8E AA 3A / 03 0E AA BA = wake pump into active mode
 *   - Tablet -> Pump 9B button command (L=0x04, type=0x82; pump ACKs with type=0x02):
 *       80 00 = Temp +, 00 02 = Temp -, 00 01 = Heater, 08 00 = Filter,
 *       02 00 = Sanitizer, 20 00 = Bubbles, 40 00 = Power, 04 00 = Lock (hold ~4s), 00 00 = Release
 *
 * MQTT Topics (for Home Assistant):
 *   State:
 *     - IntexSpa/availability       ("online" / "offline")
 *     - IntexSpa/state              (retained JSON: water_temp, target_temp, hvac_mode, hvac_action,
 *                                    power, filter, bubbles, sanitizer, sanitizer_hours, locked,
 *                                    error, last_error, ch, nid)
 *     - IntexSpa/error              (retained bridge/command error string, "none" when clear)
 *     - IntexSpa/rssi               (Wi-Fi RSSI dBm, every 60s)
 *     - IntexSpa/debug/rx           (optional raw RX stream when debug=1)
 *     - IntexSpa/debug/log          (command/ACK diagnostics)
 *   Commands:
 *     - IntexSpa/cmd/hvac_mode      ("heat" / "off")
 *     - IntexSpa/cmd/target_temp    ("20".."40")
 *     - IntexSpa/cmd/power          ("ON" / "OFF")
 *     - IntexSpa/cmd/filter         ("ON" / "OFF")
 *     - IntexSpa/cmd/sanitizer      ("ON" / "OFF" / "3" / "5" / "8")
 *     - IntexSpa/cmd/bubbles        ("ON" / "OFF")
 *     - IntexSpa/cmd/unlock         ("1" -> hold BTN_LOCK ~4s)
 *     - IntexSpa/cmd/probe_unlock   ("1" -> probe single-bit unlock codes if 0x0400 differs)
 *     - IntexSpa/cmd/wake           ("1" -> send 03 8E AA 3A)
 *     - IntexSpa/cmd/debug          ("1" / "0")
 *     - IntexSpa/cmd/restart        ("1" -> ESP.restart)
 *   Debug commands (disabled by default; enable with `-DSPA_ENABLE_DEBUG_CMDS`):
 *     - IntexSpa/cmd/raw_tx         (hex bytes to send raw over LC12s)
 *     - IntexSpa/cmd/config         ("<ch_hex>:<nid_hex>", persists to NVS)
 *
 * Configuration:
 *   Copy src/secrets.example.h to src/secrets.h and fill in your Wi-Fi, MQTT,
 *   DEFAULT_CHANNEL, and DEFAULT_NETWORK_ID (and optional SPA_OTA_PASSWORD to enable OTA).
 *   Build with `-DUSE_TTGO_DISPLAY` for LilyGO TTGO T-Display V1.1 status LCD;
 *   omit for headless ESP32 boards (defaults to Yogui79 pinout: RX2=16, TX2=17, CS=18, SET=19).
 */

#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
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
#define SPA_OTA_PASSWORD   ""
#endif

#define FW_VERSION          "spa-2021-v4"
#define TEMP_EDIT_SETTLE_MS 5000  // ignore display water temp == setpoint this long after an edit blink
#define SAN_OFF_SETTLE_MS   3500  // after the OFF blink ends, wait this long for the LED to drop
#define RF_OFFLINE_MS       120000UL
#ifndef DEFAULT_CHANNEL
#define DEFAULT_CHANNEL    0x00
#endif
#ifndef DEFAULT_NETWORK_ID
#define DEFAULT_NETWORK_ID 0x0000
#endif

#define mySerial           Serial2
#ifndef PIN_RX2
#define PIN_RX2            16
#endif
#ifndef PIN_TX2
#define PIN_TX2            17
#endif
#ifndef DO_SET
#define DO_SET             19
#endif
#ifndef DO_CS
#define DO_CS              18
#endif
#ifndef LED_SENSE_PIN
#define LED_SENSE_PIN      32
#endif

// 2021-2024 SC-WF20 button command bitmasks (big-endian 16-bit in 04 82 <HI> <LO>)
#define BTN_RELEASE        0x0000
#define BTN_HEATER         0x0001
#define BTN_TEMP_DOWN      0x0002
#define BTN_SANITIZER      0x0200
#define BTN_LOCK           0x0400
#define BTN_FILTER         0x0800
#define BTN_BUBBLES        0x2000
#define BTN_POWER          0x4000
#define BTN_TEMP_UP        0x8000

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
  "IntexSpa",
  SPA_MQTT_PORT
);

// RF config
static uint8_t  rfChannel    = DEFAULT_CHANNEL;
static uint16_t rfNetId      = DEFAULT_NETWORK_ID;
static String   lc12Version  = "none";
static bool     lc12Ready    = false;

// Live decoded spa state
struct SpaState {
  bool     valid          = false;
  int      waterTempC     = 0;
  int      targetTempC    = 0;
  bool     powerOn        = false;
  bool     locked         = false;
  bool     filterOn       = false;
  bool     bubblesOn      = false;
  bool     sanitizerOn    = false;
  bool     heaterHeating  = false;
  bool     heaterStandby  = false;
  bool     digitBlink     = false;
  bool     linkAsleep     = false;
  uint8_t  ledA           = 0;
  uint8_t  ledB           = 0;
  uint8_t  blinkA         = 0;
  uint8_t  blinkB         = 0;
  uint8_t  filterTimer    = 0;
  uint8_t  sanitizerTimer = 0;
  int8_t   sanEditVal     = -1; // -1=not editing, 0=OFF, 3/5/8=hours blinking
  int8_t   sanHours       = 0;  // 0=off, 3/5/8=active or selected hours
  String   errorCode      = "none";
  uint8_t  errStreak      = 0;
  String   pendingErr     = "none";
  uint32_t lastRxMs       = 0;
  uint32_t lastAck81Ms    = 0;
  uint32_t last0B01Ms     = 0;
  uint32_t lastTempBlinkMs = 0; // last 0B 01 frame showing a blinking setpoint
  uint32_t rxFrameCount   = 0;
};

static SpaState spa;
static String   lastPublishedJson  = "";
static bool     lastPublishedAvail = false;
static uint32_t lastStatePubMs     = 0;
static uint32_t lastRssiPubMs      = 0;
static uint32_t lastBootWakeMs     = 0;
#ifdef USE_TTGO_DISPLAY
static uint32_t lastLcdDrawMs      = 0;
#endif
static bool     debugRxEnabled     = false;
static bool     bootTargetQueried  = false;

// Pending proxy 0B 81 ACK when tablet is asleep and pump retransmits 0B 01
static uint32_t proxyAckUntilMs    = 0;
static bool     pendingProxyAck    = false;
static uint8_t  pendingProxyFrame[16];
static uint32_t pendingProxySendMs = 0;

// Desired target control state (driven by MQTT commands)
static int      goalTempC             = 0;     // 20..40 when active, 0 = idle
static uint8_t  goalTempSteps         = 0;
static uint32_t goalTempNextMs        = 0;
static uint32_t goalTempWaitAfterMs   = 0;     // millis() snapshot after last temp press
static uint32_t goalTempWaitDeadlineMs = 0;

static int8_t   goalPower             = -1;    // -1=none, 0=OFF, 1=ON
static int8_t   goalHvacHeat          = -1;    // -1=none, 0=OFF, 1=HEAT
static int8_t   goalBubbles           = -1;    // -1=none, 0=OFF, 1=ON
static int8_t   goalFilter            = -1;    // -1=none, 0=OFF, 1=ON
static int8_t   goalSanitizer         = -1;    // -1=none, 0=OFF, 1=ON (default), 3/5/8=ON exact hours
static uint32_t sanWaitOffMs          = 0;     // deadline while waiting for blinking OFF to commit
static uint32_t sanOffSettleMs        = 0;     // settle deadline once the OFF blink has ended
static uint32_t goalSanWaitAfterMs    = 0;     // millis() snapshot after last sanitizer press
static uint32_t goalSanWaitDeadlineMs = 0;
static bool     otaEnabled            = false;
static bool     goalUnlock            = false;
static bool     goalProbeUnlock       = false;
static uint16_t unlockBtnCode         = BTN_LOCK;
static uint8_t  goalRetries           = 0;
static uint8_t  goalUnlockRetries     = 0;
static uint32_t goalNextActMs         = 0;

// Deferred non-goal MQTT actions (executed only from main loop, never inside holdButton)
static bool     pendingWake           = false;
static bool     pendingRestart        = false;
#ifdef SPA_ENABLE_DEBUG_CMDS
static bool     hasPendingRawTx       = false;
static String   pendingRawTx          = "";
static bool     hasPendingConfig      = false;
static uint8_t  pendingConfigCh       = 0;
static uint16_t pendingConfigNid      = 0;
#endif

// Bridge/command error surfaced to HA via IntexSpa/state (last_error) and IntexSpa/error
static String   lastBridgeError       = "none";

// RX framing buffer
static uint8_t  rxBuf[128];
static size_t   rxLen         = 0;
static uint32_t rxLastByteMs  = 0;

// Pump ACK tracking
static volatile bool     gotBtnAck        = false;
static volatile uint16_t lastBtnAck       = 0xFFFF;
static volatile bool     gotWakeAck       = false;
static volatile bool     sawTabletRelease = false;
static uint32_t          lastBtnTxMs      = 0;

static void drainSerial2() {
  while (mySerial.available()) mySerial.read();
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

static void debugLog(const String &msg) {
  Serial.println(msg);
  if (client.isConnected()) {
    client.publish("IntexSpa/debug/log", msg);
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
  return n ? toHexStr(buf, n) : "";
}

static bool configureLc12(uint8_t ch, uint16_t netId) {
  ch &= 0x7F;
  uint8_t cfg[18] = {
    0xAA, 0x5A,
    0xB9, 0x46,
    (uint8_t)(netId >> 8), (uint8_t)(netId & 0xFF),
    0x00, 0x00,       // +12 dBm max RF power
    0x00, 0x04,       // 9600 baud
    0x00, ch,
    0x00, 0x00, 0x00,
    0x12, 0x00,
    0x00
  };
  uint8_t sum = 0;
  for (int i = 0; i < 17; i++) sum += cfg[i];
  cfg[17] = sum;

  for (int attempt = 0; attempt < 3; attempt++) {
    digitalWrite(DO_SET, LOW);
    delay(attempt == 0 ? 35 : 80);
    mySerial.updateBaudRate(9600);
    drainSerial2();
    mySerial.write(cfg, sizeof(cfg));
    mySerial.flush();

    uint8_t ack[18];
    size_t got = 0;
    uint32_t dl = millis() + 220;
    while ((int32_t)(millis() - dl) < 0 && got < sizeof(ack)) {
      if (mySerial.available()) ack[got++] = (uint8_t)mySerial.read();
    }
    delay(5);
    drainSerial2();
    digitalWrite(DO_SET, HIGH);
    delay(35);
    drainSerial2();

    if (got == 18 && ack[0] == 0xAA && ack[1] == 0x5B &&
        ack[4] == (uint8_t)(netId >> 8) && ack[5] == (uint8_t)(netId & 0xFF) &&
        ack[11] == ch) {
      return true;
    }
  }
  return false;
}

static bool verifyChecksum(const uint8_t *f, size_t len) {
  if (len < 7) return false;
  if (f[0] != 0x01 || f[1] != 0x02 || f[2] != 0x55 || f[3] != 0xAA) return false;
  uint8_t L = f[4];
  if (len != (size_t)(5 + L)) return false;
  uint8_t sum = 0;
  for (size_t i = 2; i < len - 1; i++) sum += f[i];
  return (sum == f[len - 1]);
}

static void sendRawBtnFrame(uint16_t code) {
  uint8_t pkt[9] = {
    0x01, 0x02, 0x55, 0xAA,
    0x04, 0x82,
    (uint8_t)(code >> 8), (uint8_t)(code & 0xFF),
    0x00
  };
  uint8_t sum = 0;
  for (int i = 2; i < 8; i++) sum += pkt[i];
  pkt[8] = sum;
  mySerial.write(pkt, sizeof(pkt));
  mySerial.flush();
}

static void sendWakeFrame() {
  static const uint8_t WAKE[8] = {0x01, 0x02, 0x55, 0xAA, 0x03, 0x8E, 0xAA, 0x3A};
  mySerial.write(WAKE, sizeof(WAKE));
  mySerial.flush();
}

static void handleIncomingFrame(const uint8_t *f, size_t len);

static void checkPartialBtnAck(const uint8_t *buf, size_t len) {
  // Sometimes TX->RX turnaround clips the 4-byte `01 02 55 AA` preamble of the 28ms `04 02` ACK,
  // leaving `[5] 04 02 <HI> <LO> <chk>` where chk == (0xFF + 0x04 + 0x02 + HI + LO) & 0xFF.
  if (len == 5 && buf[0] == 0x04 && buf[1] == 0x02) {
    uint8_t chk = (uint8_t)((0xFF + buf[0] + buf[1] + buf[2] + buf[3]) & 0xFF);
    if (chk == buf[4]) {
      lastBtnAck = ((uint16_t)buf[2] << 8) | buf[3];
      gotBtnAck = true;
    }
  }
}

static void processRxByte(uint8_t b) {
  rxLastByteMs = millis();
  if (rxLen < sizeof(rxBuf)) rxBuf[rxLen++] = b;

  if (rxLen >= 6 && rxBuf[0] == 0x01 && rxBuf[1] == 0x02 &&
      rxBuf[2] == 0x55 && rxBuf[3] == 0xAA) {
    uint8_t L = rxBuf[4];
    if (L >= 2 && L <= 32 && rxLen >= (size_t)(5 + L)) {
      handleIncomingFrame(rxBuf, 5 + L);
      size_t rem = rxLen - (5 + L);
      if (rem > 0) memmove(rxBuf, rxBuf + 5 + L, rem);
      rxLen = rem;
    } else if (L < 2 || L > 32) {
      rxLen = 0;
    }
  } else if (rxLen == 5 && rxBuf[0] == 0x04 && rxBuf[1] == 0x02) {
    checkPartialBtnAck(rxBuf, 5);
    if (gotBtnAck) rxLen = 0;
  } else if (rxLen > 4 &&
             rxBuf[rxLen - 4] == 0x01 && rxBuf[rxLen - 3] == 0x02 &&
             rxBuf[rxLen - 2] == 0x55 && rxBuf[rxLen - 1] == 0xAA) {
    rxBuf[0] = 0x01; rxBuf[1] = 0x02; rxBuf[2] = 0x55; rxBuf[3] = 0xAA;
    rxLen = 4;
  } else if (rxLen >= 64) {
    rxLen = 0;
  }
}

static void serviceProxyAck() {
  if (pendingProxyAck && (int32_t)(millis() - pendingProxySendMs) >= 0) {
    pendingProxyAck = false;
    mySerial.write(pendingProxyFrame, 16);
    mySerial.flush();
  }
}

static void pumpRxUntil(uint32_t waitMs, uint16_t expectAckCode, bool waitWake) {
  uint32_t dl = millis() + waitMs;
  while ((int32_t)(millis() - dl) < 0) {
    while (mySerial.available()) {
      processRxByte((uint8_t)mySerial.read());
    }
    serviceProxyAck();
    if (rxLen > 0 && (millis() - rxLastByteMs) >= 35) {
      checkPartialBtnAck(rxBuf, rxLen);
      rxLen = 0;
    }
    if (waitWake && gotWakeAck) return;
    if (expectAckCode != 0xFFFF && gotBtnAck && lastBtnAck == expectAckCode) return;
    delay(2);
  }
}

static bool wakeLinkIfAsleep() {
  bool needWake = spa.linkAsleep ||
                  (spa.lastAck81Ms == 0) ||
                  ((millis() - spa.lastAck81Ms) > 4500);
  if (!needWake) return true;

  // Enable short-lived proxy 0B 81 ACK for 12s while we drive the pump with tablet asleep
  proxyAckUntilMs = millis() + 12000;
  gotWakeAck = false;
  for (int attempt = 0; attempt < 3; attempt++) {
    sendWakeFrame();
    pumpRxUntil(300, 0xFFFF, true);
    if (gotWakeAck) {
      spa.linkAsleep = false;
      debugLog("link woke (03 0E AA BA)");
      delay(120);
      return true;
    }
    delay(80);
  }
  debugLog("wake_link sent (no 03 0E AA BA ack)");
  return false;
}

// Send a complete button press + release with ACK verification
static bool sendButtonPress(uint16_t code) {
  wakeLinkIfAsleep();

  bool pressAcked = false;
  lastBtnTxMs = millis();
  for (int attempt = 0; attempt < 3; attempt++) {
    gotBtnAck = false;
    lastBtnAck = 0xFFFF;
    sendRawBtnFrame(code);
    pumpRxUntil(130, code, false);
    if (gotBtnAck && lastBtnAck == code) {
      pressAcked = true;
      break;
    }
    delay(45);
  }

  // Send release (00 00) matching the physical tablet's ~60-80ms press hold
  delay(65);
  gotBtnAck = false;
  lastBtnAck = 0xFFFF;
  sendRawBtnFrame(BTN_RELEASE);
  pumpRxUntil(110, BTN_RELEASE, false);

  char buf[96];
  snprintf(buf, sizeof(buf), "btn_tx code=0x%04X ack=%d locked=%d",
           code, pressAcked ? 1 : 0, spa.locked ? 1 : 0);
  debugLog(String(buf));
  return pressAcked;
}

// Hold a button (used for ~4s Lock/Unlock).
// When the physical tablet is asleep, match its ~105ms repeat cadence.
// When the physical tablet is awake (e.g. docked), it eavesdrops on 04 02 ACKs and
// injects 04 82 00 00 (Release), so switch immediately to a tight 25ms burst to out-race it.
static bool holdButton(uint16_t code, uint32_t durationMs, bool stopWhenUnlocked, bool forceFast = false) {
  bool fastMode = forceFast || (!spa.linkAsleep && spa.lastAck81Ms > 0 && ((millis() - spa.lastAck81Ms) <= 4500));
  wakeLinkIfAsleep();
  proxyAckUntilMs = millis() + durationMs + 6000;

  uint32_t cadenceMs = fastMode ? 25 : 105;
  uint32_t start = millis();
  uint32_t endMs = start + durationMs;
  uint16_t sent = 0;
  uint16_t acked = 0;
  uint8_t startLedA = spa.ledA, startLedB = spa.ledB;
  sawTabletRelease = false;
  bool switchedFast = false;

  while ((int32_t)(millis() - endMs) < 0) {
    if (stopWhenUnlocked && !spa.locked) break;
    if (sawTabletRelease && !fastMode) {
      fastMode = true;
      switchedFast = true;
      cadenceMs = 25;
      // Ensure a full ~4.2s unbroken fast burst from the switch point
      uint32_t minEnd = millis() + 4200;
      if ((int32_t)(minEnd - endMs) > 0) endMs = minEnd;
      proxyAckUntilMs = endMs + 5000;
    }
    uint32_t iterStart = millis();
    gotBtnAck = false;
    lastBtnAck = 0xFFFF;
    sendRawBtnFrame(code);
    sent++;
    if (fastMode) {
      // Tight burst: drain RX briefly without stalling 90ms for ACK
      uint32_t elapsed = millis() - iterStart;
      if (elapsed < cadenceMs) {
        pumpRxUntil(cadenceMs - elapsed, 0xFFFF, false);
      }
      if (gotBtnAck && lastBtnAck == code) acked++;
    } else {
      pumpRxUntil(90, code, false);
      if (gotBtnAck && lastBtnAck == code) acked++;
      uint32_t elapsed = millis() - iterStart;
      if (elapsed < cadenceMs) {
        pumpRxUntil(cadenceMs - elapsed, 0xFFFF, false);
      }
    }
    client.loop();
  }
  sendRawBtnFrame(BTN_RELEASE);
  pumpRxUntil(150, BTN_RELEASE, false);
  pumpRxUntil(400, 0xFFFF, false);

  char buf[180];
  snprintf(buf, sizeof(buf), "hold_tx code=0x%04X fast=%d sw=%d rel=%d cad=%lu ms=%lu sent=%u ack=%u locked=%d led=%02X/%02X->%02X/%02X",
           code, fastMode ? 1 : 0, switchedFast ? 1 : 0, sawTabletRelease ? 1 : 0,
           (unsigned long)cadenceMs, (unsigned long)(millis() - start), sent, acked,
           spa.locked ? 1 : 0, startLedA, startLedB, spa.ledA, spa.ledB);
  debugLog(String(buf));
  return (!stopWhenUnlocked || !spa.locked);
}

static void publishState(bool force);
static void runUnlockProbe() {
  // Candidates: 0x0400 first (5.5s hold), then remaining unused single bits (skipping 0x4000 Power
  // and known Heater/Temp-/Sanitizer/Filter/Bubbles/Temp+ bits).
  static const uint16_t CANDS[] = {
    0x0400, 0x1000, 0x0100, 0x0080, 0x0040, 0x0020, 0x0010, 0x0008, 0x0004
  };
  debugLog("probe_unlock starting (9 candidates x 5.2s, stops immediately on unlock)");
  for (size_t i = 0; i < sizeof(CANDS) / sizeof(CANDS[0]); i++) {
    if (!spa.locked) {
      debugLog("probe_unlock: already unlocked!");
      return;
    }
    uint16_t c = CANDS[i];
    bool unlocked = holdButton(c, (c == 0x0400) ? 5500 : 5200, true);
    if (unlocked || !spa.locked) {
      unlockBtnCode = c;
      prefs.putUShort("unlock_btn", unlockBtnCode);
      char msg[96];
      snprintf(msg, sizeof(msg), "UNLOCK_FOUND code=0x%04X led=%02X/%02X", c, spa.ledA, spa.ledB);
      debugLog(String(msg));
      publishState(true);
      return;
    }
    pumpRxUntil(600, 0xFFFF, false);
    client.loop();
  }
  debugLog("probe_unlock finished: panel still locked (all 9 single bits tested)");
}

static bool isRfQuietWindow() {
  uint32_t now = millis();
  if (spa.lastRxMs > 0 && (now - spa.lastRxMs) < 75) return false;
  if (spa.lastAck81Ms > 0) {
    uint32_t sinceAck = now - spa.lastAck81Ms;
    if (sinceAck >= 1880 && sinceAck <= 2180) return false;
  }
  return true;
}

static void publishState(bool force) {
  if (!client.isConnected()) return;

  bool rfOnline = spa.valid && ((millis() - spa.lastRxMs) < RF_OFFLINE_MS);
  if (force || rfOnline != lastPublishedAvail) {
    client.publish("IntexSpa/availability", rfOnline ? "online" : "offline", true);
    lastPublishedAvail = rfOnline;
  }
  if (!spa.valid) return;

  bool heaterOn = spa.heaterHeating || spa.heaterStandby;
  const char *hvacMode = heaterOn ? "heat" : "off";
  const char *hvacAct  = spa.heaterHeating ? "heating" : (spa.heaterStandby ? "idle" : "off");

  char json[420];
  if (spa.targetTempC >= 10 && spa.targetTempC <= 45) {
    snprintf(json, sizeof(json),
             "{\"water_temp\":%d,\"target_temp\":%d,\"hvac_mode\":\"%s\",\"hvac_action\":\"%s\","
             "\"power\":\"%s\",\"filter\":\"%s\",\"bubbles\":\"%s\",\"sanitizer\":\"%s\",\"sanitizer_hours\":%d,"
             "\"locked\":\"%s\",\"error\":\"%s\",\"last_error\":\"%s\",\"ch\":\"0x%02X\",\"nid\":\"0x%04X\"}",
             spa.waterTempC, spa.targetTempC, hvacMode, hvacAct,
             spa.powerOn ? "ON" : "OFF",
             spa.filterOn ? "ON" : "OFF",
             spa.bubblesOn ? "ON" : "OFF",
             spa.sanitizerOn ? "ON" : "OFF",
             (int)spa.sanHours,
             spa.locked ? "ON" : "OFF",
             spa.errorCode.c_str(),
             lastBridgeError.c_str(),
             rfChannel, rfNetId);
  } else {
    snprintf(json, sizeof(json),
             "{\"water_temp\":%d,\"hvac_mode\":\"%s\",\"hvac_action\":\"%s\","
             "\"power\":\"%s\",\"filter\":\"%s\",\"bubbles\":\"%s\",\"sanitizer\":\"%s\",\"sanitizer_hours\":%d,"
             "\"locked\":\"%s\",\"error\":\"%s\",\"last_error\":\"%s\",\"ch\":\"0x%02X\",\"nid\":\"0x%04X\"}",
             spa.waterTempC, hvacMode, hvacAct,
             spa.powerOn ? "ON" : "OFF",
             spa.filterOn ? "ON" : "OFF",
             spa.bubblesOn ? "ON" : "OFF",
             spa.sanitizerOn ? "ON" : "OFF",
             (int)spa.sanHours,
             spa.locked ? "ON" : "OFF",
             spa.errorCode.c_str(),
             lastBridgeError.c_str(),
             rfChannel, rfNetId);
  }

  String js(json);
  bool changed = (js != lastPublishedJson);
  if (force || changed || (millis() - lastStatePubMs >= 60000)) {
    client.publish("IntexSpa/state", js, true);
    lastPublishedJson = js;
    lastStatePubMs = millis();
  }
}

static void setBridgeError(const char *err) {
  if (lastBridgeError == err) return;
  lastBridgeError = err;
  if (client.isConnected()) {
    client.publish("IntexSpa/error", lastBridgeError, true);
  }
  publishState(true);
}

static void clearBridgeErrorIf(const char *expected) {
  if (lastBridgeError == expected) {
    setBridgeError("none");
  }
}

static void clearSubGoals() {
  goalHvacHeat = -1;
  goalBubbles = -1;
  goalSanitizer = -1;
  sanWaitOffMs = 0;
  sanOffSettleMs = 0;
  goalSanWaitAfterMs = 0;
  goalSanWaitDeadlineMs = 0;
  goalFilter = -1;
  goalTempC = 0;
  goalTempSteps = 0;
  goalTempWaitAfterMs = 0;
  goalTempWaitDeadlineMs = 0;
}

static void clearAllControlGoals() {
  goalPower = -1;
  clearSubGoals();
  goalUnlock = false;
  goalProbeUnlock = false;
  goalUnlockRetries = 0;
  goalRetries = 0;
}

static void drawLcd() {
#ifdef USE_TTGO_DISPLAY
  uint32_t now = millis();
  if (now - lastLcdDrawMs < 500) return;
  lastLcdDrawMs = now;

  bool rfOk = spa.valid && ((now - spa.lastRxMs) < RF_OFFLINE_MS);
  uint16_t hdrBg = !rfOk ? TFT_MAROON : (spa.heaterHeating ? TFT_RED : (spa.heaterStandby ? TFT_DARKGREEN : TFT_NAVY));

  tft.fillScreen(TFT_BLACK);
  tft.fillRect(0, 0, 240, 24, hdrBg);
  tft.setTextColor(TFT_WHITE, hdrBg);
  tft.setTextSize(2);
  tft.setCursor(4, 4);
  if (!rfOk) {
    tft.print("SPA RF WAIT...");
  } else {
    tft.printf("SPA %s %s",
               spa.heaterHeating ? "HEAT" : (spa.heaterStandby ? "STBY" : (spa.powerOn ? "ON  " : "OFF ")),
               spa.locked ? "LOCK" : "OPEN");
  }

  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.setTextSize(3);
  tft.setCursor(4, 30);
  if (spa.targetTempC > 0) {
    tft.printf("%2d / %2d C", spa.waterTempC, spa.targetTempC);
  } else {
    tft.printf("%2d / -- C", spa.waterTempC);
  }

  tft.setTextSize(2);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setCursor(4, 62);
  tft.printf("F:%s B:%s S:%s",
             spa.filterOn ? "1" : "0",
             spa.bubblesOn ? "1" : "0",
             spa.sanitizerOn ? "1" : "0");

  tft.setTextSize(1);
  tft.setTextColor(client.isConnected() ? TFT_GREEN : TFT_YELLOW, TFT_BLACK);
  tft.setCursor(4, 90);
  tft.printf("IP:%s MQTT:%s %ddBm",
             WiFi.localIP().toString().c_str(),
             client.isConnected() ? "OK" : "..",
             WiFi.RSSI());

  tft.setTextColor(spa.errorCode == "none" ? TFT_LIGHTGREY : TFT_RED, TFT_BLACK);
  tft.setCursor(4, 108);
  tft.printf("ERR:%s RX:%lu %s",
             spa.errorCode.c_str(), (unsigned long)spa.rxFrameCount, FW_VERSION);
#endif
}

static void handleIncomingFrame(const uint8_t *f, size_t len) {
  if (!verifyChecksum(f, len)) return;

  uint8_t L = f[4];
  uint8_t type = f[5];
  uint32_t now = millis();

  if (debugRxEnabled && client.isConnected()) {
    if (!(L == 0x0B && type == 0x81)) {
      char dmsg[160];
      snprintf(dmsg, sizeof(dmsg), "[%u] %s", (unsigned)len, toHexStr(f, len).c_str());
      client.publish("IntexSpa/debug/rx", dmsg);
    }
  }

  // Sleep/Wake status frames: 03 8E/0E 55 (sleep) vs AA (awake)
  if (L == 0x03 && (type == 0x8E || type == 0x0E)) {
    spa.lastRxMs = now;
    if (f[6] == 0x55) {
      spa.linkAsleep = true;
    } else if (f[6] == 0xAA) {
      spa.linkAsleep = false;
      if (type == 0x0E) gotWakeAck = true;
    }
    return;
  }

  // Track 0B 81 tablet ACK timestamp (cancels any pending proxy ACK!)
  if (L == 0x0B && type == 0x81) {
    spa.lastAck81Ms = now;
    spa.linkAsleep = false;
    pendingProxyAck = false;
    return;
  }

  // Pump button ACK: 01 02 55 AA 04 02 <HI> <LO> <chk>
  if (L == 0x04 && type == 0x02) {
    lastBtnAck = ((uint16_t)f[6] << 8) | f[7];
    gotBtnAck = true;
    spa.lastRxMs = now;
    return;
  }

  // Physical tablet button Release frame (04 82 00 00) — signals tablet is awake & cancelling holds
  if (L == 0x04 && type == 0x82 && f[6] == 0x00 && f[7] == 0x00) {
    sawTabletRelease = true;
    spa.lastRxMs = now;
    return;
  }

  // 16-byte Pump -> Tablet display & LED state frame: 01 02 55 AA 0B 01 ...
  if (L == 0x0B && type == 0x01) {
    spa.valid = true;
    spa.lastRxMs = now;
    spa.last0B01Ms = now;
    spa.rxFrameCount++;

    // If we recently woke the pump while tablet is asleep, queue a proxy 0B 81 ACK
    // 65ms later (cancelled automatically if the physical tablet sends its own 0B 81 at 39ms!)
    if ((int32_t)(proxyAckUntilMs - now) > 0) {
      memcpy(pendingProxyFrame, f, 16);
      pendingProxyFrame[5] = 0x81;
      pendingProxyFrame[15] = (uint8_t)((f[15] + 0x80) & 0xFF);
      pendingProxySendMs = now + 65;
      pendingProxyAck = true;
    }

    uint8_t d0 = f[6];
    uint8_t d1 = f[7];
    uint8_t d2 = f[8];
    spa.ledA       = f[10];
    spa.ledB       = f[11];
    spa.blinkA     = f[12];
    spa.blinkB     = f[13];
    spa.digitBlink = (f[14] != 0);

    spa.filterOn      = (spa.ledA & 0x08) != 0;
    spa.bubblesOn     = (spa.ledA & 0x20) != 0;
    spa.sanitizerOn   = (spa.ledA & 0x80) != 0;
    spa.powerOn       = (spa.ledB & 0x01) != 0;
    spa.locked        = (spa.ledB & 0x02) != 0;
    spa.heaterStandby = (spa.ledB & 0x04) != 0;
    spa.heaterHeating = (spa.ledB & 0x20) != 0;

    // Decode sanitizer edit/running hours (cycle: 03H -> 05H -> 08H -> OFF [12 12 00] -> 03H)
    if ((spa.blinkA & 0x80) != 0 && spa.digitBlink) {
      if (d0 == 0x11 && d2 == 0x00 && (d1 == 3 || d1 == 5 || d1 == 8)) {
        spa.sanEditVal = (int8_t)d1;
        spa.sanHours   = (int8_t)d1;
      } else if (d0 == 0x12 && d1 == 0x12 && d2 == 0x00) {
        spa.sanEditVal = 0;
      }
    } else {
      spa.sanEditVal = -1;
      if (!spa.sanitizerOn) {
        spa.sanHours = 0;
      } else if (d0 == 0x11 && d2 == 0x00 && (d1 == 3 || d1 == 5 || d1 == 8)) {
        spa.sanHours = (int8_t)d1;
      }
    }

    // Decode 3-character display: [d2][d1][d0] (e.g. 03 06 0B -> "36C")
    if (d0 == 0x0B && d1 <= 9 && d2 <= 9) {
      int degC = (int)d2 * 10 + (int)d1;
      if (degC >= 5 && degC <= 45) {
        if (spa.digitBlink) {
          spa.lastTempBlinkMs = now;
          if (degC >= 10 && degC <= 40) spa.targetTempC = degC;
        } else {
          // When the setpoint edit blink ends, the panel sends one more frame that still
          // shows the setpoint digits with the blink flag cleared. Don't take it as water temp.
          bool afterEdit = (spa.lastTempBlinkMs != 0 &&
                            (uint32_t)(now - spa.lastTempBlinkMs) < TEMP_EDIT_SETTLE_MS);
          if (!(afterEdit && degC == spa.targetTempC)) spa.waterTempC = degC;
        }
      }
      spa.pendingErr = "none";
      spa.errStreak = 0;
      spa.errorCode = "none";
    } else if ((d2 == 0x0E || d2 == 0x0D) && d1 <= 9 && d0 <= 9) {
      char ebuf[8];
      snprintf(ebuf, sizeof(ebuf), "E%u%u", d1, d0);
      String e(ebuf);
      if (e == spa.pendingErr) {
        if (spa.errStreak < 10) spa.errStreak++;
        if (spa.errStreak >= 3) spa.errorCode = e;
      } else {
        spa.pendingErr = e;
        spa.errStreak = 1;
      }
    }

    publishState(false);
    return;
  }

  // 20-byte Pump -> Tablet telemetry snapshot: 01 02 55 AA 0F 0B ...
  if (L == 0x0F && type == 0x0B) {
    spa.valid = true;
    spa.lastRxMs = now;
    spa.rxFrameCount++;

    uint8_t curT = f[8];
    uint8_t tgtT = f[16];
    if (curT >= 5 && curT <= 45)  spa.waterTempC = curT;
    if (tgtT >= 10 && tgtT <= 45) spa.targetTempC = tgtT;
    spa.filterTimer    = f[13];
    spa.sanitizerTimer = f[14];

    publishState(false);
    return;
  }
}

static void pollSerialRx() {
  while (mySerial.available()) {
    processRxByte((uint8_t)mySerial.read());
  }
  serviceProxyAck();
  if (rxLen > 0 && (millis() - rxLastByteMs) >= 35) {
    checkPartialBtnAck(rxBuf, rxLen);
    rxLen = 0;
  }
}

static void stepControlGoals() {
  uint32_t now = millis();
  if (!spa.valid) return;

  // Explicit unlock probe or unlock request
  if (goalProbeUnlock) {
    goalProbeUnlock = false;
    runUnlockProbe();
    goalNextActMs = millis() + 500;
    return;
  }
  if (goalUnlock) {
    goalUnlock = false;
    holdButton(unlockBtnCode, 5200, true);
    goalNextActMs = millis() + 500;
    return;
  }

  // One-time harmless target-temp query right after boot if unlocked & targetTempC unknown
  if (!bootTargetQueried && spa.powerOn && !spa.locked && spa.targetTempC == 0 && spa.rxFrameCount >= 2) {
    if (isRfQuietWindow()) {
      bootTargetQueried = true;
      debugLog("Boot target_temp query (single wake tap Temp+)");
      sendButtonPress(BTN_TEMP_UP);
      goalNextActMs = millis() + 600;
    }
    return;
  }

  bool anyGoal = (goalPower >= 0 || goalHvacHeat >= 0 || goalBubbles >= 0 ||
                  goalSanitizer >= 0 || goalFilter >= 0 || goalTempC > 0);
  if (!anyGoal) return;

  // Auto-unlock (up to 3 adaptive attempts) before executing any HA control command.
  // Never fire button presses while the panel is still locked.
  if (!spa.locked) {
    clearBridgeErrorIf("unlock_failed");
    goalUnlockRetries = 0;
  } else {
    if ((int32_t)(now - goalNextActMs) >= 0) {
      if (goalUnlockRetries >= 3) {
        debugLog("Auto-unlock failed after 3 attempts -> aborting pending goals");
        clearAllControlGoals();
        setBridgeError("unlock_failed");
        return;
      }
      bool forceFast = (goalUnlockRetries >= 1);
      uint32_t durMs = (goalUnlockRetries == 2) ? 6200 : 5200;
      debugLog(String("Panel locked -> auto-unlock attempt ") + (goalUnlockRetries + 1) + "/3" +
               (forceFast ? " (fast 25ms)" : ""));
      holdButton(unlockBtnCode, durMs, true, forceFast);
      goalUnlockRetries++;
      goalNextActMs = millis() + (spa.locked ? 800 : 400);
    }
    return;
  }

  // 1. Power goal
  if (goalPower >= 0 && (int32_t)(now - goalNextActMs) >= 0) {
    bool want = (goalPower == 1);
    if (spa.powerOn == want) {
      goalPower = -1;
      goalRetries = 0;
      clearBridgeErrorIf("timeout_power");
    } else if (isRfQuietWindow()) {
      if (goalRetries >= 4) {
        debugLog("goalPower timeout");
        goalPower = -1;
        goalRetries = 0;
        setBridgeError("timeout_power");
      } else {
        sendButtonPress(BTN_POWER);
        goalRetries++;
        goalNextActMs = millis() + 900;
      }
    }
    return;
  }

  // 2. Heater / Climate HVAC mode goal
  if (goalHvacHeat >= 0 && (int32_t)(now - goalNextActMs) >= 0) {
    bool wantHeat = (goalHvacHeat == 1);
    bool curHeat = (spa.heaterHeating || spa.heaterStandby);
    if (wantHeat && !spa.powerOn) {
      goalPower = 1;
      goalRetries = 0;
      return;
    }
    if (curHeat == wantHeat) {
      goalHvacHeat = -1;
      goalRetries = 0;
      clearBridgeErrorIf("timeout_heater");
    } else if (isRfQuietWindow()) {
      if (goalRetries >= 4) {
        debugLog("goalHvacHeat timeout");
        goalHvacHeat = -1;
        goalRetries = 0;
        setBridgeError("timeout_heater");
      } else {
        sendButtonPress(BTN_HEATER);
        goalRetries++;
        goalNextActMs = millis() + 900;
      }
    }
    return;
  }

  // 3. Bubbles goal
  if (goalBubbles >= 0 && (int32_t)(now - goalNextActMs) >= 0) {
    bool want = (goalBubbles == 1);
    if (want && !spa.powerOn) {
      goalPower = 1;
      goalRetries = 0;
      return;
    }
    if (spa.bubblesOn == want) {
      goalBubbles = -1;
      goalRetries = 0;
      clearBridgeErrorIf("timeout_bubbles");
    } else if (isRfQuietWindow()) {
      if (goalRetries >= 4) {
        debugLog("goalBubbles timeout");
        goalBubbles = -1;
        goalRetries = 0;
        setBridgeError("timeout_bubbles");
      } else {
        sendButtonPress(BTN_BUBBLES);
        goalRetries++;
        goalNextActMs = millis() + 900;
      }
    }
    return;
  }

  // 4. Sanitizer goal (0=OFF, 1=ON default, 3/5/8=ON exact hours)
  if (goalSanitizer >= 0 && (int32_t)(now - goalNextActMs) >= 0) {
    // Wait for a post-press 0B 01 display frame (with >2.11s fallback deadline)
    bool gotFreshSan0B01 = (spa.last0B01Ms != 0 && (int32_t)(spa.last0B01Ms - goalSanWaitAfterMs) > 0);
    if (goalSanWaitDeadlineMs != 0 && !gotFreshSan0B01 &&
        (int32_t)(now - goalSanWaitDeadlineMs) < 0) {
      return;
    }
    goalSanWaitDeadlineMs = 0;

    bool wantOn = (goalSanitizer > 0);
    if (wantOn && !spa.powerOn) {
      goalPower = 1;
      goalRetries = 0;
      return;
    }
    if (!wantOn) {
      if (!spa.sanitizerOn) {
        debugLog("Sanitizer OFF confirmed");
        goalSanitizer = -1;
        sanWaitOffMs = 0;
        sanOffSettleMs = 0;
        goalRetries = 0;
        clearBridgeErrorIf("timeout_sanitizer");
        return;
      }
      // If display is blinking OFF (12 12 00), STOP tapping and wait ~6-10s for spa to commit OFF
      if (spa.sanEditVal == 0) {
        if (sanWaitOffMs == 0) {
          sanWaitOffMs = now + 12000;
          proxyAckUntilMs = now + 14000;
          debugLog("Sanitizer blinking OFF -> waiting for commit");
        } else if ((int32_t)(now - sanWaitOffMs) >= 0) {
          debugLog("goalSanitizer OFF commit timeout");
          goalSanitizer = -1;
          sanWaitOffMs = 0;
          goalRetries = 0;
          setBridgeError("timeout_sanitizer");
        }
        return;
      }
      if (sanWaitOffMs != 0) {
        // The OFF blink just ended. The first frame after the commit can still show the
        // sanitizer LED on; pressing now would re-arm 3H. Wait for the LED to drop first.
        if (sanOffSettleMs == 0) sanOffSettleMs = now + SAN_OFF_SETTLE_MS;
        if ((int32_t)(now - sanOffSettleMs) < 0) return;
        debugLog("Sanitizer still ON after OFF commit -> retrying");
      }
      sanWaitOffMs = 0;
      sanOffSettleMs = 0;
      if (isRfQuietWindow()) {
        if (goalRetries >= 8) {
          debugLog("goalSanitizer OFF timeout");
          goalSanitizer = -1;
          goalRetries = 0;
          setBridgeError("timeout_sanitizer");
        } else {
          sendButtonPress(BTN_SANITIZER);
          goalRetries++;
          uint32_t afterMs = millis();
          goalSanWaitAfterMs = lastBtnTxMs;
          goalNextActMs = afterMs + 750;
          goalSanWaitDeadlineMs = afterMs + 2800;
        }
      }
      return;
    }
    // wantOn: either generic ON (1) or exact hours (3, 5, 8)
    bool exactHrs = (goalSanitizer == 3 || goalSanitizer == 5 || goalSanitizer == 8);
    if (!exactHrs && spa.sanitizerOn) {
      goalSanitizer = -1;
      goalRetries = 0;
      clearBridgeErrorIf("timeout_sanitizer");
      return;
    }
    if (exactHrs && spa.sanitizerOn && spa.sanEditVal == goalSanitizer) {
      debugLog(String("Sanitizer set to ") + goalSanitizer + "h (committing)");
      proxyAckUntilMs = now + 12000;
      goalSanitizer = -1;
      goalRetries = 0;
      clearBridgeErrorIf("timeout_sanitizer");
      return;
    }
    if (exactHrs && spa.sanitizerOn && spa.sanEditVal < 0 && spa.sanHours == goalSanitizer && goalRetries > 0) {
      goalSanitizer = -1;
      goalRetries = 0;
      clearBridgeErrorIf("timeout_sanitizer");
      return;
    }
    if (isRfQuietWindow()) {
      if (goalRetries >= 8) {
        debugLog(String("goalSanitizer(") + goalSanitizer + ") timeout");
        goalSanitizer = -1;
        goalRetries = 0;
        setBridgeError("timeout_sanitizer");
      } else {
        sendButtonPress(BTN_SANITIZER);
        goalRetries++;
        uint32_t afterMs = millis();
        goalSanWaitAfterMs = lastBtnTxMs;
        goalNextActMs = afterMs + 750;
        goalSanWaitDeadlineMs = afterMs + 2800;
      }
    }
    return;
  }

  // 5. Filter goal
  if (goalFilter >= 0 && (int32_t)(now - goalNextActMs) >= 0) {
    bool want = (goalFilter == 1);
    if (want && !spa.powerOn) {
      goalPower = 1;
      goalRetries = 0;
      return;
    }
    if (!want && (spa.heaterHeating || spa.heaterStandby)) {
      debugLog("Cannot turn Filter OFF while Heater is ON");
      goalFilter = -1;
      goalRetries = 0;
      return;
    }
    if (spa.filterOn == want) {
      goalFilter = -1;
      goalRetries = 0;
      clearBridgeErrorIf("timeout_filter");
    } else if (isRfQuietWindow()) {
      if (goalRetries >= 6) {
        debugLog("goalFilter timeout");
        goalFilter = -1;
        goalRetries = 0;
        setBridgeError("timeout_filter");
      } else {
        sendButtonPress(BTN_FILTER);
        goalRetries++;
        goalNextActMs = millis() + 700;
      }
    }
    return;
  }

  // 6. Target temperature stepping goal
  if (goalTempC > 0 && (int32_t)(now - goalTempNextMs) >= 0) {
    // Wait for a post-press 0B 01 display frame (with >2.11s fallback deadline)
    bool gotFreshTemp0B01 = (spa.last0B01Ms != 0 && (int32_t)(spa.last0B01Ms - goalTempWaitAfterMs) > 0);
    if (goalTempWaitDeadlineMs != 0 && !gotFreshTemp0B01 &&
        (int32_t)(now - goalTempWaitDeadlineMs) < 0) {
      return;
    }
    goalTempWaitDeadlineMs = 0;

    if (!spa.powerOn) {
      goalPower = 1;
      goalRetries = 0;
      return;
    }
    if (spa.targetTempC == goalTempC) {
      debugLog(String("Reached target_temp=") + goalTempC);
      goalTempC = 0;
      goalTempSteps = 0;
      clearBridgeErrorIf("timeout_temp");
      clearBridgeErrorIf("target_temp_unknown");
      return;
    }
    if (spa.targetTempC == 0 && (goalTempSteps >= 3 || (goalTempSteps >= 1 && gotFreshTemp0B01 && spa.digitBlink))) {
      debugLog("goalTemp aborted: target_temp unknown (non-C display?)");
      goalTempC = 0;
      goalTempSteps = 0;
      setBridgeError("target_temp_unknown");
      return;
    }
    if (goalTempSteps >= 26) {
      debugLog(String("goalTemp timeout at cur=") + spa.targetTempC + " want=" + goalTempC);
      goalTempC = 0;
      goalTempSteps = 0;
      setBridgeError("timeout_temp");
      return;
    }
    if (!spa.digitBlink && !isRfQuietWindow()) return;

    uint16_t btn = BTN_TEMP_UP;
    if (spa.targetTempC > 0 && goalTempC < spa.targetTempC) {
      btn = BTN_TEMP_DOWN;
    }
    sendButtonPress(btn);
    goalTempSteps++;
    uint32_t afterMs = millis();
    goalTempWaitAfterMs = lastBtnTxMs;
    goalTempNextMs = afterMs + 340;
    goalTempWaitDeadlineMs = afterMs + 2800;
  }
}

#ifdef SPA_ENABLE_DEBUG_CMDS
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

static void handleRawTx(const String &hexArg) {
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
  debugLog(String("raw_tx [") + n + "] " + toHexStr(tx, n));
}
#endif

void onConnectionEstablished() {
  client.publish("IntexSpa/fw", FW_VERSION, true);
  client.publish("IntexSpa/ip", WiFi.localIP().toString(), true);
  client.publish("IntexSpa/lc12s_ver", lc12Version, true);
  client.publish("IntexSpa/rssi", String(WiFi.RSSI()), true);
  client.publish("IntexSpa/error", lastBridgeError, true);
  debugLog(String("connected fw=") + FW_VERSION + " ip=" + WiFi.localIP().toString() +
           " wch=" + WiFi.channel() + " rssi=" + WiFi.RSSI() +
           " ch=0x" + String(rfChannel, HEX) + " nid=0x" + String(rfNetId, HEX) +
           " ota=" + (otaEnabled ? "enabled" : "disabled"));

  publishState(true);

  client.subscribe("IntexSpa/cmd/hvac_mode", [](const String &p) {
    String v = p; v.trim(); v.toLowerCase();
    if (v == "heat" || v == "on" || v == "1") {
      goalHvacHeat = 1; goalRetries = 0; goalNextActMs = 0;
    } else if (v == "off" || v == "0") {
      goalHvacHeat = 0; goalRetries = 0; goalNextActMs = 0;
    }
    debugLog(String("cmd hvac_mode=") + v);
  });

  client.subscribe("IntexSpa/cmd/target_temp", [](const String &p) {
    int t = (int)round(p.toFloat());
    if (t >= 20 && t <= 40) {
      goalTempC = t;
      goalTempSteps = 0;
      goalTempNextMs = 0;
      goalTempWaitAfterMs = 0;
      goalTempWaitDeadlineMs = 0;
      goalRetries = 0;
      debugLog(String("cmd target_temp=") + t);
    }
  });

  client.subscribe("IntexSpa/cmd/power", [](const String &p) {
    String v = p; v.trim(); v.toUpperCase();
    if (v == "ON" || v == "1") {
      goalPower = 1;
      goalRetries = 0;
      goalNextActMs = 0;
    } else if (v == "OFF" || v == "0") {
      // Clear pending sub-goals so they cannot turn power back on after an explicit OFF
      clearSubGoals();
      goalPower = 0;
      goalRetries = 0;
      goalNextActMs = 0;
    }
    debugLog(String("cmd power=") + v);
  });

  client.subscribe("IntexSpa/cmd/filter", [](const String &p) {
    String v = p; v.trim(); v.toUpperCase();
    if (v == "ON" || v == "1") { goalFilter = 1; goalRetries = 0; goalNextActMs = 0; }
    else if (v == "OFF" || v == "0") { goalFilter = 0; goalRetries = 0; goalNextActMs = 0; }
    debugLog(String("cmd filter=") + v);
  });

  client.subscribe("IntexSpa/cmd/sanitizer", [](const String &p) {
    String v = p; v.trim(); v.toUpperCase();
    if (v == "3" || v == "3H") { goalSanitizer = 3; sanWaitOffMs = 0; sanOffSettleMs = 0; goalSanWaitDeadlineMs = 0; goalRetries = 0; goalNextActMs = 0; }
    else if (v == "5" || v == "5H") { goalSanitizer = 5; sanWaitOffMs = 0; sanOffSettleMs = 0; goalSanWaitDeadlineMs = 0; goalRetries = 0; goalNextActMs = 0; }
    else if (v == "8" || v == "8H") { goalSanitizer = 8; sanWaitOffMs = 0; sanOffSettleMs = 0; goalSanWaitDeadlineMs = 0; goalRetries = 0; goalNextActMs = 0; }
    else if (v == "ON" || v == "1") { goalSanitizer = 1; sanWaitOffMs = 0; sanOffSettleMs = 0; goalSanWaitDeadlineMs = 0; goalRetries = 0; goalNextActMs = 0; }
    else if (v == "OFF" || v == "0") { goalSanitizer = 0; sanWaitOffMs = 0; sanOffSettleMs = 0; goalSanWaitDeadlineMs = 0; goalRetries = 0; goalNextActMs = 0; }
    debugLog(String("cmd sanitizer=") + v);
  });

  client.subscribe("IntexSpa/cmd/bubbles", [](const String &p) {
    String v = p; v.trim(); v.toUpperCase();
    if (v == "ON" || v == "1") { goalBubbles = 1; goalRetries = 0; goalNextActMs = 0; }
    else if (v == "OFF" || v == "0") { goalBubbles = 0; goalRetries = 0; goalNextActMs = 0; }
    debugLog(String("cmd bubbles=") + v);
  });

  client.subscribe("IntexSpa/cmd/unlock", [](const String &p) {
    if (p == "1" || p == "ON") goalUnlock = true;
  });

  client.subscribe("IntexSpa/cmd/probe_unlock", [](const String &p) {
    if (p == "1" || p == "ON") goalProbeUnlock = true;
  });

  client.subscribe("IntexSpa/cmd/wake", [](const String &p) {
    if (p == "1" || p == "ON") pendingWake = true;
  });

  client.subscribe("IntexSpa/cmd/debug", [](const String &p) {
    debugRxEnabled = (p.toInt() != 0);
    debugLog(String("debugRx=") + (debugRxEnabled ? "1" : "0"));
  });

#ifdef SPA_ENABLE_DEBUG_CMDS
  client.subscribe("IntexSpa/cmd/raw_tx", [](const String &p) {
    pendingRawTx = p;
    hasPendingRawTx = true;
  });

  client.subscribe("IntexSpa/cmd/config", [](const String &p) {
    int sep = p.indexOf(':');
    if (sep <= 0) {
      debugLog("cmd/config ignored: expected <ch_hex>:<nid_hex>");
      return;
    }
    uint16_t chVal = 0, nidVal = 0;
    if (!parseHexU16(p.substring(0, sep), chVal) || chVal > 0x7F ||
        !parseHexU16(p.substring(sep + 1), nidVal)) {
      debugLog(String("cmd/config rejected invalid hex: ") + p);
      return;
    }
    pendingConfigCh = (uint8_t)chVal;
    pendingConfigNid = nidVal;
    hasPendingConfig = true;
  });
#endif

  client.subscribe("IntexSpa/cmd/restart", [](const String &p) {
    if (p == "1" || p == "reset") pendingRestart = true;
  });
}

void setup() {
  Serial.begin(115200);
  mySerial.begin(9600, SERIAL_8N1, PIN_RX2, PIN_TX2);

  pinMode(DO_SET, OUTPUT);
  pinMode(DO_CS, OUTPUT);
  pinMode(LED_SENSE_PIN, INPUT);

  digitalWrite(DO_CS, LOW);
  digitalWrite(DO_SET, HIGH);

  prefs.begin("spabridge", false);
  // Precedence: debug builds prefer NVS > DEFAULT (cmd/config available);
  // default builds prefer non-zero DEFAULT_* > NVS so secrets.h changes take effect.
#ifdef SPA_ENABLE_DEBUG_CMDS
  rfChannel     = prefs.getUChar("rf_ch", DEFAULT_CHANNEL) & 0x7F;
  rfNetId       = prefs.getUShort("rf_nid", DEFAULT_NETWORK_ID);
#else
  if (DEFAULT_CHANNEL != 0 || DEFAULT_NETWORK_ID != 0) {
    rfChannel   = DEFAULT_CHANNEL & 0x7F;
    rfNetId     = DEFAULT_NETWORK_ID;
  } else {
    rfChannel   = prefs.getUChar("rf_ch", DEFAULT_CHANNEL) & 0x7F;
    rfNetId     = prefs.getUShort("rf_nid", DEFAULT_NETWORK_ID);
  }
#endif
  unlockBtnCode = prefs.getUShort("unlock_btn", BTN_LOCK);

#ifdef USE_TTGO_DISPLAY
  tft.init();
  tft.setRotation(1);
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setTextSize(2);
  tft.setCursor(4, 4);
  tft.println("IntexSpa 2021");
  tft.printf("Ch:0x%02X ID:0x%04X\n", rfChannel, rfNetId);
#endif

  delay(200);
  lc12Version = queryLc12Version();
  lc12Ready = configureLc12(rfChannel, rfNetId);
#ifdef USE_TTGO_DISPLAY
  tft.setTextColor(lc12Ready ? TFT_GREEN : TFT_RED, TFT_BLACK);
  tft.println(lc12Ready ? "LC12s OK" : "LC12s FAIL");
#endif

  client.enableLastWillMessage("IntexSpa/availability", "offline", true);
  client.setMaxPacketSize(768);
  const char *otaPass = "" SPA_OTA_PASSWORD;
  if (otaPass[0] != '\0') {
    client.enableOTA(otaPass);
    otaEnabled = true;
  } else {
    Serial.println("ArduinoOTA disabled (SPA_OTA_PASSWORD empty)");
  }
}

void loop() {
  client.loop();
  pollSerialRx();

  // Execute deferred MQTT actions strictly from main loop (never mid-holdButton)
  if (pendingRestart) {
    pendingRestart = false;
    ESP.restart();
  }
#ifdef SPA_ENABLE_DEBUG_CMDS
  if (hasPendingConfig) {
    hasPendingConfig = false;
    rfChannel = pendingConfigCh;
    rfNetId = pendingConfigNid;
    prefs.putUChar("rf_ch", rfChannel);
    prefs.putUShort("rf_nid", rfNetId);
    lc12Ready = configureLc12(rfChannel, rfNetId);
    debugLog(String("reconfig ch=0x") + String(rfChannel, HEX) + " nid=0x" + String(rfNetId, HEX) +
             " ack=" + (lc12Ready ? "1" : "0"));
    publishState(true);
  }
#endif
  if (pendingWake) {
    pendingWake = false;
    wakeLinkIfAsleep();
  }
#ifdef SPA_ENABLE_DEBUG_CMDS
  if (hasPendingRawTx) {
    hasPendingRawTx = false;
    handleRawTx(pendingRawTx);
  }
#endif

  stepControlGoals();

  uint32_t now = millis();
  if (!spa.valid && client.isConnected() && now >= 4000 && (lastBootWakeMs == 0 || (now - lastBootWakeMs >= 30000))) {
    lastBootWakeMs = now;
    debugLog("Boot init: waking sleeping RF link to fetch initial state");
    wakeLinkIfAsleep();
  }
  if (spa.valid && lastPublishedAvail && (now - spa.lastRxMs >= RF_OFFLINE_MS)) {
    publishState(true);
  }
  if (spa.valid && client.isConnected() && (now - lastStatePubMs >= 60000)) {
    publishState(false);
  }
  if (client.isConnected() && (now - lastRssiPubMs >= 60000)) {
    lastRssiPubMs = now;
    client.publish("IntexSpa/rssi", String(WiFi.RSSI()), true);
  }

  drawLcd();
  delay(5);
}
