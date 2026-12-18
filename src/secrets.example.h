#pragma once

// Copy this file to src/secrets.h (gitignored) and fill in your values.
#define SPA_WIFI_SSID       "YourSSID"
#define SPA_WIFI_PASSWORD   "YourPassword"
#define SPA_MQTT_BROKER     "192.168.1.200"
#define SPA_MQTT_PORT       1883
#define SPA_MQTT_USER       "intex-spa"
#define SPA_MQTT_PASSWORD   "changeme"
// Leave empty (or comment out) to keep ArduinoOTA disabled; set a unique password to enable OTA.
// Must be a quoted string literal (e.g. -DSPA_OTA_PASSWORD='"pw"' if passed via platformio.ini).
#define SPA_OTA_PASSWORD    ""

// Discovered LC12s RF Channel (0x00..0x7F) and Network ID (0x0000..0xFFFF).
// Runtime MQTT reconfiguration (`cmd/config`) and raw TX (`cmd/raw_tx`) are disabled by default;
// define SPA_ENABLE_DEBUG_CMDS to enable them.
#define DEFAULT_CHANNEL     0x00
#define DEFAULT_NETWORK_ID  0x0000
