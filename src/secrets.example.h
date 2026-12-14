#pragma once

// Copy this file to src/secrets.h (gitignored) and fill in your values.
#define SPA_WIFI_SSID       "YourSSID"
#define SPA_WIFI_PASSWORD   "YourPassword"
#define SPA_MQTT_BROKER     "192.168.1.200"
#define SPA_MQTT_PORT       1883
#define SPA_MQTT_USER       "intex-spa"
#define SPA_MQTT_PASSWORD   "changeme"
#define SPA_OTA_PASSWORD    "intexspaOTA"

// Discovered LC12s RF Channel (0x00..0x7F) and Network ID (0x0000..0xFFFF).
// Can also be changed at runtime via MQTT: IntexSpa/cmd/config "<ch_hex>:<nid_hex>"
#define DEFAULT_CHANNEL     0x00
#define DEFAULT_NETWORK_ID  0x0000
