/*
 * THIS SOFTWARE IS PROVIDED "AS IS" AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL <COPYRIGHT HOLDER> BE LIABLE FOR ANY
 * DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
 * ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
 * SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 *   Pin connection (TTGO T-Display variant)
 *
 *                       LC12S     ESP (TTGO)
 *  ___________________
 * |                  o| GND       GND
 * |                  o| CS        GPIO27
 * |                  o| SET       GPIO26
 * |                  o| TX        GPIO25   (ESP Serial2 RX)
 * |                  o| RX        GPIO33   (ESP Serial2 TX)
 * |__________________o| VCC       3.3V
 *
 *   LC12s LED  -> GPIO32  (edge-count = PHY RF carrier activity)
 *   Tickle pad -> GPIO21  (foil on a capacitive spa button, keeps spa TXing)
*/

uint8_t test= 0x00;
uint8_t bestChannel = 0;
uint16_t bestCount = 0;
uint16_t passNum = 0;
uint32_t totalEdges = 0;     // lifetime LED edges seen on LED_SENSE_PIN
const uint16_t LISTEN_MS = 1500;        // sample window per channel
const uint16_t LOCK_THRESHOLD = 20;     // LED edges in LISTEN_MS to consider a hit
#define LED_SENSE_PIN 32                 // wire LC12s LED -> GPIO32
#define TICKLE_PIN 21                    // foil pad on a capacitive spa button -> GPIO21
#define TICKLE_HALF_PERIOD_MS 400        // toggle ~1.25Hz to mimic press/release



#if defined (__AVR__)
#include <SoftwareSerial.h>
SoftwareSerial mySerial(2, 4); // RX, TX
// Output defines
#define DO_SET    6
#define DO_CS     5
#elif defined (ESP32)
#define mySerial   Serial2
#define DO_SET    26
#define DO_CS     27
#include <TFT_eSPI.h>
TFT_eSPI tft = TFT_eSPI();

#include "EspMQTTClient.h"
EspMQTTClient client(
  "TheFrenchConnection-IoT",          // WiFi SSID
  "vHI2YN6ObQN6",                     // WiFi password
  "192.168.1.200",                    // MQTT broker
  "intex-spa",                        // MQTT user
  "FFxAG2ldGUZx50oO",                 // MQTT password
  "IntexSpaChSearch",                 // MQTT client name
  1883
);
unsigned long LastMqttPublish;
#define MQTT_PUBLISH_MS 3000
#define otaReady (client.isConnected())   // OTA is up whenever WiFi/MQTT is

// Required by EspMQTTClient. OTA is enabled in setup() via enableOTA();
// EspMQTTClient itself brings ArduinoOTA up on WiFi connect and services it
// inside client.loop(), so we don't manage ArduinoOTA.begin()/handle() here.
void onConnectionEstablished() {
  client.publish("IntexSpa/chsearch/online", "1", true);
}
#endif


void setup() {
  mySerial.begin(9600, SERIAL_8N1, 25, 33);
  Serial.begin(115200);

  pinMode(DO_SET, OUTPUT);        // SET
  pinMode(DO_CS, OUTPUT);        // CS - можно просто соединить с GND
  pinMode(LED_SENSE_PIN, INPUT);  // LC12s LED -> GPIO32, edge-count for RF carrier
  pinMode(TICKLE_PIN, OUTPUT);    // foil pad on capacitive button -> keep spa TXing
  digitalWrite(TICKLE_PIN, LOW);
  delay(1000);

  digitalWrite(DO_CS, LOW);     // притягиваем к массе
  digitalWrite(DO_SET, LOW);
  delay(100);

#if defined (ESP32)
  client.enableDebuggingMessages();  // print WiFi/MQTT/OTA connection sequence to serial
  client.enableOTA("intexspaOTA");   // ArduinoOTA via EspMQTTClient, pw intexspaOTA
  tft.init();
  tft.setRotation(1);
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setTextSize(2);
  tft.setCursor(0, 0);
  tft.println("LC12s probe...");
#endif

  // Diagnostic: query the LC12s firmware version. If the module is alive and
  // wired correctly we get bytes back. Zero bytes => bad wiring / dead module
  // and any channel-scan result is meaningless.
  querryversion();
  uint16_t verBytes = 0;
  uint32_t vdl = millis() + 1500;
  uint8_t vbuf[32]; uint8_t vn = 0;
  while ((int32_t)(millis() - vdl) < 0) {
    if (mySerial.available()) {
      uint8_t c = mySerial.read();
      if (vn < sizeof(vbuf)) vbuf[vn++] = c;
      verBytes++;
    }
  }
  Serial.print("LC12s version reply bytes: ");
  Serial.println(verBytes);
  Serial.print("  raw: ");
  for (uint8_t i = 0; i < vn; i++) { if (vbuf[i] < 0x10) Serial.print("0"); Serial.print(vbuf[i], HEX); Serial.print(" "); }
  Serial.println("");

#if defined (ESP32)
  tft.fillScreen(verBytes ? TFT_BLACK : TFT_RED);
  tft.setTextColor(TFT_WHITE, verBytes ? TFT_BLACK : TFT_RED);
  tft.setTextSize(2);
  tft.setCursor(0, 0);
  if (verBytes) {
    tft.printf("LC12s OK (%u b)\n", verBytes);
  } else {
    tft.println("LC12s NO REPLY");
    tft.println("check wiring!");
  }
  delay(3000);
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setCursor(0, 0);
  tft.println("Spa channel scan");
#endif


}

void loop() {
#if defined (ESP32)
  client.loop();   // services MQTT + ArduinoOTA (enabled via enableOTA)
#endif

  uint8_t ch = test;
  SetSettingsChannel(test++);

  // Sample the LC12s LED on LED_SENSE_PIN for LISTEN_MS, count edges.
  // The LED reflects PHY-level RF carrier activity (independent of the
  // configured network id), so the channel with the most edges is the
  // one the spa is transmitting on.
  uint16_t count = 0;
  int last = digitalRead(LED_SENSE_PIN);
  uint32_t deadline = millis() + LISTEN_MS;
  uint32_t nextTickle = millis() + TICKLE_HALF_PERIOD_MS;
  uint32_t nextService = millis() + 100;
  while ((int32_t)(millis() - deadline) < 0) {
    int now = digitalRead(LED_SENSE_PIN);
    if (now != last) {
      count++;
      totalEdges++;
      last = now;
    }
    // Toggle the capacitive-button tickle pad to keep the spa transmitting
    if ((int32_t)(millis() - nextTickle) >= 0) {
      digitalWrite(TICKLE_PIN, !digitalRead(TICKLE_PIN));
      nextTickle = millis() + TICKLE_HALF_PERIOD_MS;
    }
#if defined (ESP32)
    // Service MQTT/OTA during the long sample window so they don't starve.
    // (edge-counting continues; client.loop() is quick when idle)
    if ((int32_t)(millis() - nextService) >= 0) {
      client.loop();
      nextService = millis() + 100;
    }
#endif
    delayMicroseconds(200);   // ~5kHz sample rate, plenty for LED blink
  }
  int lvl = digitalRead(LED_SENSE_PIN);   // current GPIO32 level

  if (count > bestCount) {
    bestCount = count;
    bestChannel = ch;
  }

  Serial.print("Channel 0x");
  if (ch < 0x10) Serial.print("0");
  Serial.print(ch, HEX);
  Serial.print(" edges=");
  Serial.print(count);
  Serial.print(" best=0x");
  if (bestChannel < 0x10) Serial.print("0");
  Serial.print(bestChannel, HEX);
  Serial.print(" (");
  Serial.print(bestCount);
  Serial.print(") total=");
  Serial.print(totalEdges);
  Serial.print(" lvl=");
  Serial.println(lvl);

#if defined (ESP32)
  bool haveCandidate = (bestCount >= LOCK_THRESHOLD && passNum >= 1);

  tft.fillScreen(TFT_BLACK);

  // Header banner: green once we have a strong candidate, blue while searching
  tft.fillRect(0, 0, 240, 26, haveCandidate ? TFT_DARKGREEN : TFT_NAVY);
  tft.setTextColor(TFT_WHITE);
  tft.setTextSize(2);
  tft.setCursor(4, 5);
  tft.print(haveCandidate ? "CANDIDATE FOUND" : "Ch scan...");

  // Big best-channel readout
  tft.setTextColor(haveCandidate ? TFT_GREEN : TFT_WHITE, TFT_BLACK);
  tft.setTextSize(4);
  tft.setCursor(4, 32);
  tft.printf("0x%02X", bestChannel);
  tft.setTextSize(2);
  tft.setCursor(140, 44);
  tft.printf("(%u)", bestCount);

  // Live detail rows
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setTextSize(2);
  tft.setCursor(4, 76);
  tft.printf("Now:0x%02X e=%u\n", ch, count);
  tft.setCursor(4, 96);
  tft.printf("Tot:%lu L:%d P:%u\n", (unsigned long)totalEdges, lvl, passNum);
  tft.setCursor(4, 116);
  tft.setTextColor(client.isConnected() ? TFT_GREEN : TFT_RED, TFT_BLACK);
  tft.printf("MQTT:%s OTA:%s", client.isConnected() ? "OK" : "--", otaReady ? "OK" : "--");

  // Publish progress to MQTT periodically
  if (client.isConnected() && (millis() - LastMqttPublish > MQTT_PUBLISH_MS)) {
    LastMqttPublish = millis();
    char buf[16];
    sprintf(buf, "0x%02X", ch);          client.publish("IntexSpa/chsearch/current_ch", buf);
    client.publish("IntexSpa/chsearch/current_edges", String(count));
    sprintf(buf, "0x%02X", bestChannel);  client.publish("IntexSpa/chsearch/best_ch", buf);
    client.publish("IntexSpa/chsearch/best_edges", String(bestCount));
    client.publish("IntexSpa/chsearch/total_edges", String(totalEdges));
    client.publish("IntexSpa/chsearch/pass", String(passNum));
    client.publish("IntexSpa/chsearch/state", "scanning");
  }
#endif

  // Mark a strong candidate but DON'T halt — keep scanning so we can compare
  // across the full sweep, and so OTA/MQTT stay serviced for the next flash.
  if (bestCount >= LOCK_THRESHOLD && passNum >= 1) {
    Serial.print("Strong candidate channel 0x");
    if (bestChannel < 0x10) Serial.print("0");
    Serial.println(bestChannel, HEX);
#if defined (ESP32)
    if (client.isConnected()) {
      char buf[16];
      sprintf(buf, "0x%02X", bestChannel);
      client.publish("IntexSpa/chsearch/candidate_ch", buf, true);  // retained
    }
#endif
  }

  if (test == 0) passNum++;
}





void SetSettingsChannel(uint8_t channelid){
  byte Config[20];
  char res[5];


  Config[1]=0xAA;
  Config[2]=0x5A;

  //device ID
  Config[3]=0xB9;
  Config[4]=0x46;


//Network ID
  Config[5]=0x00;
  Config[6]=0X00;

  Config[7]=0x00;

  //RF Power
  Config[8]=0x03;

  Config[9]=0x00;

  // Baudrate
  Config[10]=0x04;

  Config[11]=0x00;
  //channel
  Config[12]=channelid;

  Config[13]=0x00;
  Config[14]=0x00;
  Config[15]=0x00;
  Config[16]=0x12;
  Config[17]=0x00;
  //reset checksum
  Config[18] =0x0;

  //calculate Checsum
  for(int i=1;i<17;i++){

    Config[18] =Config[18] +Config[i];
  }
/*
  Serial.print (F(" Config "));
  for(int i=1;i<19;i++){
    sprintf(&res[0],"%02X",Config[i]);
    Serial.print(res);
    Serial.print(F(" "));
  }
  Serial.println (F(""));
*/
  digitalWrite(DO_SET, LOW);
  delay(500);

  for(int i=1;i<19;i++){

    mySerial.write(Config[i]);
  }
 delay(1000);

 digitalWrite(DO_SET, HIGH);


}

void querryversion(){
  byte Config[20];
  char res[5];

  //byte checksum;
  Config[1]=0xAA;
  Config[2]=0x5D;
  Config[3]=0x00;
  Config[4]=0x00;
  Config[5]=0x00;
  Config[6]=0x00;
  Config[7]=0x00;
  Config[8]=0x00;
  Config[9]=0x00;
  Config[10]=0x00;
  Config[11]=0x00;
  Config[12]=0x00;
  Config[13]=0x00;
  Config[14]=0x00;
  Config[15]=0x00;
  Config[16]=0x00;
  Config[17]=0x00;
  Config[18] =0x07;

  Serial.print (F("Querry version "));
  for(int i=1;i<19;i++){
    sprintf(&res[0],"%02X",Config[i]);
    Serial.print(res);
    Serial.print(" ");
  }

  Serial.println (F(""));
  digitalWrite(DO_SET, LOW);
  delay(500);

  for(int i=1;i<19;i++){

    mySerial.write(Config[i]);
  }
 delay(1000);
 digitalWrite(DO_SET, HIGH);
}
