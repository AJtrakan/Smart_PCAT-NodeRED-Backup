// Pcat_Device02 - ESP32 เชื่อมต่อ MQTT
// broker: mqtt.aj-tay.com:1883   user: Pcat_device02
//
// ทำอะไรบ้าง
//   - ต่อ WiFi แล้วต่อ MQTT พร้อม auto-reconnect ทั้งสองชั้น
//   - แจ้งสถานะออนไลน์/ออฟไลน์ผ่าน LWT (retained)
//   - ย้ำว่ายังเชื่อมต่ออยู่ (heartbeat) ทุก 1 นาที ที่ topic status พร้อมรายละเอียดที่ topic state
//   - สั่ง On/Off ขา GPIO 21 และ 18 ผ่าน MQTT
//   - กันค้าง 3 ชั้น: hardware watchdog + รีเซ็ตเมื่อ WiFi ล่มนาน + รีเซ็ตเมื่อ MQTT ต่อไม่ได้นาน
//   - เข้าโหมด OTA ตามคำสั่ง MQTT แบบเดียวกับ Board1_TX_OTA
//
// คำสั่งที่รับ (payload: On / Off / Toggle หรือ 1 / 0)
//   Smart_PCAT/device02/cmd/out21    -> ขา 21
//   Smart_PCAT/device02/cmd/out18    -> ขา 18
//   Smart_PCAT/device02/cmd/all      -> ทั้งสองขาพร้อมกัน
//   Smart_PCAT/device02/cmd/status   -> สั่งให้รายงานสถานะทันที
//   Smart_PCAT/device02/cmd/ota      -> เข้าโหมดรับ OTA 5 นาที
//   Smart_PCAT/device02/cmd/restart  -> รีบูตบอร์ด
//
// ต้องลงไลบรารี PubSubClient (Nick O'Leary) ผ่าน Library Manager
//
// รหัสผ่านทั้งหมดอยู่ใน secrets.h ซึ่งไม่ถูกอัปขึ้น git
// ถ้ายังไม่มี ให้ก๊อป secrets.h.example เป็น secrets.h แล้วใส่ค่าจริง

#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoOTA.h>
#include <esp_task_wdt.h>
#include "secrets.h"

// ---------- WiFi ----------
const char* WIFI_SSID = SECRET_WIFI_SSID;
const char* WIFI_PASS = SECRET_WIFI_PASS;

// ---------- MQTT ----------
const char* MQTT_HOST = "mqtt.aj-tay.com";
const IPAddress MQTT_HOST_IP(61, 19, 114, 196);   // สำรองไว้เผื่อ DNS ของเราเตอร์ไม่ตอบ
const uint16_t MQTT_PORT = 1883;
const char* MQTT_USER = SECRET_MQTT_USER;
const char* MQTT_PASS = SECRET_MQTT_PASS;
const char* CLIENT_ID = "Pcat_device02";

// topic ทั้งหมดอิงชื่ออุปกรณ์ เปลี่ยนที่เดียวได้หมด
const char* TOPIC_STATUS = "Smart_PCAT/device02/status";   // ออนไลน์/ออฟไลน์ (retained)
const char* TOPIC_STATE  = "Smart_PCAT/device02/state";    // heartbeat + สถานะขาออก
const char* TOPIC_CMD    = "Smart_PCAT/device02/cmd/#";    // คำสั่งเข้ามา

// ---------- OTA ตามคำสั่ง ----------
const char* OTA_HOSTNAME = "pcat-device02";
const char* OTA_PASSWORD = SECRET_OTA_PASS;  // ต้องใส่ตอนอัปโหลด
const unsigned long OTA_WINDOW_MS = 300000;  // เปิดรับ 5 นาทีแล้วรีกลับโหมดปกติ

// ---------- ขาที่สั่งได้ ----------
// เพิ่มขาใหม่ได้โดยเติมแถวในตารางนี้ ที่เหลือทำงานตามเอง
struct Output {
  const char* name;      // ท้าย topic คำสั่ง และชื่อคีย์ใน JSON
  int pin;
  bool activeLow;        // โมดูลรีเลย์ส่วนใหญ่เป็น active-low ถ้าใช้ตัวนั้นให้ตั้ง true
  bool on;
};

Output outputs[] = {
  { "out21", 21, false, false },
  { "out18", 18, false, false },
};
const int OUTPUT_COUNT = sizeof(outputs) / sizeof(outputs[0]);

const int PIN_LED = 2;        // LED บนบอร์ด ติดเมื่อ MQTT ต่ออยู่

// ---------- จังหวะเวลาและการกันค้าง ----------
const unsigned long HEARTBEAT_MS   = 60000;    // ส่งสถานะตัวเองทุก 1 นาที
const unsigned long MQTT_RETRY_MS  = 5000;     // เว้นระยะก่อนลองต่อ broker ใหม่
const unsigned long WIFI_DEAD_MS   = 300000;   // WiFi ล่มเกิน 5 นาที -> รีบูต
const unsigned long MQTT_DEAD_MS   = 600000;   // ต่อ broker ไม่ได้เกิน 10 นาที -> รีบูต
const uint32_t      WDT_TIMEOUT_S  = 30;       // loop ค้างเกิน 30 วิ -> ฮาร์ดแวร์รีเซ็ต

WiFiClient net;
PubSubClient mqtt(net);

unsigned long lastHeartbeat = 0;
unsigned long lastMqttTry   = 0;
unsigned long wifiOkSince   = 0;   // เวลาล่าสุดที่ WiFi ยังดีอยู่
unsigned long mqttOkSince   = 0;   // เวลาล่าสุดที่ MQTT ยังต่ออยู่
uint32_t heartbeatCount = 0;
uint32_t mqttReconnects = 0;
uint32_t mqttFailStreak = 0;    // ต่อ broker ไม่ติดติดต่อกันกี่ครั้ง
bool usingHostIp = false;       // เปลี่ยนไปใช้ IP ตรงแล้วหรือยัง
volatile bool otaRequested = false;

// เรียกทุกครั้งที่วนรอบหรือระหว่างงานที่บล็อกนาน ไม่งั้น watchdog จะรีเซ็ตบอร์ด
inline void feedWatchdog() {
  esp_task_wdt_reset();
}

void setupWatchdog() {
  esp_task_wdt_config_t cfg = {
    .timeout_ms = WDT_TIMEOUT_S * 1000,
    .idle_core_mask = 0,
    .trigger_panic = true,
  };

  // core บางเวอร์ชัน init TWDT ไว้ให้แล้ว ถ้าซ้ำต้องใช้ reconfigure แทน
  esp_err_t err = esp_task_wdt_init(&cfg);
  if (err == ESP_ERR_INVALID_STATE) err = esp_task_wdt_reconfigure(&cfg);

  if (err == ESP_OK && esp_task_wdt_add(NULL) == ESP_OK) {
    Serial.printf("watchdog เปิดใช้งาน timeout %u วิ\n", WDT_TIMEOUT_S);
  } else {
    Serial.printf("ตั้ง watchdog ไม่สำเร็จ (err %d)\n", err);
  }
}

// สาเหตุการรีบูตครั้งล่าสุด ใช้ดูว่าค้างแล้วโดน watchdog เตะหรือเปล่า
const char* resetReasonText() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:  return "poweron";
    case ESP_RST_SW:       return "software";
    case ESP_RST_PANIC:    return "panic";
    case ESP_RST_INT_WDT:  return "int_wdt";
    case ESP_RST_TASK_WDT: return "task_wdt";
    case ESP_RST_WDT:      return "wdt";
    case ESP_RST_BROWNOUT: return "brownout";
    case ESP_RST_EXT:      return "external";
    default:               return "other";
  }
}

void restartBoard(const char* why) {
  Serial.printf("รีสตาร์ท: %s\n", why);
  if (mqtt.connected()) {
    mqtt.publish(TOPIC_STATUS, "restarting", true);
    mqtt.loop();
  }
  delay(200);
  ESP.restart();
}

void applyOutput(Output& o) {
  digitalWrite(o.pin, o.on != o.activeLow ? HIGH : LOW);
  Serial.printf("GPIO%-2d (%s) -> %s\n", o.pin, o.name, o.on ? "ON" : "OFF");
}

void setOutput(Output& o, bool on) {
  o.on = on;
  applyOutput(o);
}

void publishState() {
  // {"device":"...","out21":"On","out18":"Off","rssi":-58,"uptime":70,"heap":229996,
  //  "hb":7,"reconn":0,"reset":"poweron","ip":"192.168.88.246"}
  char payload[320];
  int len = snprintf(payload, sizeof(payload), "{\"device\":\"%s\"", CLIENT_ID);

  for (int i = 0; i < OUTPUT_COUNT; i++) {
    len += snprintf(payload + len, sizeof(payload) - len,
                    ",\"%s\":\"%s\"", outputs[i].name, outputs[i].on ? "On" : "Off");
  }

  snprintf(payload + len, sizeof(payload) - len,
           ",\"rssi\":%d,\"uptime\":%lu,\"heap\":%u,\"hb\":%u,\"reconn\":%u,"
           "\"reset\":\"%s\",\"ip\":\"%s\"}",
           WiFi.RSSI(), millis() / 1000, (unsigned)ESP.getFreeHeap(),
           heartbeatCount, mqttReconnects, resetReasonText(),
           WiFi.localIP().toString().c_str());

  mqtt.publish(TOPIC_STATE, payload);
  Serial.printf("ส่ง %s = %s\n", TOPIC_STATE, payload);
}

// แปลง payload เป็นคำสั่ง: 1 = เปิด, 0 = ปิด, -1 = สลับ, -2 = ไม่รู้จัก
int parseCommand(const String& v) {
  if (v.equalsIgnoreCase("On")  || v == "1" || v.equalsIgnoreCase("true"))  return 1;
  if (v.equalsIgnoreCase("Off") || v == "0" || v.equalsIgnoreCase("false")) return 0;
  if (v.equalsIgnoreCase("Toggle"))                                         return -1;
  return -2;
}

// payload ที่ได้มาไม่จบด้วย \0 ต้องคัดลอกออกมาเองก่อนใช้
void onMessage(char* topic, byte* payload, unsigned int len) {
  char msg[64];
  unsigned int n = len < sizeof(msg) - 1 ? len : sizeof(msg) - 1;
  memcpy(msg, payload, n);
  msg[n] = '\0';

  Serial.printf("รับ %s = %s\n", topic, msg);

  String t = String(topic);
  String key = t.substring(t.lastIndexOf('/') + 1);     // ส่วนท้าย topic คือชื่อคำสั่ง
  String value = String(msg);
  value.trim();

  if (key.equalsIgnoreCase("status")) {
    publishState();
    return;
  }

  if (key.equalsIgnoreCase("restart")) {
    restartBoard("คำสั่งจาก MQTT");
    return;
  }

  // เข้าโหมด OTA ต้องทำนอก callback ตั้งธงไว้ให้ loop จัดการ
  // (โหมด OTA บล็อกยาว 5 นาที ทำตรงนี้จะค้างอยู่ใน callback ของ PubSubClient)
  if (key.equalsIgnoreCase("ota")) {
    if (parseCommand(value) == 1) {
      Serial.println("รับคำสั่งเข้าโหมด OTA");
      otaRequested = true;
    }
    return;
  }

  int cmd = parseCommand(value);
  if (cmd == -2) {
    Serial.printf("คำสั่งไม่รู้จัก: %s\n", msg);
    return;
  }

  if (key.equalsIgnoreCase("all")) {
    for (int i = 0; i < OUTPUT_COUNT; i++) {
      setOutput(outputs[i], cmd == -1 ? !outputs[i].on : cmd == 1);
    }
    publishState();
    return;
  }

  for (int i = 0; i < OUTPUT_COUNT; i++) {
    if (key.equalsIgnoreCase(outputs[i].name)) {
      setOutput(outputs[i], cmd == -1 ? !outputs[i].on : cmd == 1);
      publishState();
      return;
    }
  }

  Serial.printf("ไม่มีขาชื่อ %s\n", key.c_str());
}

void connectWiFi() {
  if (WiFi.status() == WL_CONNECTED) return;

  Serial.printf("ต่อ WiFi %s ", WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);              // ปิด modem sleep กัน MQTT หลุดบ่อย
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  unsigned long deadline = millis() + 20000;
  while (WiFi.status() != WL_CONNECTED && millis() < deadline) {
    delay(500);
    feedWatchdog();                  // รอนานกว่า timeout ต้องป้อน watchdog ระหว่างรอ
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    wifiOkSince = millis();
    Serial.printf("WiFi ต่อแล้ว IP %s  RSSI %d\n", WiFi.localIP().toString().c_str(), WiFi.RSSI());
  } else {
    Serial.println("WiFi ต่อไม่ได้ - จะลองใหม่");
  }
}

// เข้าโหมด OTA: เปิดรับเฟิร์มแวร์ชั่วคราว แล้วรีกลับสู่โหมดปกติเสมอ
// ฟังก์ชันนี้ไม่คืนค่า - จบด้วย ESP.restart() ทุกทาง จะได้ไม่มีสภาพครึ่งๆ กลางๆ
void enterOtaMode() {
  Serial.println("\n=== เข้าโหมด OTA ===");

  // ปิดขาออกก่อน กันรีเลย์ค้างเปิดถ้าอัปเดตแล้วบอร์ดรีสตาร์ทกลางคัน
  for (int i = 0; i < OUTPUT_COUNT; i++) setOutput(outputs[i], false);

  if (mqtt.connected()) {
    mqtt.publish(TOPIC_STATUS, "ota", true);
    mqtt.loop();
    mqtt.disconnect();          // ปล่อยซ็อกเก็ตทิ้ง ไม่ให้แย่งเวลากับการรับเฟิร์มแวร์
  }
  digitalWrite(PIN_LED, LOW);

  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword(OTA_PASSWORD);

  ArduinoOTA.onStart([]()  { Serial.println("เริ่มรับเฟิร์มแวร์..."); });
  ArduinoOTA.onEnd([]()    { Serial.println("\nรับครบแล้ว กำลังรีสตาร์ท"); });
  ArduinoOTA.onProgress([](unsigned int p, unsigned int t) {
    feedWatchdog();             // ช่วงรับไฟล์บล็อกยาว ต้องป้อน watchdog เอง
    Serial.printf("\r  %u%%", t ? (p * 100) / t : 0);
  });
  ArduinoOTA.onError([](ota_error_t e) {
    Serial.printf("\nOTA ผิดพลาด code %u - รีสตาร์ท\n", e);
    delay(500);
    ESP.restart();
  });

  ArduinoOTA.begin();

  Serial.print("พร้อมรับ OTA ที่ IP ");
  Serial.println(WiFi.localIP());
  Serial.printf("hostname %s  รหัส %s\n", OTA_HOSTNAME, OTA_PASSWORD);
  Serial.printf("เปิดรับ %lu วินาที แล้วจะรีกลับโหมดปกติเอง\n", OTA_WINDOW_MS / 1000);

  unsigned long start = millis();
  while (millis() - start < OTA_WINDOW_MS) {
    ArduinoOTA.handle();
    feedWatchdog();
    digitalWrite(PIN_LED, (millis() / 250) % 2);   // ไฟกะพริบถี่ = อยู่ในโหมด OTA
    delay(5);
  }

  Serial.println("หมดเวลา OTA - กลับสู่โหมดปกติ");
  delay(200);
  ESP.restart();
}

// แยกว่าต่อ broker ไม่ได้เพราะ DNS หรือเพราะเส้นทางออกเน็ต แล้วเลือกทางที่ยังเดินได้
void diagnoseNetwork() {
  Serial.println("--- ตรวจเส้นทางเน็ตเวิร์ก ---");
  Serial.printf("IP %s  gateway %s  dns %s\n",
                WiFi.localIP().toString().c_str(),
                WiFi.gatewayIP().toString().c_str(),
                WiFi.dnsIP().toString().c_str());

  IPAddress resolved;
  int dnsOk = WiFi.hostByName(MQTT_HOST, resolved);
  feedWatchdog();
  Serial.printf("DNS %s -> %s\n", MQTT_HOST,
                dnsOk ? resolved.toString().c_str() : "ไม่ตอบ");

  // ลองเปิดซ็อกเก็ตไปที่ IP ตรงๆ ข้าม DNS ไปเลย
  WiFiClient probe;
  bool tcpOk = probe.connect(MQTT_HOST_IP, MQTT_PORT, 5000);
  probe.stop();
  feedWatchdog();
  Serial.printf("TCP -> %s:%u %s\n", MQTT_HOST_IP.toString().c_str(), MQTT_PORT,
                tcpOk ? "ติด" : "ไม่ติด");

  if (tcpOk) {
    // เน็ตออกได้ ปัญหาอยู่ที่การแปลงชื่อ - ใช้ IP ตรงไปเลยจนกว่าจะรีบูต
    Serial.println("สรุป: เส้นทางออกเน็ตปกติ ติดที่ DNS - สลับไปต่อด้วย IP ตรง");
    mqtt.setServer(MQTT_HOST_IP, MQTT_PORT);
    usingHostIp = true;
  } else {
    Serial.println("สรุป: ออกเน็ตไม่ได้เลย - ปัญหาอยู่ที่เราเตอร์หรือสัญญาณ 4G ไม่ใช่ที่บอร์ด");
  }
  Serial.println("-----------------------------");
}

bool connectMQTT() {
  Serial.printf("ต่อ MQTT %s:%u ... ", usingHostIp ? "61.19.114.196" : MQTT_HOST, MQTT_PORT);

  // LWT: ถ้าบอร์ดหลุดไปเอง broker จะประกาศ offline ให้แทน
  bool ok = mqtt.connect(CLIENT_ID, MQTT_USER, MQTT_PASS,
                         TOPIC_STATUS, 0, true, "offline");

  if (!ok) {
    // rc -2 = ต่อ TCP ไม่ได้ (เช็ค host/port), rc 4 = user/pass ผิด, rc 5 = ไม่ได้รับอนุญาต
    Serial.printf("ไม่สำเร็จ rc=%d\n", mqtt.state());
    digitalWrite(PIN_LED, LOW);
    mqttFailStreak++;

    // rc -2 บอกแค่ว่าเปิดซ็อกเก็ตไม่ได้ ไม่บอกว่าติดที่ DNS หรือติดที่เส้นทาง
    // พลาดสองครั้งติดเมื่อไหร่ก็แยกให้ดูทีเดียว แล้วสลับไปต่อด้วย IP ตรง
    if (mqttFailStreak == 2 && !usingHostIp) diagnoseNetwork();
    return false;
  }

  Serial.println("สำเร็จ");
  mqttFailStreak = 0;
  mqttOkSince = millis();
  mqttReconnects++;
  digitalWrite(PIN_LED, HIGH);
  mqtt.publish(TOPIC_STATUS, "online", true);
  mqtt.subscribe(TOPIC_CMD);
  Serial.printf("subscribe %s\n", TOPIC_CMD);
  publishState();
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println();
  Serial.printf("\n%s เริ่มทำงาน (รีบูตครั้งก่อน: %s)\n", CLIENT_ID, resetReasonText());

  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);

  for (int i = 0; i < OUTPUT_COUNT; i++) {
    pinMode(outputs[i].pin, OUTPUT);
    applyOutput(outputs[i]);        // เริ่มต้นปิดทุกขา
  }

  setupWatchdog();

  wifiOkSince = millis();
  mqttOkSince = millis();
  connectWiFi();

  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(onMessage);
  mqtt.setKeepAlive(30);
  mqtt.setBufferSize(512);
}

void loop() {
  feedWatchdog();

  if (WiFi.status() != WL_CONNECTED) {
    digitalWrite(PIN_LED, LOW);
    // ถ้าต่อ WiFi ไม่ติดนานเกินกำหนด แปลว่าสแตกน่าจะพัง รีบูตทิ้งเลย
    if (millis() - wifiOkSince >= WIFI_DEAD_MS) restartBoard("WiFi ล่มนานเกินกำหนด");
    connectWiFi();
    return;
  }
  wifiOkSince = millis();

  if (!mqtt.connected()) {
    digitalWrite(PIN_LED, LOW);
    if (millis() - mqttOkSince >= MQTT_DEAD_MS) restartBoard("ต่อ MQTT ไม่ได้นานเกินกำหนด");

    // เว้นระยะก่อนลองใหม่ ไม่งั้นจะยิงใส่ broker รัวๆ ตอนมันล่ม
    if (millis() - lastMqttTry >= MQTT_RETRY_MS) {
      lastMqttTry = millis();
      connectMQTT();
    }
    return;
  }
  mqttOkSince = millis();

  mqtt.loop();

  // เข้าโหมด OTA หลังจบรอบ loop ปกติ ฟังก์ชันนี้ไม่คืนค่า
  if (otaRequested) enterOtaMode();

  if (millis() - lastHeartbeat >= HEARTBEAT_MS) {
    lastHeartbeat = millis();
    heartbeatCount++;

    // ย้ำว่ายังเชื่อมต่ออยู่ทุก 1 นาที ถ้าบอร์ดหลุดไปเงียบๆ ค่านี้จะค้างแล้วรู้ทันที
    // (retained ไว้ ฝั่งที่ subscribe ทีหลังจะเห็นสถานะล่าสุดทันทีไม่ต้องรอรอบถัดไป)
    mqtt.publish(TOPIC_STATUS, "online", true);
    Serial.printf("ส่ง %s = online (ครั้งที่ %u)\n", TOPIC_STATUS, heartbeatCount);

    publishState();
  }
}
