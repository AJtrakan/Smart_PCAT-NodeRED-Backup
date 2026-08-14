#include <SPI.h>
#include <RadioLib.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoOTA.h>
#include "DHT.h"
#include "secrets.h"

// ---------- OTA ----------
// บอร์ดนี้เปิด WiFi ตลอดอยู่แล้ว จึงเปิดรับ OTA ได้ตลอดเวลา
// อัปเดตจากคอมได้โดยไม่ต้องเดินไปเสียบสาย USB อีก
const char* OTA_HOSTNAME = "pcat-board2";
const char* OTA_PASSWORD = OTA_PASS;      // ค่าจริงอยู่ใน secrets.h
bool otaStarted = false;
//#include <Wire.h>
//#include <Adafruit_GFX.h>
//#include <Adafruit_SH110X.h>
//#define SCREEN_WIDTH 64
//#define SCREEN_HEIGHT 128
//#define OLED_RESET -1
//Adafruit_SH1107 display = Adafruit_SH1107(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET, 1000000, 100000);

unsigned long ti = 0;

SX1280 radio = new Module(5, 21, 33, 22);
struct {
  byte H1 = 0x12;
  byte H2 = 0x34;
  uint16_t ID;
  int16_t data1;
  int16_t data2;
  int16_t data3;
  int16_t data4;
  int16_t data5;
  int16_t data6;
  int16_t data7;
  int16_t data8;
} data_sx1280;

// กำหนดรายละเอียด WiFi
const char* ssid = WIFI_SSID;
const char* password = WIFI_PASS;

// กำหนดรายละเอียด MQTT Broker
const char* mqtt_server = "mqtt.aj-tay.com";
// ทางสำรองเมื่อ DNS ใช้ไม่ได้ - เจอจริงตอนย้ายเราเตอร์ ต่อ broker ไม่ได้ทั้งที่เครือข่ายปกติ
// สลับใช้ทีละแบบในแต่ละครั้งที่ลองต่อ ถ้าชื่อโดเมนไม่ผ่านก็ยังมี IP ให้ใช้
const char* mqtt_server_ip = "61.19.114.196";
bool useMqttIp = false;
const int mqtt_port = 1883;             // พอร์ต MQTT
const char* mqtt_user = MQTT_USER;        // ค่าจริงอยู่ใน secrets.h
const char* mqtt_pass = MQTT_PASS;        // ค่าจริงอยู่ใน secrets.h

WiFiClient espClient;
PubSubClient client(espClient);

const int TX_EN = 13;
const int RX_EN = 32;

// แพ็กเก็ต ACK 6 ไบต์: 0x56 0x78 <ID> 'O' 'K' <สถานะรีเลย์ที่ต้องการ>
// ใช้หัวคนละชุดกับข้อมูล (0x12 0x34) จะได้ไม่ปนกัน
// ไบต์สุดท้ายทำให้โหนดปรับสถานะให้ตรงกันเองทุกรอบ แม้คำสั่งจะหลุดไป
const byte ACK_H1 = 0x56;
const byte ACK_H2 = 0x78;
const size_t ACK_LEN = 6;

// แพ็กเก็ตคำสั่ง 5 ไบต์: 0x9A 0xBC <ID> 'R' <0/1>
const byte CMD_H1 = 0x9A;
const byte CMD_H2 = 0xBC;
const size_t CMD_LEN = 5;

// รีเลย์ที่อยู่บนบอร์ด 1 (โหนด ID4) สั่งผ่าน MQTT topic Smart_PCAT/R_RELAY4
int relay4_want = 0;        // สถานะที่เราต้องการให้เป็น
bool relay4_cmd_pending = false;
// ต้องเท่ากับ RELAY_MIN_INTERVAL_MS ของบอร์ด 1 ไม่งั้นสองฝั่งจะไม่ตรงกัน
const unsigned long RELAY4_LOCK_MS = 10000;   // ต้องเท่ากับ RELAY_LOCKOUT_MS ของบอร์ด 1
unsigned long relay4_lock_until = 0;

bool ota4_cmd_pending = false;    // สั่งบอร์ด 1 เข้าโหมด OTA ผ่าน Smart_PCAT/R_OTA4
bool reboot4_cmd_pending = false; // สั่งบอร์ด 1 รีบูต ผ่าน Smart_PCAT/R_REBOOT4
bool reboot_self_pending = false; // รีบูตตัวเอง ผ่าน Smart_PCAT/R_REBOOT2

// ถ้าต่อ MQTT ไม่ได้ยาวนาน แปลว่าค้างในสภาพที่กู้เองไม่ได้แล้ว
// รีบูตดีกว่าปล่อยให้เกตเวย์เงียบไปเรื่อยๆ โดยไม่มีใครรู้
const unsigned long MQTT_DEAD_LIMIT_MS = 600000UL;   // 10 นาที
unsigned long lastMqttOk = 0;


// ใช้ผังขาเดียวกับบอร์ด 1 เพื่อให้สลับบอร์ดกันได้โดยไม่ต้องจำว่าตัวไหนต่อขาไหน
// ของเดิมสลับกันอยู่ (INPUT_1 = 39, INPUT_2 = 34)
const int INPUT_1 = 34;    // ขั้ว INPUT1 -> IN3
const int INPUT_2 = 39;    // ขั้ว INPUT2 -> IN4

// SW1/SW2 เดิมผูกกับขาคนละตัวกับผังใหม่ ต้องคงไว้ ไม่งั้นความหมายสลับกัน
// สวิตช์ตัวเดียวกันมีสองชื่อเรียก: GPIO39 = SW1 = IN4, GPIO34 = SW2 = IN3
const int SW1_PIN = 39;
const int SW2_PIN = 34;

// ตรวจขอบขาลง: กด 1 ครั้ง = สลับ 1 ครั้ง กดค้างไว้ก็นับครั้งเดียว
// ของเดิมดูแค่ว่าขาเป็น LOW ทำให้กดค้างแล้วสลับ On/Off รัวทุก 1 วินาที
// และใช้ delay(1000) ซึ่งบล็อก loop ทั้งวินาที ช่วงนั้นรับ LoRa ไม่ได้เลย
bool sw1Raw = false, sw2Raw = false;              // สถานะขาหลังกันเด้ง
unsigned long sw1Changed = 0, sw2Changed = 0;

// อ่านแบบเดียวกับบอร์ด 1: ตรวจขอบ + กันเด้ง แล้วเผยแพร่เฉพาะตอนเปลี่ยนจริง
// ต่างจากตรรกะเดิมด้านล่างที่ใช้ delay(1000) ซึ่งบล็อก loop ทั้งวินาที
const unsigned long IN_DEBOUNCE_MS = 50;
bool b2in1State = false, b2in2State = false;
bool b2in1Raw = false, b2in2Raw = false;
unsigned long b2in1Changed = 0, b2in2Changed = 0;
int b2in1Pub = -1, b2in2Pub = -1;   // -1 = ยังไม่เคยเผยแพร่

// GPIO25 เดิมเป็น INPUT_3 (สวิตช์) เปลี่ยนมาต่อ DHT22 แทน
#define DHTPIN 25
#define DHTTYPE DHT22
DHT dht(DHTPIN, DHTTYPE);

// DHT22 อ่านถี่กว่า 2 วินาทีไม่ได้ และห้ามใช้ delay ใน loop
// เพราะจะทำให้พลาดแพ็กเก็ต LoRa จึงจับเวลาด้วย millis แทน
const unsigned long DHT_INTERVAL_MS = 10000;
unsigned long lastDhtRead = 0;

// เผยแพร่เฉพาะตอนค่าขยับเกิน 0.5 เพื่อไม่ให้ MQTT เต็มไปด้วยค่าที่แทบไม่ต่างกัน
const float DHT_DEADBAND = 0.5;
float lastPubT = NAN;      // NAN = ยังไม่เคยเผยแพร่
float lastPubH = NAN;

// แต่ถ้าค่านิ่งนานเกินไป หน้าเว็บจะขึ้นเป็นสีเทาว่าโหนดเงียบ (ตัดที่ 2 นาที)
// จึงบังคับส่งซ้ำทุก 5 นาทีเพื่อยืนยันว่ายังมีชีวิตอยู่ ตั้งเป็น 0 ถ้าไม่ต้องการ
const unsigned long DHT_FORCE_MS = 300000;
unsigned long lastDhtPub = 0;

const int RELAY = 2;

int INPUT_1_State = 0;
int INPUT_2_State = 0;

int State_1 = 0;
int State_2 = 0;
// int State_3 = 0;
// int State_4 = 0;
int State_send = 0;





void setup() {
  pinMode(TX_EN, OUTPUT);
  pinMode(RX_EN, OUTPUT);
  pinMode(RELAY, OUTPUT);
  pinMode(INPUT_1, INPUT);
  pinMode(INPUT_2, INPUT);
  dht.begin();
  digitalWrite(TX_EN, LOW);
  digitalWrite(RX_EN, HIGH);
  digitalWrite(RELAY, LOW);  //ปกติ


  Serial.begin(115200);
  delay(250);

  // เริ่มวิทยุก่อน WiFi เสมอ
  // ของเดิมเรียก setup_wifi() ก่อน ถ้าเน็ตล่มจะค้างตรงนั้นจน radio.begin() ไม่ถูกเรียก
  // ทำให้รับ LoRa ไม่ได้เลยทั้งที่ LoRa ไม่ได้เกี่ยวกับเน็ต
  // SX1280 บางครั้งไม่ตอบตอนบูต (เจอจริงราว 2 ใน 3 ครั้ง) ต้องลองซ้ำ
  // ของเดิมเป็น while(true) ค้างถาวร ถ้าไฟตกแล้วบูตมาเจอจังหวะนี้ gateway จะตาย
  // จนกว่าจะมีคนไปกดรีเซ็ต จึงเปลี่ยนเป็นรีสตาร์ทตัวเองเพื่อให้กู้ได้เอง
  int state = RADIOLIB_ERR_UNKNOWN;
  for (int attempt = 1; attempt <= 5; attempt++) {
    Serial.printf("[SX1280] Initializing (ครั้งที่ %d) ... ", attempt);
    state = radio.begin(2400.0 + (1 * 7), 203.125, 9, 7);  //ch (x * 7)
    if (state == RADIOLIB_ERR_NONE) {
      Serial.println(F("success!"));
      break;
    }
    Serial.printf("failed, code %d\n", state);
    delay(500);
  }
  if (state != RADIOLIB_ERR_NONE) {
    Serial.println(F("วิทยุไม่ตอบ 5 ครั้ง - รีสตาร์ทเพื่อลองใหม่"));
    Serial.flush();
    delay(1000);
    ESP.restart();
  }
  radio.setDio1Action(setFlag);
  radio.startReceive();

  // เชื่อมต่อ WiFi (มี timeout ต่อไม่ได้ก็ทำงานต่อ แล้วค่อยลองใหม่ใน loop)
  setup_wifi();

  // กำหนดเซิร์ฟเวอร์ MQTT
  client.setServer(mqtt_server, mqtt_port);
  client.setCallback(callback);

  // ค่าเริ่มต้นของ PubSubClient คือ 256 ไบต์ ซึ่ง JSON ทั้งแพ็กเก็ตอาจไม่พอ
  // ถ้าไม่พอ publish จะคืน false เงียบๆ โดยไม่มี error ให้เห็น
  client.setBufferSize(512);

  // เริ่มนับเวลาตั้งแต่บูต ไม่ใช่รอให้ต่อ MQTT ติดก่อน
  // ของเดิมเช็ค lastMqttOk > 0 ทำให้ถ้าบูตมาแล้วไม่เคยต่อติดเลย จะไม่รีบูตกู้ตัวเอง
  // ซึ่งเกิดขึ้นจริงตอนย้ายเครือข่าย บอร์ดค้างรับ LoRa ได้แต่ส่ง MQTT ไม่ได้เป็นชั่วโมง
  lastMqttOk = millis();

  startOtaIfReady();

  //  display.begin(0x3C, true);
  //  display.clearDisplay();
  //  display.setRotation(1);
  //  display.setTextSize(2);
  //  display.setTextColor(SH110X_WHITE);

  //radio.setRfSwitchPins(33, 32); /////
}

//////////////////////////////////////////////////////
void setup_wifi() {
  delay(10);
  Serial.println();
  Serial.print("Connecting to ");
  Serial.println(ssid);

  WiFi.begin(ssid, password);

  // จำกัดเวลา 15 วินาที ต่อไม่ได้ก็ปล่อยผ่านเพื่อให้ LoRa ทำงานต่อได้
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) {
    delay(500);
    Serial.print(".");
  }

  Serial.println("");
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("WiFi connected");
    Serial.println("IP address: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("WiFi ต่อไม่ได้ - ทำงานเฉพาะ LoRa ไปก่อน แล้วลองใหม่เรื่อยๆ");
  }
}

void callback(char* topic, byte* message, unsigned int length) {
  Serial.print("Message arrived on topic: ");
  Serial.print(topic);
  Serial.print(". Message: ");

  String messageTemp = "";   // เดิมไม่ได้ประกาศตัวแปรนี้ ทำให้คอมไพล์ไม่ผ่าน

  for (int i = 0; i < length; i++) {
    Serial.print((char)message[i]);
    messageTemp += (char)message[i];
  }
  Serial.println();

  if (String(topic) == "Smart_PCAT/R_RELAY1") {
    if (messageTemp == "On") {
      State_1 = 1;
      Serial.println("Relay ON");
    } else if (messageTemp == "Off") {
      State_1 = 0;
      Serial.println("Relay OFF");
    }
  }
  // รีเลย์บนบอร์ด 1 - ไม่สั่ง LoRa ตรงนี้ ตั้งธงไว้ให้ loop ทำ
  // เพราะ callback นี้ถูกเรียกจากใน client.loop() การยิงวิทยุตรงนี้เสี่ยงชนจังหวะ
  if (String(topic) == "Smart_PCAT/R_RELAY4") {
    // ต้องล็อกที่นี่ด้วย ไม่ใช่แค่ที่บอร์ด 1
    // เพราะ relay4_want ถูกส่งไปกับ ACK ทุกรอบ ถ้าปล่อยให้เปลี่ยนตรงนี้
    // คำสั่งที่บอร์ด 1 ทิ้งไปแล้วจะกลับมามีผลอีกในรอบถัดไป
    if (millis() < relay4_lock_until) {
      Serial.print("อยู่ในช่วงหน่วงรีเลย์ - ทิ้งคำสั่ง ");
      Serial.println(messageTemp);
    } else if (messageTemp == "On" || messageTemp == "Off") {
      int want = (messageTemp == "On") ? 1 : 0;
      if (want != relay4_want) {
        relay4_want = want;
        relay4_cmd_pending = true;
        relay4_lock_until = millis() + RELAY4_LOCK_MS;
        Serial.print("รับคำสั่งรีเลย์บอร์ด 1: ");
        Serial.println(messageTemp);
      }
    }
  }
  // สั่งให้บอร์ด 1 เข้าโหมด OTA - บอร์ดนั้นปิด WiFi ไว้ประหยัดไฟ
  // จึงต้องปลุกผ่าน LoRa ก่อน แล้วมันจะเปิด WiFi ให้ 5 นาที
  if (String(topic) == "Smart_PCAT/R_OTA4") {
    if (messageTemp == "On") {
      ota4_cmd_pending = true;
      Serial.println("รับคำสั่ง: ให้บอร์ด 1 เข้าโหมด OTA");
    }
  }
  // สั่งรีบูตจากระยะไกล
  if (String(topic) == "Smart_PCAT/R_REBOOT4" && messageTemp == "On") {
    reboot4_cmd_pending = true;
    Serial.println("รับคำสั่ง: รีบูตบอร์ด 1");
  }
  if (String(topic) == "Smart_PCAT/R_REBOOT2" && messageTemp == "On") {
    reboot_self_pending = true;
    Serial.println("รับคำสั่ง: รีบูตบอร์ด 2 (ตัวเอง)");
  }
  if (String(topic) == "Smart_PCAT/R_RELAY2") {
    if (messageTemp == "On") {
      State_2 = 1;
      Serial.println("Relay ON");
    } else if (messageTemp == "Off") {
      State_2 = 0;
      Serial.println("Relay OFF");
    }
  }
}

// เปิดรับ OTA - เรียกได้ก็ต่อเมื่อ WiFi ต่อติดแล้ว
// ถ้าตอนบูต WiFi ยังไม่มา จะมาเริ่มให้ทีหลังใน loop เมื่อเน็ตกลับมา
void startOtaIfReady() {
  if (otaStarted || WiFi.status() != WL_CONNECTED) return;

  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword(OTA_PASSWORD);

  ArduinoOTA.onStart([]() {
    // หยุดวิทยุก่อน กัน SPI กับ WiFi แย่งเวลากันจนอัปเดตพังกลางคัน
    radio.standby();
    digitalWrite(TX_EN, LOW);
    digitalWrite(RX_EN, LOW);
    Serial.println("\nOTA: เริ่มรับเฟิร์มแวร์ (หยุดวิทยุชั่วคราว)");
  });
  ArduinoOTA.onEnd([]() { Serial.println("\nOTA: รับครบแล้ว กำลังรีสตาร์ท"); });
  ArduinoOTA.onProgress([](unsigned int p, unsigned int t) {
    Serial.printf("\rOTA: %u%%", (p * 100) / t);
  });
  ArduinoOTA.onError([](ota_error_t e) {
    // อัปเดตล้มเหลว รีสตาร์ทเพื่อกลับไปใช้เฟิร์มแวร์เดิมที่ยังอยู่ในอีก partition
    Serial.printf("\nOTA: ผิดพลาด code %u - รีสตาร์ท\n", e);
    delay(500);
    ESP.restart();
  });

  ArduinoOTA.begin();
  otaStarted = true;

  Serial.print("OTA พร้อมที่ ");
  Serial.print(WiFi.localIP());
  Serial.printf("  hostname %s\n", OTA_HOSTNAME);
}

// อ่านสวิตช์ของบอร์ด 2 แบบเดียวกับบอร์ด 1 (LOW = On)
// เผยแพร่เฉพาะตอนสถานะเปลี่ยนจริง ไม่ส่งซ้ำทุกรอบ
void pollBoard2Inputs() {
  unsigned long now = millis();

  bool r1 = (digitalRead(INPUT_1) == LOW);
  if (r1 != b2in1Raw) { b2in1Raw = r1; b2in1Changed = now; }
  else if (b2in1Raw != b2in1State && (now - b2in1Changed) >= IN_DEBOUNCE_MS) {
    b2in1State = b2in1Raw;
    Serial.printf(">>> IN3 (GPIO%d) = %s\n", INPUT_1, b2in1State ? "On" : "Off");
  }

  bool r2 = (digitalRead(INPUT_2) == LOW);
  if (r2 != b2in2Raw) { b2in2Raw = r2; b2in2Changed = now; }
  else if (b2in2Raw != b2in2State && (now - b2in2Changed) >= IN_DEBOUNCE_MS) {
    b2in2State = b2in2Raw;
    Serial.printf(">>> IN4 (GPIO%d) = %s\n", INPUT_2, b2in2State ? "On" : "Off");
  }

  // เผยแพร่เฉพาะตอนค่าต่างจากที่ส่งไปครั้งล่าสุด
  int v1 = b2in1State ? 1 : 0;
  if (v1 != b2in1Pub) {
    b2in1Pub = v1;
    client.publish("Smart_PCAT/IN3", v1 ? "On" : "Off", true);
  }
  int v2 = b2in2State ? 1 : 0;
  if (v2 != b2in2Pub) {
    b2in2Pub = v2;
    client.publish("Smart_PCAT/IN4", v2 ? "On" : "Off", true);
  }
}

// ลองต่อ MQTT แค่ครั้งเดียวต่อการเรียก และเว้นระยะ 5 วินาที
// ของเดิมเป็น while วนไม่รู้จบ ถ้า broker ล่มจะค้างจนรับ LoRa ไม่ได้
unsigned long lastReconnectAttempt = 0;

void reconnect() {
  if (millis() - lastReconnectAttempt < 5000) return;
  lastReconnectAttempt = millis();

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("WiFi หลุด - กำลังลองต่อใหม่");
    WiFi.reconnect();
    return;
  }

  // สลับระหว่างชื่อโดเมนกับ IP ทุกครั้งที่ลองใหม่
  useMqttIp = !useMqttIp;
  client.setServer(useMqttIp ? mqtt_server_ip : mqtt_server, mqtt_port);

  Serial.print("Attempting MQTT connection (");
  Serial.print(useMqttIp ? mqtt_server_ip : mqtt_server);
  Serial.print(")...");
  // ใช้ชื่อผู้ใช้และรหัสผ่านในการเชื่อมต่อ
  String cid = "PCAT_board2_" + WiFi.macAddress();
  cid.replace(":", "");
  if (client.connect(cid.c_str(), mqtt_user, mqtt_pass)) {
    Serial.println("connected");
    // Subscribe to a topic
    client.subscribe("Smart_PCAT/#");

    // แจ้ง IP ตัวเองแบบ retained ทุกครั้งที่ต่อติด จะได้ไม่ต้องเสียบสายหา IP
    String ip = WiFi.localIP().toString();
    client.publish("Smart_PCAT/board2/ip", ip.c_str(), true);
    client.publish("Smart_PCAT/board2/host", OTA_HOSTNAME, true);
    Serial.print("แจ้ง IP ขึ้น MQTT: ");
    Serial.println(ip);
  } else {
    Serial.print("failed, rc=");
    Serial.print(client.state());
    Serial.println(" try again in 5 seconds");
  }
}
/////////////////////////////////////////////////////


volatile bool receivedFlag = false;
void setFlag(void) {
  // we got a packet, set the flag
  receivedFlag = true;
}

// โมดูล E22 มีสวิตช์ RF แยกทิศทาง ต้องสลับขาทุกครั้งที่เปลี่ยนระหว่างส่งกับรับ
void rfTransmitMode() {
  digitalWrite(RX_EN, LOW);
  digitalWrite(TX_EN, HIGH);
}

void rfReceiveMode() {
  digitalWrite(TX_EN, LOW);
  digitalWrite(RX_EN, HIGH);
}

// ตอบ ACK กลับไปให้โหนดที่เพิ่งส่งข้อมูลมา
// ไม่เรียก startReceive ที่นี่ เพราะผู้เรียกทำต่อให้อยู่แล้ว
void sendAck(uint16_t id) {
  // ไบต์สุดท้ายพกสถานะรีเลย์ที่ต้องการไปด้วย (เฉพาะ ID4 ที่มีรีเลย์ให้สั่ง)
  byte want = (id == 4) ? (byte)relay4_want : 0;
  uint8_t ack[ACK_LEN] = {ACK_H1, ACK_H2, (byte)id, 'O', 'K', want};

  rfTransmitMode();
  int state = radio.transmit(ack, ACK_LEN);
  rfReceiveMode();

  Serial.print("   ตอบ ACK ไป ID");
  Serial.print(id);
  Serial.print(" : ");
  Serial.println(state == RADIOLIB_ERR_NONE ? "OK" : String(state));
}

// ยิงคำสั่งเปิดปิดรีเลย์ไปที่โหนด ID4 ทันทีที่มีคำสั่งเข้ามา
// ไม่ต้องรอรอบส่งข้อมูลของโหนด เพราะโหนดอยู่ในโหมดรับตลอดเวลาที่ว่าง
void sendRelayCommand() {
  uint8_t cmd[CMD_LEN] = {CMD_H1, CMD_H2, 4, 'R', (byte)relay4_want};

  rfTransmitMode();
  int state = radio.transmit(cmd, CMD_LEN);
  rfReceiveMode();
  radio.startReceive();

  Serial.print("ส่งคำสั่งรีเลย์ไปบอร์ด 1 : ");
  Serial.print(relay4_want ? "เปิด" : "ปิด");
  Serial.print(" -> ");
  Serial.println(state == RADIOLIB_ERR_NONE ? "OK" : String(state));
}

// สั่งบอร์ด 1 รีบูต (ชนิดคำสั่ง 'B')
void sendRebootCommand() {
  uint8_t cmd[CMD_LEN] = {CMD_H1, CMD_H2, 4, 'B', 1};

  rfTransmitMode();
  int state = radio.transmit(cmd, CMD_LEN);
  rfReceiveMode();
  radio.startReceive();

  Serial.print("ส่งคำสั่งรีบูตไปบอร์ด 1 -> ");
  Serial.println(state == RADIOLIB_ERR_NONE ? "OK" : String(state));
}

// สั่งบอร์ด 1 เข้าโหมด OTA (ชนิดคำสั่ง 'O')
void sendOtaCommand() {
  uint8_t cmd[CMD_LEN] = {CMD_H1, CMD_H2, 4, 'O', 1};

  rfTransmitMode();
  int state = radio.transmit(cmd, CMD_LEN);
  rfReceiveMode();
  radio.startReceive();

  Serial.print("ส่งคำสั่ง OTA ไปบอร์ด 1 -> ");
  Serial.println(state == RADIOLIB_ERR_NONE ? "OK" : String(state));
}

// อ่าน DHT22 ที่ GPIO25 ตามรอบเวลา แล้วส่งขึ้น MQTT
void readDHT22() {
  if (millis() - lastDhtRead < DHT_INTERVAL_MS) return;
  lastDhtRead = millis();

  float h = dht.readHumidity();
  float t = dht.readTemperature();

  if (isnan(h) || isnan(t)) {
    Serial.println("DHT22 (GPIO25) อ่านไม่ได้");
    return;
  }

  bool force = (lastDhtPub == 0) ||
               (DHT_FORCE_MS > 0 && (millis() - lastDhtPub >= DHT_FORCE_MS));
  bool tChanged = isnan(lastPubT) || fabs(t - lastPubT) > DHT_DEADBAND;
  bool hChanged = isnan(lastPubH) || fabs(h - lastPubH) > DHT_DEADBAND;

  if (!force && !tChanged && !hChanged) return;    // ค่านิ่ง ไม่ต้องส่ง

  Serial.print("DHT22 = ");
  Serial.print(t);
  Serial.print("C  ");
  Serial.print(h);
  Serial.print("%  -> ส่ง");
  if (force) Serial.print(" (ครบรอบยืนยัน)");
  Serial.println();

  String payload;
  if (force || tChanged) {
    payload = String(t, 2);
    client.publish("Smart_PCAT/DHT22_T", payload.c_str());
    lastPubT = t;
    delay(1);
  }
  if (force || hChanged) {
    payload = String(h, 2);
    client.publish("Smart_PCAT/DHT22_H", payload.c_str());
    lastPubH = h;
    delay(1);
  }
  lastDhtPub = millis();
}

void loop() {

  // รีสตาร์ททุก 24 ชั่วโมง (ของเดิมตั้งไว้ 12 ชั่วโมง = 43200000)
  ti = millis();
  if (ti >= 86400000UL) {
    Serial.println("ครบ 24 ชั่วโมง - รีสตาร์ท");
    Serial.flush();
    delay(200);
    ESP.restart();
  }

  startOtaIfReady();       // เผื่อ WiFi เพิ่งกลับมาหลังบูตแบบไม่มีเน็ต
  if (otaStarted) ArduinoOTA.handle();

  if (!client.connected()) {
    reconnect();
  }
  client.loop();


  // Example: publish a message to a topic
  //client.publish("esp32/test", "Hello from ESP32");
  //delay(2000);

  // อ่านจากขาเดิมของ SW1/SW2 ไม่ใช่ผังใหม่ เพื่อให้ตรรกะรีเลย์เดิมทำงานเหมือนก่อน
  INPUT_1_State = digitalRead(SW1_PIN);
  INPUT_2_State = digitalRead(SW2_PIN);

  pollBoard2Inputs();

  readDHT22();

  // มีคำสั่งรีเลย์ค้างอยู่ก็ยิงไปเลย ทำใน loop ไม่ใช่ใน MQTT callback
  if (relay4_cmd_pending) {
    relay4_cmd_pending = false;
    sendRelayCommand();
  }

  if (ota4_cmd_pending) {
    ota4_cmd_pending = false;
    sendOtaCommand();
  }

  if (reboot4_cmd_pending) {
    reboot4_cmd_pending = false;
    sendRebootCommand();
  }

  if (reboot_self_pending) {
    Serial.println("รีบูตตัวเองตามคำสั่ง");
    Serial.flush();
    delay(300);
    ESP.restart();
  }

  // เฝ้าดูตัวเอง - ถ้า MQTT ต่อไม่ได้เกินเวลาที่กำหนด ให้รีบูตกู้ตัวเอง
  if (client.connected()) {
    lastMqttOk = millis();
  } else if (lastMqttOk > 0 && (millis() - lastMqttOk) > MQTT_DEAD_LIMIT_MS) {
    Serial.println("MQTT หลุดเกิน 10 นาที - รีบูตเพื่อกู้ตัวเอง");
    Serial.flush();
    delay(500);
    ESP.restart();
  }

  String payload;

  ///////////////////////////////////////////รับสวิตซ์
  // กด 1 ครั้ง = สลับ 1 ครั้ง ไม่ว่าจะกดค้างนานแค่ไหน
  unsigned long swNow = millis();

  static bool sw1Stable = false;
  bool sw1Now = (INPUT_1_State == 0);           // LOW = กำลังกด
  if (sw1Now != sw1Raw) { sw1Raw = sw1Now; sw1Changed = swNow; }
  if (swNow - sw1Changed >= IN_DEBOUNCE_MS && sw1Stable != sw1Raw) {
    sw1Stable = sw1Raw;
    if (sw1Stable) {                            // ขอบขาลง = เพิ่งกด
      State_1 = State_1 ? 0 : 1;
      payload = State_1 ? "On" : "Off";
      client.publish("Smart_PCAT/SW1", payload.c_str());
      Serial.print("SW1 : ");
      Serial.println(State_1);
    }
  }

  static bool sw2Stable = false;
  bool sw2Now = (INPUT_2_State == 0);
  if (sw2Now != sw2Raw) { sw2Raw = sw2Now; sw2Changed = swNow; }
  if (swNow - sw2Changed >= IN_DEBOUNCE_MS && sw2Stable != sw2Raw) {
    sw2Stable = sw2Raw;
    if (sw2Stable) {
      State_2 = State_2 ? 0 : 1;
      payload = State_2 ? "On" : "Off";
      client.publish("Smart_PCAT/SW2", payload.c_str());
      Serial.print("SW2 : ");
      Serial.println(State_2);
    }
  }


  if (State_1 == 1 || State_2 == 1) {
    if (State_send == 0) {
      digitalWrite(RELAY, HIGH);
      payload = "On";
      State_send = 1;
      client.publish("Smart_PCAT/RELAY", payload.c_str());
    }
  }
  if (State_1 == 0 && State_2 == 0) {
    if (State_send == 1) {
      digitalWrite(RELAY, LOW);
      payload = "Off";
      State_send = 0;
      client.publish("Smart_PCAT/RELAY", payload.c_str());
    }
  }


  ///////////////////////////////////////////รับRF
  if (receivedFlag) {
    // reset flag

    receivedFlag = false;

    // อ่านตามความยาวจริง เพราะมีทั้งแพ็กเก็ตข้อมูล 20 ไบต์ และแพ็กเก็ตแจ้งสถานะ 4 ไบต์
    size_t plen = radio.getPacketLength();
    if (plen == 0 || plen > sizeof(data_sx1280)) plen = sizeof(data_sx1280);
    uint8_t str[sizeof(data_sx1280)];
    int state = radio.readData(str, plen);

    if (state == RADIOLIB_ERR_NONE) {
      // แพ็กเก็ตแจ้งสถานะจากโหนด เช่น ต่อ WiFi ไม่ได้ตอนจะทำ OTA
      if (plen >= 4 && str[0] == 0x3C && str[1] == 0x5A) {
        uint8_t nodeId = str[2];
        uint8_t code = str[3];
        const char* text = "unknown";
        if (code == 1) text = "ota_wifi_fail";
        else if (code == 2) text = "ota_timeout";

        char t[48];
        snprintf(t, sizeof(t), "Smart_PCAT/board%u/status", nodeId == 4 ? 1 : nodeId);
        client.publish(t, text, true);

        Serial.print("โหนด ");
        Serial.print(nodeId);
        Serial.print(" แจ้งสถานะ: ");
        Serial.println(text);
      }

      if (plen == sizeof(data_sx1280) && str[0] == 0x12 && str[1] == 0x34) {
        memcpy(&data_sx1280, str, sizeof(data_sx1280));
          // ตัวผ่าน: ไม่ตีความค่าใดๆ ส่งดิบทั้งแพ็กเก็ตเป็น JSON ก้อนเดียว
          // การแปลงค่า สเกล และตั้งชื่อ ย้ายไปทำที่ Node-RED ปลายทาง
          // เพิ่มโหนดใหม่หรือแก้สูตรแปลงค่า จึงไม่ต้องแฟลชบอร์ดนี้อีก
          char topic[40];
          snprintf(topic, sizeof(topic), "Smart_PCAT/lora/%u", data_sx1280.ID);

          // ส่งเป็นก้อนเดียวแทนการแยก 9 topic ทำให้ค่าทุกฟิลด์มาจากแพ็กเก็ตเดียวกันเสมอ
          char json[240];
          snprintf(json, sizeof(json),
                   "{\"id\":%u,\"data1\":%d,\"data2\":%d,\"data3\":%d,\"data4\":%d,"
                   "\"data5\":%d,\"data6\":%d,\"data7\":%d,\"data8\":%d,\"rssi\":%.1f}",
                   data_sx1280.ID,
                   data_sx1280.data1, data_sx1280.data2, data_sx1280.data3,
                   data_sx1280.data4, data_sx1280.data5, data_sx1280.data6,
                   data_sx1280.data7, data_sx1280.data8,
                   radio.getRSSI());

          client.publish(topic, json);

          Serial.print(topic);
          Serial.print(" -> ");
          Serial.println(json);

        // หน่วงสั้นๆ ให้ฝั่งส่งสลับมาเป็นโหมดรับทัน ก่อนยิง ACK กลับ
        delay(20);
        sendAck(data_sx1280.ID);

        delay(10);
      }
    }
    radio.startReceive();
  }
  delay(1);
}
