// บอร์ดที่ 1 (COM4) - ส่งค่าเซนเซอร์ + รับคำสั่งเปิดปิดรีเลย์ผ่าน LoRa
// บอร์ด: ESP32 wifi+4G+LoRa Smart-PCAT V.1.0 (T_PCIE_V1.2 + E22 / SX1280 2.4GHz)
//
// หนึ่งรอบ: อ่านเซนเซอร์ RS485 -> ส่งข้อมูล -> รอ ACK
// ระหว่างรอรอบถัดไปจะอยู่ในโหมดรับตลอด เพื่อรับคำสั่งรีเลย์ได้ทันที
//
// สถานะรีเลย์ถูกส่งกลับไปใน data4 ทุกรอบ ฝั่งบอร์ด 2 จึงรู้สถานะจริง
// ไม่ใช่แค่เดาจากคำสั่งที่ส่งไป

#include <SPI.h>
#include <RadioLib.h>
#include <WiFi.h>
#include <esp_bt.h>
#include <ArduinoOTA.h>
#include <PubSubClient.h>
#include "DHT.h"
#include "secrets.h"
#include "esp_sleep.h"
#include "driver/gpio.h"
#include "esp_system.h"

// เก็บสาเหตุการรีบูตครั้งล่าสุด แล้วส่งขึ้นไปกับข้อมูลใน data3
// จะได้รู้ว่าบอร์ดรีเพราะอะไร ไม่ต้องเดา - แยกได้ว่าไฟตก, watchdog, หรือสั่งรีเอง
int resetReasonCode = 0;

const char* resetReasonText(int r) {
  switch (r) {
    case ESP_RST_POWERON:   return "เปิดเครื่อง";
    case ESP_RST_EXT:       return "กดปุ่มรีเซ็ต";
    case ESP_RST_SW:        return "โปรแกรมสั่งรีเอง";
    case ESP_RST_PANIC:     return "โปรแกรมพัง (panic)";
    case ESP_RST_INT_WDT:   return "watchdog ระบบ";
    case ESP_RST_TASK_WDT:  return "watchdog งานค้าง";
    case ESP_RST_WDT:       return "watchdog อื่น";
    case ESP_RST_DEEPSLEEP: return "ตื่นจาก deep sleep";
    case ESP_RST_BROWNOUT:  return "ไฟตก (brownout)";
    case ESP_RST_SDIO:      return "SDIO";
    default:                return "ไม่ทราบ";
  }
}

// ---------- ประหยัดพลังงาน ----------
// บอร์ดนี้ใช้แบต 6V 12Ah จึงหลับแบบ light sleep ระหว่างรอบ
// ESP32 หลับเหลือราว 0.8mA แต่ SX1280 ยังเปิดรับอยู่ (~7mA) จึงยังรับคำสั่งได้ทันที
// ต่างจาก deep sleep ที่ประหยัดกว่ามากแต่จะรับวิทยุระหว่างหลับไม่ได้เลย
// false = ทำงานต่อเนื่อง ไม่หลับเลย (กินไฟราว 50mA แต่ตอบสนองเร็วที่สุด)
// true  = หลับระหว่างรอบ เหลือราว 8-10mA
const bool USE_LIGHT_SLEEP = false;

// ---------- DHT22 บนบอร์ด 1 ----------
// GPIO25 = ขั้ว INPUT3 บนแคร์ริเออร์ ซึ่งเป็นขา GPIO เต็มรูปแบบ ดึงสายลง LOW ได้
#define DHT1_PIN 25
#define DHT1_TYPE DHT22
DHT dht1(DHT1_PIN, DHT1_TYPE);

// ส่งค่าคูณ 100 เหมือนเซนเซอร์ RS485 เพื่อให้ปลายทางแปลงเหมือนกันหมด
// ถ้าอ่านไม่ได้จะส่ง INT16_MIN เป็นสัญญาณว่าค่าใช้ไม่ได้ ปลายทางจะได้ข้ามไป
const int16_t DHT_INVALID = -32768;

// ---------- OTA ตามคำสั่ง ----------
// บอร์ดนี้ปิด WiFi ไว้เพื่อประหยัดพลังงาน จะเปิดเฉพาะตอนสั่งอัปเดต
// สั่งจาก MQTT Smart_PCAT/R_OTA4 -> บอร์ด 2 -> คำสั่ง LoRa -> บอร์ดนี้
const char* ota_ssid = WIFI_SSID;
const char* ota_pass = WIFI_PASS;
const char* OTA_HOSTNAME = "pcat-board1";
const char* OTA_PASSWORD = OTA_PASS;         // ค่าจริงอยู่ใน secrets.h
const unsigned long OTA_WINDOW_MS = 300000;  // เปิดรับ 5 นาทีแล้วรีกลับโหมดปกติ

bool otaRequested = false;

// ตอนเข้าโหมด OTA จะแจ้ง IP ขึ้น MQTT แบบ retained
// เพราะ IP ของบอร์ดนี้โผล่มาเฉพาะช่วง 5 นาทีนั้น ถ้าไม่บันทึกไว้ก็หาไม่เจอ
const char* mqtt_server = "mqtt.aj-tay.com";
const int   mqtt_port = 1883;
const char* mqtt_user = MQTT_USER;
const char* mqtt_pass = MQTT_PASS;
WiFiClient otaWifiClient;
PubSubClient otaMqtt(otaWifiClient);

// ---------- LoRa (ยึดตาม PRO_melon.ino ไม่ใช่ silkscreen) ----------
const int E22_NSS  = 5;
const int E22_DIO1 = 21;
const int E22_RST  = 33;
const int E22_BUSY = 22;
const int TX_EN = 13;
const int RX_EN = 32;

const int E22_CH = 1;                   // CH1 -> 2400 + (1 * 7) = 2407.0 MHz
const uint16_t NODE_ID = 4;             // ID4

SX1280 radio = new Module(E22_NSS, E22_DIO1, E22_RST, E22_BUSY);

// ---------- รีเลย์ ----------
const int RELAY = 2;
bool relayState = false;                // สถานะจริงของหน้าสัมผัส
bool relayWant  = false;                // สถานะที่ถูกสั่งมา รอถึงเวลาจึงเปลี่ยนจริง

// สั่งแล้วรีเลย์ทำงานทันที จากนั้นล็อกไม่รับคำสั่งใหม่ตามเวลาที่ตั้งไว้
// กันอุปกรณ์ปลายทางเสียหายจากการสลับเปิดปิดรัวๆ (คอมเพรสเซอร์กับปั๊มเสียง่ายที่สุด)
// คำสั่งที่เข้ามาระหว่างล็อกจะถูกทิ้ง ไม่เก็บเข้าคิวไว้ทำทีหลัง
const unsigned long RELAY_LOCKOUT_MS = 10000;
unsigned long lastRelayChange = 0;
unsigned long relayLockUntil = 0;  // ระหว่างนี้ไม่รับคำสั่งใหม่ ทิ้งไปเลย
bool relayJustChanged = false;     // เพิ่งเปลี่ยนสถานะ ให้รีบส่งแจ้งกลับ

// ---------- อินพุต ----------
// ทั้งสองขาเป็น input-only (34-39) ใส่ pull-up ภายในไม่ได้ ต้องพึ่งวงจรบนแคร์ริเออร์
// ขั้ว INPUT3 (GPIO25) ยกให้ DHT22 ไปแล้ว ไม่ใช้เป็นสวิตช์อีก
const int INPUT_1 = 34;    // ขั้ว INPUT1 - input-only ไม่มี pull-up ในตัว
const int INPUT_2 = 39;    // ขั้ว INPUT2 - input-only เช่นกัน

// ใช้ convention เดียวกับ PRO_melon เดิม: ขาถูกดึงลง LOW = On
bool in1State = false;
bool in2State = false;

const unsigned long DEBOUNCE_MS = 50;
unsigned long in1Changed = 0;
unsigned long in2Changed = 0;
bool in1Raw = false;
bool in2Raw = false;

// กันกรณีสวิตช์สั่น ไม่ให้ยิงวิทยุถี่เกินไป
const unsigned long MIN_EVENT_GAP_MS = 1000;
unsigned long lastEventSend = 0;

// แพ็กเก็ตข้อมูล 20 ไบต์ ต้องตรงกับฝั่งรับทุกไบต์
struct {
  byte H1 = 0x12;
  byte H2 = 0x34;
  uint16_t ID;
  int16_t data1 = 0;
  int16_t data2 = 0;
  int16_t data3 = 0;
  int16_t data4 = 0;    // สถานะรีเลย์ 0/1
  int16_t data5 = 0;    // อินพุต 1 (GPIO34) 0/1
  int16_t data6 = 0;    // อินพุต 2 (GPIO39) 0/1
  int16_t data7 = 0;    // DHT22 อุณหภูมิ x100
  int16_t data8 = 0;    // DHT22 ความชื้น x100
} data_sx1280;

// ACK จากบอร์ด 2 = 6 ไบต์: 0x56 0x78 <ID> 'O' 'K' <สถานะรีเลย์ที่ต้องการ>
// ไบต์สุดท้ายทำให้สถานะกลับมาตรงกันเองทุกรอบ แม้แพ็กเก็ตคำสั่งจะหลุดไป
const byte ACK_H1 = 0x56;
const byte ACK_H2 = 0x78;
const size_t ACK_LEN = 6;

// คำสั่งจากบอร์ด 2 = 5 ไบต์: 0x9A 0xBC <ID> <ชนิด> <ค่า>
//   ชนิด 'R' = สั่งรีเลย์ (ค่า 0/1)
//   ชนิด 'O' = เข้าโหมด OTA (ค่า 1)
//   ชนิด 'B' = สั่งรีบูต (ค่า 1)
const byte CMD_H1 = 0x9A;
const byte CMD_H2 = 0xBC;
const size_t CMD_LEN = 5;

// แพ็กเก็ตแจ้งสถานะ 4 ไบต์: 0x3C 0x5A <ID> <รหัส>
// ใช้บอกเรื่องที่บอกทางอื่นไม่ได้ เช่น ต่อ WiFi ไม่สำเร็จตอนจะทำ OTA
// ซึ่งตอนนั้นไม่มี WiFi ให้ส่ง MQTT อยู่แล้ว จึงต้องฝากบอร์ด 2 ส่งต่อให้
const byte STAT_H1 = 0x3C;
const byte STAT_H2 = 0x5A;
const size_t STAT_LEN = 4;
const byte STAT_OTA_WIFI_FAIL = 1;
const byte STAT_OTA_TIMEOUT   = 2;

const unsigned long ACK_WAIT_MS = 2000;
const unsigned long SEND_INTERVAL_MS = 60000;   // อ่านเซนเซอร์ทุก 1 นาที

// ส่งเฉพาะตอนค่าขยับเกินเกณฑ์ รอบที่ค่านิ่งจะข้ามการส่งและการรอ ACK ไปเลย
// ซึ่งเป็นช่วงที่กินไฟมากที่สุดในหนึ่งรอบ (ตื่นรอได้ถึง 2 วินาที)
const float SEND_DEADBAND = 0.5;

// แต่ต้องส่งยืนยันเป็นระยะ ไม่งั้นปลายทางจะแยกไม่ออกระหว่าง "ค่านิ่ง" กับ "โหนดตาย"
const unsigned long KEEPALIVE_MS = 300000;      // 5 นาที
unsigned long lastActualSend = 0;

// ค่าที่ส่งไปครั้งล่าสุด ใช้เทียบว่าขยับเกินเกณฑ์หรือยัง
float lastSentTemp = NAN;
float lastSentHumi = NAN;
float lastSentDhtT = NAN;
float lastSentDhtH = NAN;

// รีสตาร์ททุก 24 ชั่วโมง ล้างสถานะที่อาจสะสมไว้นาน (heap แตกเป็นเสี่ยง, สแตกวิทยุค้าง)
// millis() เองล้นที่ราว 49.7 วัน แต่โค้ดนี้ใช้การลบเวลาซึ่งทนการล้นอยู่แล้ว
const unsigned long RESTART_AFTER_MS = 86400000UL;   // 24 ชม.

// ถ้าส่งแล้วไม่ได้ ACK ติดกันหลายรอบ แปลว่าลิงก์หรือวิทยุมีปัญหา
// รีบูตตัวเองเพื่อกู้ ดีกว่าปล่อยให้ส่งลมไปเรื่อยๆ โดยไม่มีใครรู้
// 10 รอบ = 10 นาที ที่รอบส่ง 1 นาที
const int ACK_FAIL_LIMIT = 10;
int ackFailStreak = 0;

// ---------- RS485 ----------
const int RS485_RX = 15;
const int RS485_TX = 14;
const uint8_t  SENSOR_ID = 0x01;
const uint32_t SENSOR_BAUD = 9600;
const uint16_t REG_TEMP = 6;
const uint16_t REG_HUMI = 7;

HardwareSerial RS485(1);

unsigned long lastSend = 0;

volatile bool receivedFlag = false;
void setFlag(void) {
  receivedFlag = true;
}

uint16_t modbusCRC(const uint8_t *buf, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= buf[i];
    for (int b = 0; b < 8; b++) {
      crc = (crc & 1) ? ((crc >> 1) ^ 0xA001) : (crc >> 1);
    }
  }
  return crc;
}

// เซนเซอร์ตัวนี้อ่านทีละ register เท่านั้น ถ้าขอทีเดียว 2 ตัวค่าที่สองจะเป็น 0
bool readRegister(uint16_t reg, uint16_t *out) {
  uint8_t req[8] = {SENSOR_ID, 0x03, highByte(reg), lowByte(reg), 0x00, 0x01};
  uint16_t crc = modbusCRC(req, 6);
  req[6] = lowByte(crc);
  req[7] = highByte(crc);

  while (RS485.available()) RS485.read();
  RS485.write(req, sizeof(req));
  RS485.flush();

  uint8_t resp[16];
  size_t n = 0;
  unsigned long deadline = millis() + 300;
  while (millis() < deadline && n < 7) {
    if (RS485.available()) {
      resp[n++] = RS485.read();
      deadline = millis() + 20;
    }
  }

  if (n < 7) return false;
  if (resp[0] != SENSOR_ID || resp[1] != 0x03 || resp[2] != 2) return false;
  if (word(resp[6], resp[5]) != modbusCRC(resp, 5)) return false;

  *out = word(resp[3], resp[4]);
  return true;
}

void rfTransmitMode() {
  digitalWrite(RX_EN, LOW);
  digitalWrite(TX_EN, HIGH);
}

void rfReceiveMode() {
  digitalWrite(TX_EN, LOW);
  digitalWrite(RX_EN, HIGH);
}

// อ่านอินพุตพร้อมกันเด้ง คืน true ถ้ามีขาไหนเปลี่ยนสถานะจริง
bool pollInputs() {
  bool changed = false;
  unsigned long now = millis();

  bool r39 = (digitalRead(INPUT_1) == LOW);   // LOW = On
  if (r39 != in1Raw) {
    in1Raw = r39;
    in1Changed = now;
  } else if (in1Raw != in1State && (now - in1Changed) >= DEBOUNCE_MS) {
    in1State = in1Raw;
    changed = true;
    Serial.printf(">>> อินพุต 1 (GPIO34) = %s\n", in1State ? "On" : "Off");
  }

  bool r25 = (digitalRead(INPUT_2) == LOW);
  if (r25 != in2Raw) {
    in2Raw = r25;
    in2Changed = now;
  } else if (in2Raw != in2State && (now - in2Changed) >= DEBOUNCE_MS) {
    in2State = in2Raw;
    changed = true;
    Serial.printf(">>> อินพุต 2 (GPIO39) = %s\n", in2State ? "On" : "Off");
  }

  return changed;
}

// รับคำสั่งรีเลย์
// ระหว่างช่วงหน่วงจะ "ทิ้ง" คำสั่งใหม่ ไม่ใช่เก็บเข้าคิวไว้ทำทีหลัง
// ถ้าเก็บเข้าคิว การกดเปิดแล้วปิดรัวๆ จะกลายเป็นเปิดแล้วปิดเองหลังครบเวลา
// ซึ่งอันตรายกว่าเดิม เพราะอุปกรณ์จะถูกสั่งงานตอนที่คนสั่งไม่ได้คาดหวังแล้ว
void requestRelay(bool on) {
  if (relayLockUntil != 0 && millis() < relayLockUntil) {
    Serial.printf(">>> ล็อกอยู่ เหลืออีก %lu วินาที - ทิ้งคำสั่ง %s\n",
                  (relayLockUntil - millis() + 999) / 1000, on ? "เปิด" : "ปิด");
    return;
  }
  if (on == relayWant) return;

  relayWant = on;
  Serial.printf(">>> รับคำสั่งรีเลย์ %s - ทำงานทันที\n", on ? "เปิด" : "ปิด");
}

// เปลี่ยนสถานะทันทีที่รับคำสั่ง แล้วเริ่มนับเวลาล็อกหลังจากนั้น
void applyRelayIfDue() {
  if (relayWant == relayState) return;

  relayState = relayWant;
  lastRelayChange = millis();
  relayLockUntil = millis() + RELAY_LOCKOUT_MS;   // ล็อกหลังอุปกรณ์ทำงานแล้ว
  digitalWrite(RELAY, relayState ? HIGH : LOW);
  Serial.printf(">>> รีเลย์เปลี่ยนเป็น %s แล้ว\n", relayState ? "เปิด" : "ปิด");

  // แจ้งกลับทันที ไม่รอรอบส่งถัดไป
  // ไม่งั้นหน้าเว็บจะยังขึ้นสถานะเก่าอีกได้ถึง 1 นาที ทั้งที่รีเลย์ทำงานไปแล้ว
  relayJustChanged = true;
}

// อ่านแพ็กเก็ตที่เข้ามาแล้วจัดการตามชนิด คืน true ถ้าเป็น ACK ของเรา
bool handlePacket() {
  size_t len = radio.getPacketLength();
  uint8_t buf[32];
  if (len == 0 || len > sizeof(buf)) {
    radio.startReceive();
    return false;
  }

  int state = radio.readData(buf, len);
  if (state != RADIOLIB_ERR_NONE) {
    radio.startReceive();
    return false;
  }

  // คำสั่งรีเลย์ - มาได้ทุกเมื่อระหว่างที่อยู่ในโหมดรับ
  if (len >= CMD_LEN && buf[0] == CMD_H1 && buf[1] == CMD_H2 &&
      buf[2] == (byte)NODE_ID && buf[3] == 'R') {
    requestRelay(buf[4] != 0);
    radio.startReceive();
    return false;
  }

  // คำสั่งเข้าโหมด OTA - ตั้งธงไว้ ไปทำใน loop ไม่ทำตรงนี้
  if (len >= CMD_LEN && buf[0] == CMD_H1 && buf[1] == CMD_H2 &&
      buf[2] == (byte)NODE_ID && buf[3] == 'O' && buf[4] != 0) {
    otaRequested = true;
    radio.startReceive();
    return false;
  }

  // คำสั่งรีบูตจากระยะไกล
  if (len >= CMD_LEN && buf[0] == CMD_H1 && buf[1] == CMD_H2 &&
      buf[2] == (byte)NODE_ID && buf[3] == 'B' && buf[4] != 0) {
    Serial.println(">>> ได้รับคำสั่งรีบูต");
    Serial.flush();
    delay(300);
    ESP.restart();
  }

  // ACK ตอบข้อมูลที่เพิ่งส่งไป ไบต์ท้ายพกสถานะรีเลย์ที่ควรเป็นมาด้วย
  if (len >= ACK_LEN && buf[0] == ACK_H1 && buf[1] == ACK_H2 &&
      buf[2] == (byte)NODE_ID && buf[3] == 'O' && buf[4] == 'K') {
    requestRelay(buf[5] != 0);
    return true;
  }

  radio.startReceive();
  return false;
}

bool waitForAck() {
  rfReceiveMode();
  receivedFlag = false;
  radio.startReceive();

  unsigned long deadline = millis() + ACK_WAIT_MS;
  while (millis() < deadline) {
    if (receivedFlag) {
      receivedFlag = false;
      if (handlePacket()) return true;
    }
    delay(1);
  }
  return false;
}

void sendCycle() {
  uint16_t rawTemp = 0, rawHumi = 0;
  bool okT = readRegister(REG_TEMP, &rawTemp);
  delay(50);
  bool okH = readRegister(REG_HUMI, &rawHumi);

  // อ่าน RS485 ไม่ได้ก็ยังต้องส่ง ไม่ใช่เงียบไปทั้งรอบ
  // ของเดิม return ตรงนี้ ทำให้ถ้าเซนเซอร์เสียหรือสายหลุด บอร์ดจะเงียบสนิทตลอดกาล
  // ทั้งที่ DHT22 อินพุต และรีเลย์ ยังทำงานได้ปกติและควรรายงานต่อไป
  if (!okT || !okH) {
    Serial.println("อ่าน RS485 ไม่สำเร็จ - ส่งเท่าที่มี");
  }

  // ฝั่งรับคูณ 0.01 กลับ จึงส่งค่า raw ไปตรงๆ (2531 -> 25.31 C)
  // ค่าที่อ่านไม่ได้ส่งเป็น -32768 ปลายทางจะข้ามไม่แสดง แทนที่จะแสดงเลขมั่ว
  data_sx1280.data1 = okT ? (int16_t)rawTemp : DHT_INVALID;
  data_sx1280.data2 = okH ? (int16_t)rawHumi : DHT_INVALID;
  data_sx1280.data3 = (int16_t)resetReasonCode;   // สาเหตุการรีบูตครั้งล่าสุด
  data_sx1280.data4 = relayState ? 1 : 0;
  data_sx1280.data5 = in1State ? 1 : 0;
  data_sx1280.data6 = in2State ? 1 : 0;

  // DHT22 อ่านครั้งเดียวต่อรอบส่ง (60 วินาที) ห่างกว่าขั้นต่ำ 2 วินาทีของเซนเซอร์อยู่มาก
  float dhtT = dht1.readTemperature();
  float dhtH = dht1.readHumidity();
  bool dhtOk = !isnan(dhtT) && !isnan(dhtH);
  data_sx1280.data7 = dhtOk ? (int16_t)lround(dhtT * 100) : DHT_INVALID;
  data_sx1280.data8 = dhtOk ? (int16_t)lround(dhtH * 100) : DHT_INVALID;

  // ---- ตัดสินใจว่าจะส่งหรือข้ามรอบนี้ ----
  float tempC = rawTemp / 100.0;
  float humiP = rawHumi / 100.0;

  bool changed = false;
  if (okT && (isnan(lastSentTemp) || fabs(tempC - lastSentTemp) > SEND_DEADBAND)) changed = true;
  if (okH && (isnan(lastSentHumi) || fabs(humiP - lastSentHumi) > SEND_DEADBAND)) changed = true;
  if (dhtOk) {
    if (isnan(lastSentDhtT) || fabs(dhtT - lastSentDhtT) > SEND_DEADBAND) changed = true;
    if (isnan(lastSentDhtH) || fabs(dhtH - lastSentDhtH) > SEND_DEADBAND) changed = true;
  }

  // สถานะรีเลย์กับสวิตช์เป็นเหตุการณ์ ไม่ใช่ค่าต่อเนื่อง ต้องส่งทันทีที่ต่างจากที่ส่งไป
  static int lastSentRelay = -1, lastSentIn1 = -1, lastSentIn2 = -1;
  if (data_sx1280.data4 != lastSentRelay) changed = true;
  if (data_sx1280.data5 != lastSentIn1)   changed = true;
  if (data_sx1280.data6 != lastSentIn2)   changed = true;

  // รอบแรกหลังบูตส่งเสมอ ไม่ต้องดู deadband จะได้รู้ทันทีว่าบอร์ดกลับมาแล้ว
  bool keepalive = (lastActualSend == 0) || (millis() - lastActualSend >= KEEPALIVE_MS);

  if (!changed && !keepalive) {
    Serial.printf("ค่านิ่ง (%.2fC %.2f%%) - ข้ามรอบนี้ ไม่ส่ง\n", tempC, humiP);
    return;
  }

  uint8_t buffers[sizeof(data_sx1280)];
  memcpy(buffers, &data_sx1280, sizeof(data_sx1280));

  rfTransmitMode();
  int state = radio.transmit(buffers, sizeof(data_sx1280));

  if (state == RADIOLIB_ERR_NONE) {
    lastActualSend = millis();
    if (okT) lastSentTemp = tempC;
    if (okH) lastSentHumi = humiP;
    if (dhtOk) { lastSentDhtT = dhtT; lastSentDhtH = dhtH; }
    lastSentRelay = data_sx1280.data4;
    lastSentIn1   = data_sx1280.data5;
    lastSentIn2   = data_sx1280.data6;
  }

  Serial.printf("%sRS485 %.2fC %.2f%% | DHT22 %s | relay=%s in1=%s in2=%s : %s",
                keepalive && !changed ? "ยืนยัน " : "ส่ง ",
                rawTemp / 100.0, rawHumi / 100.0,
                dhtOk ? (String(dhtT, 2) + "C " + String(dhtH, 2) + "%").c_str() : "อ่านไม่ได้",
                relayState ? "เปิด" : "ปิด",
                in1State ? "On" : "Off",
                in2State ? "On" : "Off",
                state == RADIOLIB_ERR_NONE ? "สำเร็จ" : String(state).c_str());

  if (state == RADIOLIB_ERR_NONE) {
    unsigned long t0 = millis();
    if (waitForAck()) {
      Serial.printf("   -> ได้ ACK: OK (%lu ms)\n", millis() - t0);
      ackFailStreak = 0;
    } else {
      ackFailStreak++;
      Serial.printf("   -> ไม่ได้รับ ACK (พลาดติดกัน %d/%d)\n", ackFailStreak, ACK_FAIL_LIMIT);
      if (ackFailStreak >= ACK_FAIL_LIMIT) {
        Serial.println("ไม่ได้ ACK ติดกันจนถึงขีดจำกัด - รีบูตเพื่อกู้ตัวเอง");
        Serial.flush();
        delay(500);
        ESP.restart();
      }
    }
  } else {
    Serial.println();
  }

  // กลับไปฟังคำสั่งต่อระหว่างรอรอบถัดไป
  rfReceiveMode();
  receivedFlag = false;
  radio.startReceive();
}

// เข้าโหมด OTA: เปิด WiFi ชั่วคราว รอรับเฟิร์มแวร์ แล้วรีกลับสู่โหมดปกติเสมอ
// ฟังก์ชันนี้ไม่คืนค่า จบด้วย ESP.restart() ทุกทาง จะได้ไม่ค้างในสภาพ WiFi เปิดถาวร
void sendStatus(byte code) {
  uint8_t pkt[STAT_LEN] = {STAT_H1, STAT_H2, (byte)NODE_ID, code};
  rfTransmitMode();
  radio.transmit(pkt, STAT_LEN);
  rfReceiveMode();
  radio.startReceive();
}

void enterOtaMode() {
  Serial.println("\n=== เข้าโหมด OTA ===");

  // ยังไม่ปิดวิทยุตอนนี้ เพราะถ้าต่อ WiFi ไม่ได้ต้องใช้ LoRa แจ้งกลับ
  setCpuFrequencyMhz(240);     // OTA ต้องการแบนด์วิดท์ ดันความถี่กลับเต็ม
  WiFi.mode(WIFI_STA);
  WiFi.begin(ota_ssid, ota_pass);

  Serial.printf("ต่อ WiFi %s ", ota_ssid);
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 30000) {
    Serial.print(".");
    delay(500);
  }
  Serial.println();

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("ต่อ WiFi ไม่ได้ - แจ้งกลับทาง LoRa แล้วกลับสู่โหมดปกติ");
    WiFi.mode(WIFI_OFF);
    delay(200);
    sendStatus(STAT_OTA_WIFI_FAIL);
    delay(500);
    ESP.restart();
  }

  // ต่อ WiFi ได้แล้วค่อยปิดวิทยุ กัน SPI กับ WiFi แย่งเวลากันจนอัปเดตพัง
  radio.standby();
  digitalWrite(TX_EN, LOW);
  digitalWrite(RX_EN, LOW);

  // แจ้ง IP ขึ้น MQTT ก่อน จะได้รู้ว่าต้องอัปโหลดไปที่ไหน
  // retained = true ทำให้ค่าค้างบน broker อ่านได้ตลอดแม้บอร์ดออกจากโหมด OTA ไปแล้ว
  otaMqtt.setServer(mqtt_server, mqtt_port);
  if (otaMqtt.connect("board1_ota", mqtt_user, mqtt_pass)) {
    String ip = WiFi.localIP().toString();
    otaMqtt.publish("Smart_PCAT/board1/ip", ip.c_str(), true);
    otaMqtt.publish("Smart_PCAT/board1/mode", "OTA", true);
    otaMqtt.loop();
    delay(200);
    otaMqtt.disconnect();
    Serial.println("แจ้ง IP ขึ้น MQTT แล้ว");
  } else {
    Serial.println("ต่อ MQTT เพื่อแจ้ง IP ไม่ได้ - ทำ OTA ต่อได้ตามปกติ");
  }

  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword(OTA_PASSWORD);
  ArduinoOTA.onStart([]()   { Serial.println("เริ่มรับเฟิร์มแวร์..."); });
  ArduinoOTA.onEnd([]()     { Serial.println("\nรับครบแล้ว กำลังรีสตาร์ท"); });
  ArduinoOTA.onProgress([](unsigned int p, unsigned int t) {
    Serial.printf("\r  %u%%", (p * 100) / t);
  });
  ArduinoOTA.onError([](ota_error_t e) {
    Serial.printf("\nOTA ผิดพลาด code %u - รีสตาร์ท\n", e);
    delay(500);
    ESP.restart();
  });
  ArduinoOTA.begin();

  Serial.print("พร้อมรับ OTA ที่ ");
  Serial.println(WiFi.localIP());
  Serial.printf("hostname %s  เปิดรับ %lu วินาที\n", OTA_HOSTNAME, OTA_WINDOW_MS / 1000);

  unsigned long start = millis();
  while (millis() - start < OTA_WINDOW_MS) {
    ArduinoOTA.handle();
    delay(5);
  }

  Serial.println("หมดเวลา OTA - กลับสู่โหมดปกติ");
  delay(200);
  ESP.restart();
}

void setup() {
  // บอร์ดนี้ไม่ใช้ WiFi และ Bluetooth เลย ปิดทิ้งเพื่อประหยัดพลังงาน
  // ต้องปิดก่อนเริ่มอย่างอื่น จะได้ไม่มีจังหวะที่โมเด็มถูกปลุกขึ้นมาโดยเปล่าประโยชน์
  WiFi.mode(WIFI_OFF);
  WiFi.disconnect(true);
  btStop();

  // งานบนบอร์ดนี้มีแค่อ่าน Modbus กับยิงวิทยุ ไม่ต้องใช้ 240 MHz
  setCpuFrequencyMhz(80);

  Serial.begin(115200);
  delay(300);
  Serial.println();
  Serial.printf("บอร์ดที่ 1 (ตัวส่ง) - CH%d ID%u\n", E22_CH, NODE_ID);

  resetReasonCode = (int)esp_reset_reason();
  Serial.printf("สาเหตุการรีบูตครั้งล่าสุด: %s (รหัส %d)\n",
                resetReasonText(resetReasonCode), resetReasonCode);
  Serial.printf("WiFi/BT ปิด, CPU %lu MHz\n", getCpuFrequencyMhz());

  pinMode(TX_EN, OUTPUT);
  pinMode(RX_EN, OUTPUT);
  rfReceiveMode();

  pinMode(RELAY, OUTPUT);
  digitalWrite(RELAY, LOW);

  pinMode(INPUT_1, INPUT);
  pinMode(INPUT_2, INPUT);
  in1Raw = in1State = (digitalRead(INPUT_1) == LOW);
  in2Raw = in2State = (digitalRead(INPUT_2) == LOW);

  RS485.begin(SENSOR_BAUD, SERIAL_8N1, RS485_RX, RS485_TX);
  RS485.setTimeout(100);

  // เปิด pull-up ภายในที่ขา DATA ของ DHT22
  // ในตัวมีราว 45k ซึ่งอ่อนกว่าที่สเปคแนะนำ (4.7k-10k) ถ้าสายยาวอาจไม่พอ
  // ต้องตั้งก่อน dht1.begin() เพราะไลบรารีจะตั้งขาเป็น INPUT ทับทีหลัง
  pinMode(DHT1_PIN, INPUT_PULLUP);
  dht1.begin();

  // SX1280 บางครั้งไม่ตอบตอนบูต ต้องลองซ้ำ
  // เดิมเป็น while(true) ค้างถาวร ซึ่งอันตรายมากกับบอร์ดที่จะไปวางในแปลง
  // ไม่มีใครไปกดรีเซ็ตให้ จึงเปลี่ยนเป็นรีสตาร์ทตัวเองเพื่อกู้ได้เอง
  int state = RADIOLIB_ERR_UNKNOWN;
  for (int attempt = 1; attempt <= 5; attempt++) {
    Serial.printf("[SX1280] Initializing (ครั้งที่ %d) ... ", attempt);
    state = radio.begin(2400.0 + (E22_CH * 7), 203.125, 9, 7);
    if (state == RADIOLIB_ERR_NONE) {
      Serial.println("success!");
      break;
    }
    Serial.printf("failed, code %d\n", state);
    delay(500);
  }
  if (state != RADIOLIB_ERR_NONE) {
    Serial.println("วิทยุไม่ตอบ 5 ครั้ง - รีสตาร์ทเพื่อลองใหม่");
    Serial.flush();
    delay(1000);
    ESP.restart();
  }
  radio.setDio1Action(setFlag);

  data_sx1280.ID = NODE_ID;
  delay(1000);      // รอเซนเซอร์ตั้งตัว

  radio.startReceive();
  lastSend = millis() - SEND_INTERVAL_MS;   // ส่งรอบแรกทันที
}

// หลับแบบเบา ตื่นได้ 4 ทาง: ครบเวลา, วิทยุรับแพ็กเก็ต, สวิตช์ 1, สวิตช์ 2
void lightSleepFor(unsigned long ms) {
  if (!USE_LIGHT_SLEEP || ms < 200) {
    delay(ms < 5 ? 5 : ms);
    return;
  }

  esp_sleep_enable_timer_wakeup((uint64_t)ms * 1000ULL);

  // DIO1 ขึ้น HIGH เมื่อวิทยุรับแพ็กเก็ตได้ ใช้เป็นตัวปลุก
  gpio_wakeup_enable((gpio_num_t)E22_DIO1, GPIO_INTR_HIGH_LEVEL);

  // สวิตช์: ตั้งระดับที่ปลุกให้ตรงข้ามกับสถานะปัจจุบันเสมอ
  // ถ้าตั้งตายตัวเป็น LOW แล้วสวิตช์ถูกกดค้างไว้ จะปลุกวนไม่หยุดจนไม่ได้หลับเลย
  gpio_wakeup_enable((gpio_num_t)INPUT_1,
                     digitalRead(INPUT_1) ? GPIO_INTR_LOW_LEVEL : GPIO_INTR_HIGH_LEVEL);
  gpio_wakeup_enable((gpio_num_t)INPUT_2,
                     digitalRead(INPUT_2) ? GPIO_INTR_LOW_LEVEL : GPIO_INTR_HIGH_LEVEL);

  esp_sleep_enable_gpio_wakeup();

  Serial.flush();               // ให้ข้อความออกครบก่อน UART ถูกปิด
  esp_light_sleep_start();      // หลับตรงนี้ ตื่นแล้วโค้ดเดินต่อบรรทัดถัดไป

  gpio_wakeup_disable((gpio_num_t)E22_DIO1);
  gpio_wakeup_disable((gpio_num_t)INPUT_1);
  gpio_wakeup_disable((gpio_num_t)INPUT_2);
}

// คำนวณว่าจะหลับได้นานแค่ไหน โดยไม่พลาดงานที่นัดไว้
unsigned long sleepBudget() {
  unsigned long now = millis();

  unsigned long untilSend = (now - lastSend >= SEND_INTERVAL_MS)
                            ? 0 : SEND_INTERVAL_MS - (now - lastSend);

  // ถ้ามีรีเลย์รอเปลี่ยนสถานะ ต้องตื่นมาทำให้ตรงเวลา ห้ามหลับข้าม
  // รีเลย์เปลี่ยนทันทีที่รับคำสั่ง ไม่มีนัดล่วงหน้าให้ต้องตื่นมาทำ
  unsigned long untilRelay = (relayWant != relayState) ? 0 : 0xFFFFFFFF;

  unsigned long budget = untilSend < untilRelay ? untilSend : untilRelay;
  if (budget > 5000) budget = 5000;   // ตื่นมาไล่อ่านสวิตช์เป็นระยะ กันพลาดจังหวะเด้ง
  return budget;
}

void loop() {
  // รีสตาร์ทตามกำหนด ทำหลังส่งข้อมูลเสร็จเสมอ ไม่ตัดกลางคันขณะยิงวิทยุ
  if (millis() >= RESTART_AFTER_MS) {
    Serial.println("ครบ 24 ชั่วโมง - รีสตาร์ท");
    Serial.flush();
    delay(200);
    ESP.restart();
  }

  // ระหว่างรอรอบส่งถัดไป อยู่ในโหมดรับตลอด คำสั่งรีเลย์จึงมาถึงได้ทันที
  if (receivedFlag) {
    receivedFlag = false;
    handlePacket();
  }

  if (otaRequested) {
    otaRequested = false;
    enterOtaMode();          // ไม่คืนค่า จบด้วยการรีสตาร์ทเสมอ
  }

  applyRelayIfDue();         // เปลี่ยนสถานะรีเลย์เมื่อพ้นเวลาหน่วง

  // อินพุตเป็นเหตุการณ์ ไม่ใช่ค่าที่ค่อยๆ เปลี่ยน จึงส่งทันทีที่เปลี่ยน
  // ไม่ต้องรอครบรอบ 30 วินาที
  bool inputChanged = pollInputs();
  if ((inputChanged || relayJustChanged) && (millis() - lastEventSend >= MIN_EVENT_GAP_MS)) {
    lastEventSend = millis();
    lastSend = millis();
    Serial.println(relayJustChanged ? "รีเลย์เปลี่ยน - ส่งทันที" : "อินพุตเปลี่ยน - ส่งทันที");
    relayJustChanged = false;
    sendCycle();
  }

  if (millis() - lastSend >= SEND_INTERVAL_MS) {
    lastSend = millis();
    sendCycle();
  }

  if (USE_LIGHT_SLEEP) {
    // หลับจนกว่าจะถึงงานถัดไป หรือจนกว่าจะมีอะไรมาปลุก
    lightSleepFor(sleepBudget());
  } else {
    // ทำงานต่อเนื่อง วนถี่ๆ เพื่อให้รับคำสั่งและอ่านสวิตช์ได้ไวที่สุด
    delay(1);
  }
}
