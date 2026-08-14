# Pcat_Device02 — ESP32 MQTT Node

โหนด ESP32 ที่ต่อ MQTT ของระบบ Smart_PCAT ใช้คุมขาเอาต์พุตและรายงานสถานะตัวเอง

- บอร์ด: ESP32-D0WDQ6 (MAC `ac:67:b2:3b:f1:60`)
- Broker: `mqtt.aj-tay.com:1883`
- Client ID: `Pcat_device02`

## MQTT Topic

| Topic | ทิศทาง | ค่า |
|---|---|---|
| `Smart_PCAT/device02/status` | ส่งออก (retained) | `online` ย้ำทุก 1 นาที, `offline` จาก LWT, `ota` ตอนเข้าโหมดอัปเดต |
| `Smart_PCAT/device02/state` | ส่งออก | JSON สถานะทุก 1 นาที และทุกครั้งที่ขาเปลี่ยนค่า |
| `Smart_PCAT/device02/cmd/out21` | รับเข้า | `On` / `Off` / `Toggle` (หรือ `1` / `0`) |
| `Smart_PCAT/device02/cmd/out18` | รับเข้า | เหมือนกัน |
| `Smart_PCAT/device02/cmd/all` | รับเข้า | สั่งทุกขาพร้อมกัน |
| `Smart_PCAT/device02/cmd/status` | รับเข้า | สั่งให้รายงานสถานะทันที |
| `Smart_PCAT/device02/cmd/ota` | รับเข้า | `On` = เปิดรับ OTA 5 นาที |
| `Smart_PCAT/device02/cmd/restart` | รับเข้า | `On` = รีบูตบอร์ด |

ตัวอย่าง payload ของ `state`

```json
{"device":"Pcat_device02","out21":"Off","out18":"Off","rssi":-51,
 "uptime":60,"heap":222504,"hb":1,"reconn":1,"reset":"poweron","ip":"192.168.1.101"}
```

`hb` = จำนวนรอบ heartbeat, `reconn` = ต่อ broker ใหม่กี่ครั้ง, `reset` = สาเหตุรีบูตครั้งล่าสุด
(`poweron` / `task_wdt` / `panic` / `brownout` / `software`) ใช้ดูย้อนหลังว่าบอร์ดค้างหรือไฟตก

## ขาเอาต์พุต

กำหนดในตาราง `outputs[]` ในไฟล์สเก็ตช์ เพิ่มขาใหม่ได้โดยเติมแถว ที่เหลือทำงานตามเอง

| ชื่อ | GPIO |
|---|---|
| `out21` | 21 |
| `out18` | 18 |

GPIO 2 (LED บนบอร์ด) ใช้บอกสถานะ — ติดค้างเมื่อ MQTT ต่ออยู่ กะพริบถี่เมื่ออยู่ในโหมด OTA

ถ้าใช้โมดูลรีเลย์แบบ active-low ให้ตั้งค่าที่สามในแถวนั้นเป็น `true`

## การกันค้าง

1. **Task watchdog 30 วินาที** — `loop()` ค้างเมื่อไหร่ชิปรีเซ็ตตัวเองระดับฮาร์ดแวร์
2. **WiFi ล่มเกิน 5 นาที** → รีบูต
3. **ต่อ broker ไม่ได้เกิน 10 นาที** → รีบูต (กรณี WiFi ติดแต่เน็ตไม่ออก)

## DNS fallback

เราเตอร์ที่ใช้งานอยู่แปลชื่อ `mqtt.aj-tay.com` ไม่ออก (คืน `0.0.0.0`) ทำให้ PubSubClient
ขึ้น `rc=-2` วนไม่จบทั้งที่เส้นทางออกเน็ตปกติ

สเก็ตช์จึงมีตัวตรวจ: ถ้าต่อ broker พลาด 2 ครั้งติด จะรายงาน gateway/DNS ที่ได้รับ
ลองแปลงชื่อ และลองเปิด TCP ตรงไปที่ IP ของ broker ถ้า TCP ตรงติดแต่ DNS ไม่ตอบ
บอร์ดจะสลับไปต่อด้วย IP ตรงเองจนกว่าจะรีบูต

ถ้า IP ของ broker เปลี่ยน ต้องแก้ค่า `MQTT_HOST_IP` ในสเก็ตช์ด้วย

## OTA

ปกติ OTA ปิดอยู่ ต้องสั่งเข้าโหมดผ่าน MQTT ก่อน

```
Smart_PCAT/device02/cmd/ota = On
```

บอร์ดจะปิดขาเอาต์พุตทุกขา ประกาศ `status` = `ota` ตัดการเชื่อมต่อ MQTT แล้วเปิดรับเฟิร์มแวร์
5 นาที ครบเวลาหรืออัปเดตเสร็จหรือผิดพลาดก็ตาม จะจบด้วย `ESP.restart()` เสมอ

hostname `pcat-device02` รหัสผ่านอยู่ใน `secrets.h` และเครื่องที่อัปโหลดต้องอยู่วง LAN
เดียวกับบอร์ด (ดู IP ล่าสุดได้จาก field `ip` ใน `state`)

## การตั้งค่าก่อนคอมไพล์

1. ก๊อป `secrets.h.example` เป็น `secrets.h` แล้วใส่ค่าจริง — `secrets.h` อยู่ใน `.gitignore`
2. ลงไลบรารี **PubSubClient** (Nick O'Leary) ผ่าน Library Manager
3. เลือกบอร์ด ESP32 Dev Module (`esp32:esp32:esp32`) แล้วคอมไพล์ได้เลย

บอร์ดตัวนี้ auto-reset เข้า download mode ไม่ได้ ตอนแฟลชผ่านสายต้องกด BOOT ค้างไว้
ระหว่างที่ esptool ขึ้น `Connecting` และหลังแฟลชเสร็จต้องปล่อย BOOT ก่อนรีเซ็ต
ไม่งั้นบอร์ดจะบูตกลับเข้า download mode แล้วเงียบไม่ทำงาน
