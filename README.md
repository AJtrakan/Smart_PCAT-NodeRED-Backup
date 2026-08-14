# Smart_PCAT Node-RED Backup

ชุดสำรอง Flow ของระบบ Smart_PCAT ที่ใช้งานบน Node-RED และเฟิร์มแวร์ของอุปกรณ์ในระบบ

## ไฟล์สำรอง

- `node-red/flows.json` — Flow ที่ใช้งานจริงของ Smart_PCAT และ Flow 1
- `esp32/Pcat_Device02/` — เฟิร์มแวร์ ESP32 โหนด `Pcat_device02` คุมขา GPIO 21/18 ผ่าน MQTT ([รายละเอียด](esp32/Pcat_Device02/README.md))
- หน้า Dashboard: `/Smart_PCAT`
- MQTT หลัก: `Smart_PCAT/#` และ `SolarEM/*`
- ระบบที่รวมอยู่: Dashboard, อุปกรณ์ ID4, Master, EM, กราฟย้อนหลัง และระบบควบคุมให้น้ำ

## การนำกลับไปใช้

1. สำรอง `flows.json` และ `flows_cred.json` เดิมของ Node-RED ก่อน
2. คัดลอก `node-red/flows.json` ไปยัง User Directory ของ Node-RED
3. ตั้งค่า credentials และ Environment Variables บนเครื่องปลายทาง
4. รีสตาร์ต Node-RED และตรวจ MQTT, PostgreSQL และหน้า `/Smart_PCAT`

## ความปลอดภัย

Repository นี้ไม่เก็บไฟล์ credentials, `.env`, private key หรือรหัสผ่านฐานข้อมูล
รหัสผ่าน PostgreSQL ต้องกำหนดผ่าน Environment Variable `SMART_PCAT_DB_PASSWORD`

รหัสผ่าน WiFi / MQTT / OTA ของเฟิร์มแวร์อยู่ในไฟล์ `secrets.h` ซึ่งถูก gitignore ไว้
ในรีโปเก็บแค่ `secrets.h.example` ที่เป็นค่าว่างไว้ให้ก๊อปไปใส่ค่าจริง

## ข้อมูลชุดสำรอง

- วันที่สำรอง: 14 สิงหาคม 2026 (Asia/Bangkok)
- SHA-256 ของ `flows.json`: `eb11ac7a29748d91f910f28263b841216ec16f55200f5783299fecb9006abd9e`
