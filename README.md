# Smart PLTS: Automated Solar Tracker & Battery Management System

Proyek Akhir Mata Kuliah **Sistem Waktu Nyata dan Internet of Things (RTS-IoT)**  
**Departemen Teknik Elektro — Universitas Indonesia (Kelompok 3, 2026)**

Sistem manajemen daya dan pelacak matahari otomatis (_1-Axis Solar Tracker & BMS_) skala prototipe meja berbasis **ESP32 Dual-Core** dan **FreeRTOS**, terintegrasi dengan **MQTT (HiveMQ)**, **HTTPS Alert (Discord/Telegram)**, dan **Dashboard Node-RED**.

---

## Anggota Kelompok 3

| Nama Anggota                   |     NPM      | Peran Utama                                           |
| :----------------------------- | :----------: | :---------------------------------------------------- |
| **Arya Wibawa Atmanegara**     | `2406420431` | Project Manager & System Integration Lead             |
| **Caesar Nur Falah Widiyanto** | `2406487052` | Hardware & Power Systems Engineer                     |
| **Naziehan Labieb**            | `2406487102` | Embedded Real-Time Engineer (Core 1 FreeRTOS)         |
| **Muhammad Zaki Al Khairi**    | `2406432375` | IoT Networking & Node-RED Dashboard Engineer (Core 0) |

---

## Pemetaan 8 Modul Kurikulum FreeRTOS & IoT

Proyek ini mengimplementasikan **8 dari 10 modul** (melampaui syarat minimal 7 modul), sementara Modul 6 (BLE) dan Modul 10 (ESP-MESH) sengaja tidak digunakan guna menjaga ketersediaan heap DRAM selama koneksi Wi-Fi + TLS aktif.

| Modul                           | Implementasi di `src/main.cpp`                                                                                                                                                                                             |
| :------------------------------ | :------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| **Modul 1: SMP (Dual-Core)**    | Pinning eksplisit via `xTaskCreatePinnedToCore()`. **Core 1** menangani proteksi BMS, pelacak surya, dan LCD 16x2; **Core 0** khusus menangani Wi-Fi, MQTT (LWT), dan alert HTTPS.                                         |
| **Modul 2: Task Management**    | 4 task berprioritas: `TaskBMS` (Prioritas 3 — Tertinggi), `TaskSolarTracker` (Prioritas 2), `TaskNetwork` (Prioritas 2), dan `TaskDisplay` (Prioritas 1 — Terendah).                                                       |
| **Modul 3: Memory & Queue**     | Mailbox queue `g_qTelemetry` (`xQueueOverwrite`/`xQueuePeek`), `g_qCommand` (depth 10), `g_qAlert` (depth 5), serta audit heap (`esp_get_free_heap_size`) & stack watermark (`uxTaskGetStackHighWaterMark`) tiap 15 detik. |
| **Modul 4: Deadlock & Sync**    | Mutex `g_mtxI2C` (berbagi bus I2C antara LCD 16x2 & 2x INA219), `g_mtxState` (timeout 100 ms, single-lock ordering), dan Binary Semaphore `g_semEmergency` dari ISR tombol `GPIO 27` (debounce 250 ms).                    |
| **Modul 5: Software Timer**     | `g_tmrTracker` (auto-reload 5000 ms) untuk evaluasi pelacakan surya hemat daya, dan `g_tmrOverCurrent` (one-shot 2000 ms) sebagai _grace period_ peredam lonjakan arus awal (_inrush current_).                            |
| **Modul 7: MQTT, HTTP & Wi-Fi** | Telemetry/command MQTT via `broker.hivemq.com:1883` + LWT (`online`/`offline`/`sleeping`), serta notifikasi darurat HTTPS melalui **Discord Webhook (POST)** dan/atau **Telegram Bot API (GET)**.                          |
| **Modul 8: Power Management**   | **Deep Sleep** otomatis saat malam hari (15 siklus gelap + PV < 5 mW), baterai kritis (< 20% SoC / < 3,30 V), atau perintah `SLEEP`, dengan pemicu bangun Timer (15 detik demo) dan `EXT0` tombol `GPIO 27` (`LOW`).       |
| **Modul 9: IoT Platform**       | Dashboard **Node-RED** (`node-red/nodered_flow.json`) berisi 4 grup visualisasi (Baterai/BMS, Panel Surya/Tracker, Kendali Jarak Jauh, dan Kesehatan Memori/Event).                                                        |

---

## Arsitektur Perangkat Keras & Pemetaan Pin

![Skematik Perangkat Keras Smart PLTS](docs/images/hardware_schematic.png)

| Komponen                         | Pin Modul            | Koneksi ESP32 / Rel Daya                         | Keterangan                                  |
| :------------------------------- | :------------------- | :----------------------------------------------- | :------------------------------------------ |
| **INA219 #1 (Baterai)**          | `SDA / SCL / VCC`    | `GPIO 21 / GPIO 22` (`0x40`) / `3,3 V`           | Monitoring V, I, P, & SoC baterai 18650     |
| **INA219 #2 (Panel Surya)**      | `SDA / SCL / VCC`    | `GPIO 21 / GPIO 22` (`0x41`, `A0` disolder)      | Monitoring V, I, & P panel surya            |
| **LCD 16x2 I2C**                 | `SDA / SCL / VCC`    | `GPIO 21 / GPIO 22` (`0x27` / `0x3F`) / `5,00 V` | Rotasi 2 halaman status lokal tiap 3 detik  |
| **LDR Timur / Barat**            | Titik tengah pembagi | `GPIO 32 / GPIO 33` (`ADC1`)                     | Bebas konflik ADC2 saat Wi-Fi aktif         |
| **Tombol Darurat**               | Pin 1 / Pin 2        | `GPIO 27` (`RTC_GPIO17`, `INPUT_PULLUP`) / `GND` | ISR Emergency Cut-Off & Wakeup `EXT0`       |
| **Servo SG90**                   | `PWM / VCC / GND`    | `GPIO 18` / Rel `5,00 V` MT3608 / `GND`          | Rentang sudut `15°–165°` (parkir `90°`)     |
| **2x Relay 1-Ch 5V (High Trig)** | `IN1 / IN2 / DC+`    | `GPIO 25 / GPIO 26` / Rel `5,00 V` MT3608        | R1: Cut-off beban; R2: Saklar charger PV    |
| **LED Traffic Light 5V**         | `R, Y, G / GND`      | Terminal `NO` Relay 1 (`5,00 V`) / `GND`         | Beban simulasi 5 V DC                       |
| **ELCO 1000 uF 16V**             | `+ / -`              | Paralel Rel `5,00 V` MT3608 / `GND`              | Peredam lonjakan arus servo (anti-brownout) |

> **Peringatan Perakitan:** Kalibrasi output **MT3608** ke tepat **`5,00 V`** menggunakan multimeter sebelum menyambungkan ESP32, dan lepas sementara jumper `VIN` 5 V saat mengunggah firmware melalui USB laptop (tetap biarkan `GND` tersambung).

---

## Arsitektur Perangkat Lunak (Dual-Core FreeRTOS)

![Diagram Alir Dual-Core FreeRTOS](docs/images/system_flowchart.png)

---

## Struktur Repositori

```text
IOT3-SmartPLTS/
├── README.md                     # Dokumentasi proyek & panduan penggunaan
├── platformio.ini                # Konfigurasi board ESP32 & library PlatformIO
├── .gitignore                    # Pengecualian folder build .pio/ & kredensial lokal
├── src/
│   └── main.cpp                  # Firmware utama ESP32 Dual-Core FreeRTOS (v2.0.0)
├── node-red/
│   └── nodered_flow.json         # Flow Dashboard Node-RED siap import (Modul 9)
└── docs/
    └── images/                   # Diagram Skematik, Flowchart, dan Bagan Gantt
```

---

## Cara Build & Menjalankan Proyek

### 1. Firmware ESP32 (PlatformIO)

1. Buka folder repositori ini di **VS Code** dengan ekstensi **PlatformIO IDE**.
2. Buka `src/main.cpp` lalu isi kredensial lokal Anda pada bagian **Section 1**:
   ```cpp
   static const char *WIFI_SSID = "NAMA_WIFI_ANDA";
   static const char *WIFI_PASSWORD = "PASSWORD_WIFI_ANDA";
   // Opsional: isi untuk mengaktifkan notifikasi HTTPS (Modul 7)
   static const char *DISCORD_WEBHOOK_URL = "";
   static const char *TELEGRAM_BOT_TOKEN = "";
   static const char *TELEGRAM_CHAT_ID = "";
   ```
   _(Jangan lupa set `#define USE_WOKWI_SIM 0` untuk hardware fisik atau `1` untuk mode simulasi potensiometer)._
3. Jalankan build & upload melalui PlatformIO (`pio run -t upload`), lalu buka Serial Monitor pada **`115200 baud`**.

### 2. Dashboard Node-RED (Modul 9)

1. Pastikan **Node-RED** dan palette **`node-red-dashboard`** sudah terpasang.
2. Buka editor Node-RED (`http://localhost:1880`), pilih menu **Import**, lalu unggah file `node-red/nodered_flow.json`.
3. Klik **Deploy**, kemudian buka dashboard pada **`http://localhost:1880/ui`**.

---

## Protokol MQTT & Perintah Interaktif (MQTT / Serial Monitor)

- **Broker:** `broker.hivemq.com:1883`
- **Topik Publish (ESP32 → Node-RED):**
  - `smartplts/kelompok1/telemetry` — JSON data baterai, panel surya, LDR, sudut servo, relay, fault, heap, dan uptime setiap 2 detik.
  - `smartplts/kelompok1/status` — Status LWT (`online` / `offline` / `sleeping`).
  - `smartplts/kelompok1/event` — Log event darurat & Deep Sleep.
- **Topik Subscribe (Node-RED / Serial → ESP32):** `smartplts/kelompok1/command`

| Perintah          | Fungsi                                                                       |
| :---------------- | :--------------------------------------------------------------------------- |
| `AUTO` / `MANUAL` | Memilih mode pelacak surya otomatis (LDR + Timer 5 s) atau manual            |
| `SERVO:<15..165>` | Menggerakkan sudut servo secara manual (contoh: `SERVO:120`)                 |
| `RELAY1:<0\|1>`   | Mematikan / menyalakan Relay 1 (Beban) — diblokir otomatis jika fault aktif  |
| `RELAY2:<0\|1>`   | Mematikan / menyalakan Relay 2 (Jalur Charger Panel Surya)                   |
| `RESET`           | Menghapus status proteksi (_fault latch_) dan mengaktifkan kembali relay     |
| `SLEEP`           | Memicu mode hemat daya **Deep Sleep** secara manual                          |
| `MEM` / `HELP`    | Menampilkan audit memori heap/stack atau daftar perintah pada Serial Monitor |

---

## Linimasa Proyek (23 Nov – 6 Des 2026)

![Bagan Gantt Proyek Smart PLTS](docs/images/gantt_timeline.png)
