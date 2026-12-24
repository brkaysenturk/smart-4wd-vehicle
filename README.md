# Akıllı 4WD Eldiven Kontrollü Araç

## Yıldız Teknik Üniversitesi — Kontrol ve Otomasyon Mühendisliği Bölümü

Mekatronik Dersi Tasarım Projesi

[![Release: v2.0](https://img.shields.io/badge/Release-v2.0%20Production-brightgreen.svg)](https://github.com/brkaysenturk/smart-4wd-vehicle/releases/tag/v2.0)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)
[![Python 3.10-3.12](https://img.shields.io/badge/Python-3.10--3.12-blue.svg)](https://www.python.org/)
[![CI](https://github.com/brkaysenturk/smart-4wd-vehicle/actions/workflows/ci.yml/badge.svg)](https://github.com/brkaysenturk/smart-4wd-vehicle/actions/workflows/ci.yml)
[![Tests](https://img.shields.io/badge/Tests-17%20passed-brightgreen.svg)](tests/)
[![Hardware](https://img.shields.io/badge/Hardware-ESP32--WROOM--32%2038--Pin-002B49.svg)](https://www.espressif.com/)
[![Sensors](https://img.shields.io/badge/Sensors-MPU6050%20%2B%202xHCSR04%20%2B%202xLM393-00AEEF.svg)](docs/hardware_bom_and_wiring.md)
[![Control](https://img.shields.io/badge/Control-Kalman%20%2B%20Dual%20ADAS%20%2B%20Odometry-orange.svg)](docs/control_and_signal_processing.md)
[![Comms](https://img.shields.io/badge/Comms-ESP--NOW%202.4GHz-brightgreen.svg)](esp32/common/espnow_protocol.h)

https://github.com/user-attachments/assets/1717f8fa-7a07-46c1-b263-65d5d923fe62

<p align="center">
  <sub><b>Canlı Saha Testi (Mod 1–4):</b> Mod 1 Sabit Hız · Mod 2 Eldiven Kontrol (Oransal Joystick) · Mod 3 Otonom Engelden Kaçma · Mod 4 Otomatik Paralel Park (Sağ &amp; Sol)</sub>
</p>

Mekatronik dersi kapsamında geliştirilen bu proje; **Araç: `ESP32-WROOM-32` (CP2102, 38-Pin Type-C)** ve **Eldiven: `ESP32-C3 SuperMini` (RISC-V, Boost'suz `18650 + TP4056`)** tabanlı iki bağımsız düğümden oluşan, **ESP-NOW 2.4 GHz** bağlantısız haberleşmeli (`~1-3 ms` gecikme), **2x HC-SR04 + 2x SG90 Servo** çift yönlü yumuşak taramalı (`10°–170°`, `80 deg/s`), **2x LM393 (FC-03)** optik enkoder odometrili (`FALLING` kesme + titreşim kilidi), **Kalman sensör füzyonlu** ve **çift yönlü kapalı çevrim PD ADAS frenlemeli** akıllı robotik araç sistemidir.

> **English Overview:** Production v2.0 dual-node ESP32-WROOM-32 (CP2102, 38-pin, Dual-Core 240 MHz, 17 safe GPIOs) & ESP32-C3 SuperMini (5 safe GPIOs) Smart 4WD Glove-Controlled Vehicle developed for Mechatronics Design at Yildiz Technical University. It pairs a 100 Hz Adaptive-R `[angle, gyro_bias]` Kalman IMU glove transmitter (with `i2c_bus_recover()`, `+90 deg` mounting frame remap, and 5 Hz USB telemetry) over a 50 Hz connectionless `11-byte` CRC-8 ESP-NOW link (Channel 1, `~1-3 ms` latency, broadcast default or optional locked MAC) with a dual-radar receiver featuring sequential `30 ms` ping-pong HC-SR04 scanning with open-space unstick, `1k/2k` Echo dividers, smooth `10..170 deg` (`80 deg/s`) dual SG90 servos, 32-bit M/T `1/T` LM393 optical encoder PI straight-line sync (`28.0 cm` effective 4WD skid-steer track, `FALLING` ISR + motor-idle gate), bidirectional lookahead PD ADAS braking (`<= 18 cm` + `3 cm` hysteresis + TB6612FNG short-brake), `OLED_IsFlushBusy()` time-sliced cockpit UI (`150 ms`, `400/100 kHz` fallback), safe neutral re-arming, 4 operating modes, `500 ms` watchdog failsafe, and a native GCC C99 (`-Wdouble-promotion -Werror`) + Python digital twin verification suite across 17 automated tests.

---

## İçindekiler

1. [Sistem Mimarisi](#1-sistem-mimarisi)
2. [Özellikler ve Çalışma Modları](#2-özellikler-ve-çalışma-modları)
3. [Güç, Pin Güvenliği ve Donanım](#3-güç-pin-güvenliği-ve-donanım)
4. [Kontrol, Odometri ve Sinyal İşleme](#4-kontrol-odometri-ve-sinyal-işleme)
5. [Doğrulama Testleri ve Grafikler](#5-doğrulama-testleri-ve-grafikler)
6. [Hızlı Başlangıç](#6-hızlı-başlangıç)
7. [Dizin Yapısı](#7-dizin-yapısı)
8. [Dokümantasyon ve Proje Hafızası](#8-dokümantasyon-ve-proje-hafızası)
9. [Lisans ve Telif Hakkı](#9-lisans-ve-telif-hakkı)

---

## 1. Sistem Mimarisi

![Akıllı 4WD Eldiven Kontrollü Araç Sistem Mimarisi](docs/assets/smart_4wd_vehicle_architecture.svg)

Sistem doğrudan **Arduino IDE** (veya opsiyonel PlatformIO) üzerinde **sıfır harici kütüphane** ile derlenen ESP32-WROOM-32 projeleri ve `esp32/common/` altındaki saf C99 çekirdeğini yerel olarak `gcc -Wdouble-promotion -Werror` ile doğrulayan birim test/grafik altyapısı üzerine kuruludur.

---

## 2. Özellikler ve Çalışma Modları

![Durum Makinesi ve 4 Sürüş Modu Akış Şeması](docs/assets/smart_4wd_vehicle_flowchart.svg)

- **Bağımsız Açılış (Hangi Taraf Önce Açılırsa Açılsın):**
  - **Araç (ESP-NOW RX, `17` güvenli GPIO):** Donanımı (`ESP-NOW Kanal 1`, `I2C 400/100 kHz`, `LEDC PWM`, `IRAM_ATTR` Echo/`FALLING` Encoder kesmeleri) başlatır, akım darbesini önlemek için **sıralı ve yumuşak** (`80 deg/s`, `8 x 1050 ms`) olarak önce Ön SG90 (`10° -> 170° -> 90°`) sonra Arka SG90 (`10° -> 170° -> 90°`) taraması ve buzzer (`200 ms`) testi yapar. Sinyal yoksa motorları kilitleyip OLED'de **`SINYAL BEKLENIYOR`** gösterir. Bağlantı kurulduğu an **Mod 1 ve %0 hızla** açılır.
  - **Eldiven (ESP-NOW TX, `ESP32-C3 SuperMini`, `5` güvenli GPIO):** `i2c_bus_recover()` kurtarması sonrası `~1 saniye` boyunca gyro bias ve elin rahat duruş açısını (Tare) otomatik kalibre eder, `+90°` montaj eksen dönüşümü uygular ve eşleşme beklemeden `50 Hz` (`11 dBm TX`) `11-byte` ESP-NOW paket yayınına (USB bağlıyken `5 Hz` `115200 baud` telemetriyle) başlar.
- **Moda Duyarlı 3 Buton (`INPUT_PULLUP` + Yazılımsal Debouncing, `GPIO 3, 1, 4`):**
  - **Buton 1 (`GPIO 3` - Mod):** Modlar arası geçiş yapar (`Mod 1 -> 2 -> 3 -> 4 -> 1`; Mod 3 ve Mod 4 güvenli duraklatılmış başlar).
  - **Mod 1 (Sabit Hız):** `Buton 2 (GPIO 1)` = Hız `+%10`, `Buton 3 (GPIO 4)` = Hız `-%10` (`%0–%100`).
  - **Mod 2 (Joystick):** `Buton 2` / `Buton 3` = Azami hız tavanı `+/- %10` (`%40–%100`).
  - **Mod 3 (Otonom Parkur):** `Buton 2` = Başlat / Duraklat, `Buton 3` = Otonom hız kademesi (`%50 -> %65 -> %40 -> %50`).
  - **Mod 4 (Paralel Park):** `Buton 2` = Sağ / Sol cep seçimi (servo anında döner), `Buton 3` = Parkı Başlat / Durdur (Sıfırla).
  - **Tüm Modlar:** `Buton 2 + Buton 3` birlikte `1 sn` basılı tutulursa yeniden Tare kalibrasyonu yapılır.
- **4 Sürüş Modu:**
  1. **MOD 1 — Sabit Hız (Cruise Control):** `%0` hız ile başlar; Roll ile oransal yön kontrolü, LM393 düz gidiş hız senkronizasyonu ve ön kapalı çevrim PD ADAS frenleme.
  2. **MOD 2 — Tam Oransal Eldiven Kontrolü (Joystick):** Pitch ile ileri/geri hız (`PWM_SLEW_RATE_PER_SEC = 2200`), Roll ile dönüş keskinliği (`%40–%100` ayarlanabilir tavan); ileri ve geri yönde **çift yönlü PD ADAS frenleme** ve arka sensör destekli dinamik geri park bip uyarısı.
  3. **MOD 3 — Otonom Parkur (Dur-Bak-Dön):** Duraklatılmış başlar; `Buton 2` ile çalışır, `Buton 3` ile `%40/%50/%65` hız seçilir. Engel algıladığında durur, Ön SG90 servo ile `10°` sağ (`1450 ms`) ve `170°` sol (`2450 ms`) tarama yaparak en açık yöne `90%` skid-steer güçle döner; iki yön de kapalıysa arka HC-SR04 korumalı geri kaçış (`480 ms`) ve `180°` dönüş yapar.
  4. **MOD 4 — Enkoder + Çift Sensörlü Sağ/Sol Otomatik Paralel Park:** Hazırda bekler; `Buton 2` ile **Sağ (`10°`) / Sol (`170°`)** cep seçilir, `Buton 3` ile başlatılır veya iptal edilip sıfırlanır. `2x LM393` enkoderle gerçek `>= 32 cm` boşluk ölçer; `T1 / T2 / T3 / T4` manevrasında (`950/550/950/300 ms`, `70%` güç) Arka SG90 + Arka HC-SR04 korumasıyla parkı tamamlar.
- **500 ms Watchdog Failsafe & Akustik Uyarı:**
  - `500 ms` yeni ESP-NOW paketi gelmezse motorlar anında durdurulur, pasif buzzer (`GPIO 23`) uyarı verir ve OLED'de (`150 ms` / `OLED_IsFlushBusy` korumalı) **`SINYAL YOK - FAILSAFE`** yazar.
  - Geri viteste arka HC-SR04 mesafesine göre park sensörü bip sıklığı dinamik olarak artar; nihai v2.0 donanımında harici park/fren/geri vites LED'leri devre dışıdır.

---

## 3. Güç, Pin Güvenliği ve Donanım

![Güç Dağıtım ve Yıldız Topraklama Şeması](docs/assets/smart_4wd_vehicle_power.svg)

- **Dahili PCB Anten & CP2102:** `ESP32-WROOM-32 (CP2102)` üzerinde dahili `2.4 GHz` PCB anten vardır; harici anten gerekmez. Windows'ta COM portu görünmezse Silicon Labs CP210x sürücüsü kurulur.
- **3.3V Pin Güvenliği (5V Tolerans YOK):** Ön (`GPIO 34`) ve Arka (`GPIO 35`) HC-SR04 `ECHO` hatlarında **`1 kOhm` + `2 kOhm` gerilim bölücü** zorunludur. `2x LM393` (`GPIO 36`/`GPIO 39`) **`3V3`** ile beslenir.
- **3S LiPo Güç Katmanı ve 6V Motor Koruması:** Araç **`3S LiPo` (`11.1V` nominal / `12.6V` tam şarj)** ile XT60, `5A–10A` inline sigorta, yüksek akım anahtarı ve balans alarmı üzerinden beslenir; mantık/servo hattı `5V Buck` (`470–1000 uF 25V` filtreli) ile izole edilir ve `6V` TT motorları korumak için `MAX_PWM = 540/999` (`~6.0V` etkin gerilim) uygulanır.
- **Eldiven Güç Katmanı (`ESP32-C3 SuperMini` — Boost YOK):** `1x 18650 -> Korumalı TP4056 -> ON/OFF Anahtar -> 470 uF kondansatör -> 5V` (`ME6211` düşük düşümlü LDO + yazılımsal `11 dBm TX` güç ayarı).
- Tüm malzeme listesi, güç katmanı ve eksiksiz pin tabloları [Donanım ve Bağlantı Kılavuzu](docs/hardware_bom_and_wiring.md) içindedir.

---

## 4. Kontrol, Odometri ve Sinyal İşleme

| Modül | Algoritma | Dosya |
| :--- | :--- | :--- |
| Eldiven IMU | 100 Hz Adaptive-R `[angle, bias]` Kalman + Durağanlık Kontrollü Tare | [kalman_imu.c](esp32/common/kalman_imu.c) |
| Çift Ultrasonik | 30 ms Ping-Pong + Açık Alan Kilidi Açan Medyan-5 + Beyaz İvme 1D Kalman | [ultrasonic_filter.c](esp32/common/ultrasonic_filter.c) |
| 2x LM393 Odometri | 32-bit `esp_timer_get_time()` + M/T `1/T` Hız + PI Düz Gidiş Senkronizasyonu | [wheel_odometry.c](esp32/common/wheel_odometry.c) |
| Çift Yönlü ADAS | Öngörülü PD Frenleme + `3 cm` Histerezis + Short-Brake + Re-Arming | [drive_control.c](esp32/common/drive_control.c) |
| ESP-NOW Protokolü | `11-byte` Packed Kontrol Paketi + CRC-8 (Kanal 1, `~1-3 ms`) | [espnow_protocol.h](esp32/common/espnow_protocol.h) |

Detaylı açıklamalar ve 300 DPI doğrulama grafikleri için: [Kontrol ve Sinyal İşleme Dokümanı](docs/control_and_signal_processing.md).

---

## 5. Doğrulama Testleri ve Grafikler

Gömülü C99 modülleri (`esp32/common/`) doğrudan **GCC (`-std=c99 -Wall -Wextra -Werror -Wdouble-promotion`)** ile derlenip çalıştırılarak test edilir:

```bash
python -B -m pytest tests/ -v
python -B -m ruff check smart_4wd_vehicle tests analysis
python -B analysis/generate_validation_plots.py
python -B analysis/generate_diagrams.py
```

### 5.1 Doğrulama ve Sinyal İşleme Figürleri (`analysis/figures/`)

Tüm grafikler IEEE/tez standardında (`Times New Roman` / `DejaVu Serif`, 300 DPI beyaz zemin) [thesis_style.py](analysis/thesis_style.py) ile [generate_validation_plots.py](analysis/generate_validation_plots.py) tarafından üretilir:

| Figür | Gösterdiği |
| :--- | :--- |
| `fig1_imu_kalman_and_expo_mapping.png` | 100 Hz 2-durumlu IMU Kalman açısı (`+1.8 deg/s` bias altında) ve `+/-12 deg` ölü bölge + `Expo=0.45` PWM haritası |
| `fig2_ultrasonic_median_kalman_filter.png` | `0 cm` / `310 cm` HC-SR04 sıçramalarının 5-örnekli medyan + 1D `[d, d_dot]` Kalman ile temizlenmesi ve yaklaşma hızı |
| `fig3_closed_loop_pd_adas_braking.png` | `5`, `30` ve `55 cm/s` yaklaşma hızlarında çift yönlü PD ADAS gaz kısıtlaması (`55 cm` eşik, `<= 18 cm` tam blokaj) |
| `fig4_autonomous_modes_and_failsafe.png` | Yumuşak sıralı çift servo self-test (`8 x 1050 ms`, `10..170 deg`), Mod 1 LM393 senkron sürüş, Mod 2 geri ADAS ve `500 ms` Watchdog Failsafe |

![Eldiven IMU Kalman Filtresi ve Expo PWM Haritalaması](analysis/figures/fig1_imu_kalman_and_expo_mapping.png)

![Çift HC-SR04 Medyan ve 1D Kalman Mesafe ve Hız Kestirimi](analysis/figures/fig2_ultrasonic_median_kalman_filter.png)

![Çift Yönlü Kapalı Çevrim PD ADAS Frenleme Karakteristiği](analysis/figures/fig3_closed_loop_pd_adas_braking.png)

![Çift Servo Self-Test, LM393 Senkron Sürüş ve 500 ms Failsafe](analysis/figures/fig4_autonomous_modes_and_failsafe.png)

---

## 6. Hızlı Başlangıç

1. Windows'ta Python sanal ortamını kurmak için [setup_env.bat](setup_env.bat) dosyasını çalıştırın.
2. Arduino IDE yükleme adımları için [esp32/README.md](esp32/README.md) dosyasını izleyin.
3. Montaj öncesi parça doğrulaması için [component_test/README.md](component_test/README.md) ve `esp32/bench_test_esp32/bench_test_esp32.ino` dosyasını kullanın.

---

## 7. Dizin Yapısı

```text
smart-4wd-vehicle/
├── .github/workflows/ci.yml        # Python + GCC C99 -Wdouble-promotion CI hatti
├── analysis/                       # IEEE/tez standardinda 300 DPI grafik ve SVG ureticileri
├── component_test/                 # Masaustu (bench) donanim test rehberi ve referans modul
├── docs/                           # Donanim BOM, pin haritasi, kontrol ve SVG semalar
│   └── assets/                     # smart_4wd_vehicle_*.svg mimari diyagramlari
├── esp32/
│   ├── common/                     # SSOT saf C99 cekirdek (config, espnow_protocol, Kalman, ADAS, FSM, OLED)
│   ├── vehicle_esp32/              # Arac Arduino IDE projesi (vehicle_esp32.ino + pins_vehicle.h)
│   ├── glove_esp32/                # Eldiven Arduino IDE projesi (glove_esp32.ino + mpu6050_esp32)
│   ├── bench_test_esp32/           # Canli ESP32 masaustu donanim test sketchi
│   └── platformio.ini              # Opsiyonel PlatformIO yapilandirmasi
├── smart_4wd_vehicle/              # C99 modullerinin birebir eslenigi Python paketi
└── tests/                          # Kategorize edilmis Pytest ve C99 testleri (control, firmware, platform)
```

---

## 8. Dokümantasyon ve Proje Hafızası

- [Teknik Hafıza ve Mimari Kararlar (AGENTS.md)](AGENTS.md)
- [Donanım BOM, Güç Dağıtımı ve Pin Tabloları](docs/hardware_bom_and_wiring.md)
- [Kontrol Algoritmaları ve Sinyal İşleme](docs/control_and_signal_processing.md)
- [ESP32-WROOM-32 Arduino IDE / PlatformIO Kılavuzu](esp32/README.md)
- [Analiz ve Doğrulama Araçları](analysis/README.md)
- [Değişiklik Geçmişi (CHANGELOG.md)](CHANGELOG.md)

---

## 9. Lisans ve Telif Hakkı

Bu proje [MIT Lisansı](LICENSE) kapsamında lisanslanmıştır. Yıldız Teknik Üniversitesi Kontrol ve Otomasyon Mühendisliği Bölümü Mekatronik dersi kapsamında geliştirilmiştir.
