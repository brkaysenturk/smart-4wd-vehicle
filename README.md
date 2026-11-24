# STM32F103 & nRF24L01+ Tabanlı Eldiven Kontrollü Akıllı Otonom 4WD Araç

## Yıldız Teknik Üniversitesi — Kontrol ve Otomasyon Mühendisliği Bölümü

Mekatronik Dersi Tasarım Projesi

[![Release: v1.1](https://img.shields.io/badge/Release-v1.1-success.svg)](https://github.com/brkaysenturk/smart-4wd-vehicle/releases/tag/v1.1)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)
[![Python 3.10-3.12](https://img.shields.io/badge/Python-3.10--3.12-blue.svg)](https://www.python.org/)
[![CI](https://github.com/brkaysenturk/smart-4wd-vehicle/actions/workflows/ci.yml/badge.svg)](https://github.com/brkaysenturk/smart-4wd-vehicle/actions/workflows/ci.yml)
[![Tests](https://img.shields.io/badge/Tests-13%20passed-brightgreen.svg)](tests/)
[![Hardware](https://img.shields.io/badge/Hardware-STM32F103C8T6%2072MHz-002B49.svg)](https://www.st.com/)
[![Sensors](https://img.shields.io/badge/Sensors-MPU6050%20%2B%202xHCSR04%20%2B%202xLM393-00AEEF.svg)](docs/hardware_bom_and_wiring.md)
[![Control](https://img.shields.io/badge/Control-Kalman%20%2B%20Dual%20ADAS%20%2B%20Odometry-orange.svg)](docs/control_and_signal_processing.md)
[![Comms](https://img.shields.io/badge/Comms-nRF24L01%2B%202.4GHz-brightgreen.svg)](stm32/common/rf_protocol.h)

Mekatronik dersi kapsamında geliştirilen bu proje; **STM32F103C8T6 (Blue Pill)** tabanlı iki bağımsız düğümden (giyilebilir **Eldiven Vericisi** ve **4WD Akıllı Araç Alıcısı**) oluşan, **nRF24L01+ 2.4 GHz** kablosuz haberleşmeli, **2x HC-SR04 + 2x SG90 Servo** çift yönlü taramalı, **2x LM393 (FC-03)** optik enkoder odometrili, **Kalman sensör füzyonlu** ve **çift yönlü kapalı çevrim PD ADAS frenlemeli** akıllı robotik araç sistemidir.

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

![Sistem Mimarisi](docs/assets/smart_4wd_vehicle_architecture.svg)

Sistem doğrudan **STM32CubeIDE (HAL)** üzerinde çalışacak gerçek zamanlı C99 gömülü yazılımı ve bu C modüllerini yerel olarak `gcc -Wdouble-promotion -Werror` ile doğrulayan birim test/grafik altyapısı üzerine kuruludur.

---

## 2. Özellikler ve Çalışma Modları

- **Bağımsız Açılış (Hangi Taraf Önce Açılırsa Açılsın):**
  - **Araç:** Donanımı (`SPI`, `I2C`, `TIM2/3/4`, `EXTI10/11`) başlatır, akım darbesini önlemek için **sıralı** olarak önce Ön SG90 (`0° -> 180° -> 90°`) sonra Arka SG90 (`0° -> 180° -> 90°`) taraması yapar, tüm LED ve buzzer testlerini tamamlar. Sinyal yoksa motorları kilitleyip OLED'de **`SINYAL BEKLENIYOR`** gösterir. Bağlantı kurulduğu an **Mod 1 ve %0 hızla** açılır.
  - **Eldiven:** Açılışta `~1 saniye` boyunca gyro bias ve elin rahat duruş açısını (Tare) otomatik kalibre eder (`PC13` LED ile gösterir), ardından `50 Hz` paket yayınına başlar.
- **Sabit Görevli 3 Buton (`INPUT_PULLUP` + Yazılımsal Debouncing):**
  - **Buton 1 (`PB12` - Mod):** Sadece modlar arası geçiş yapar (`Mod 1 -> 2 -> 3 -> 4 -> 1`).
  - **Buton 2 (`PB13` - Hız +):** Sadece **Mod 1**'de sabit hızı `+%10` artırır (diğer modlarda işlevsizdir).
  - **Buton 3 (`PB14` - Hız -):** Sadece **Mod 1**'de sabit hızı `-%10` azaltır (diğer modlarda işlevsizdir).
- **4 Sürüş Modu:**
  1. **MOD 1 — Sabit Hız (Cruise Control):** `%0` hız ile başlar; Roll ile oransal yön kontrolü, LM393 düz gidiş hız senkronizasyonu ve ön kapalı çevrim PD ADAS frenleme.
  2. **MOD 2 — Tam Oransal Eldiven Kontrolü (Joystick):** Pitch ile ileri/geri hız, Roll ile dönüş keskinliği; ileri ve geri yönde **çift yönlü PD ADAS frenleme** ve arka sensör destekli gerçek geri park sensörü.
  3. **MOD 3 — Otonom Parkur (Dur-Bak-Dön):** Engel algıladığında durur, Ön SG90 servo ile `0°` sağ ve `180°` sol tarama yaparak en açık yöne döner; iki yön de kapalıysa arka HC-SR04 korumalı geri kaçış yapar.
  4. **MOD 4 — Enkoder + Çift Sensörlü Otomatik Paralel Park:** Ön SG90 servoyu yana (`0°`) çevirir, `2x LM393` enkoderle gerçek `>= 32 cm` boşluk ölçer; `T1 / T2 / T3 / T4` park manevrasında Arka SG90 + Arka HC-SR04 korumasıyla arkadaki engele çarpmadan parkı tamamlar.
- **500 ms Watchdog Failsafe & Gerçek Araç Aydınlatması:**
  - `500 ms` yeni RF paketi gelmezse motorlar anında durdurulur, arka `2x Kırmızı` fren LED'leri yanar, buzzer uyarı verir ve OLED'de **`SINYAL YOK - FAILSAFE`** yazar.
  - Geri viteste arka `1x Beyaz` geri vites LED'i yanar ve arka HC-SR04 mesafesine göre park sensörü bip sıklığı/LED rengi dinamik olarak değişir.

---

## 3. Güç, Pin Güvenliği ve Donanım

- **FPU Olmayan Cortex-M3 Optimizasyonu:** `double` kesinlikle yoktur; tüm hesaplamalar tek duyarlıklı `float` (`atan2f`, `sqrtf`, `fabsf`) kullanır. `64 KB Flash` sınırını korumak için OLED yazdırmada `sprintf` yerine tamsayı ölçekleme kullanılır.
- **5V Toleranslı (FT) Pin Güvenliği:** Ön `HC-SR04 ECHO` (`PB8`, `TIM4_CH3`), Arka `HC-SR04 ECHO` (`PB9`, `TIM4_CH4`) ve `2x LM393 Enkoder` (`PB10`/`PB11`, `EXTI10/11`) hatlarının tamamı STM32F103 datasheet'ine göre **FT (5V toleranslı)** pinlere atanmıştır.
- **30 ms Ping-Pong Akustik Koruma:** Ön ve arka HC-SR04 sensörleri birbirinin yankısını bozmamak için 30 ms arayla sıralı tetiklenir.
- Tüm malzeme listesi, güç katmanı ve eksiksiz pin tabloları [Donanım ve Bağlantı Kılavuzu](docs/hardware_bom_and_wiring.md) içindedir.

---

## 4. Kontrol, Odometri ve Sinyal İşleme

| Modül | Algoritma | Dosya |
| :--- | :--- | :--- |
| Eldiven IMU | 100 Hz 2-Durumlu `[angle, bias]` Kalman + 1 sn Tare | [kalman_imu.c](stm32/common/kalman_imu.c) |
| Çift Ultrasonik | 30 ms Ping-Pong + 5-Örneklemli Medyan + 1D `[d, d_dot]` Kalman | [ultrasonic_filter.c](stm32/common/ultrasonic_filter.c) |
| 2x LM393 Odometri | 1500 us Glitch Reddi + EMA Hız + Düz Gidiş PWM Sync Trim | [wheel_odometry.c](stm32/common/wheel_odometry.c) |
| Çift Yönlü ADAS | Ön & Arka Kapalı Çevrim PD Frenleme + `< 18 cm` Blokaj | [drive_control.c](stm32/common/drive_control.c) |

Detaylı açıklamalar ve 300 DPI doğrulama grafikleri için: [Kontrol ve Sinyal İşleme Dokümanı](docs/control_and_signal_processing.md).

---

## 5. Doğrulama Testleri ve Grafikler

Gömülü C99 modülleri (`stm32/common/` ve `oled_ssd1306.c`) doğrudan **GCC (`-std=c99 -Wall -Wextra -Werror -Wdouble-promotion`)** ile derlenip çalıştırılarak test edilir:

```bash
python -B -m pytest tests/ -v
python -B -m ruff check smart_4wd_vehicle tests analysis
python -B analysis/generate_validation_plots.py
```

---

## 6. Hızlı Başlangıç

1. Windows'ta Python sanal ortamını kurmak için [setup_env.bat](setup_env.bat) dosyasını çalıştırın.
2. Montaj öncesi parça doğrulaması için [component_test/README.md](component_test/README.md) adımlarını izleyin.
3. STM32CubeIDE ile derleme ve pin haritası için [stm32/README.md](stm32/README.md) ve [docs/hardware_bom_and_wiring.md](docs/hardware_bom_and_wiring.md) belgelerine bakın.

---

## 7. Dizin Yapısı

```text
smart-4wd-vehicle/
├── .github/workflows/ci.yml        # Python + GCC C99 -Wdouble-promotion CI hatti
├── analysis/                       # 300 DPI dogrulama grafikleri ureticisi
│   └── figures/                    # fig1..fig4 PNG grafikleri
├── component_test/                 # Sasisiz masaustu (bench) donanim test yazilimi
├── docs/                           # Donanim BOM, pin haritasi, kontrol ve SVG semalar
│   └── assets/                     # smart_4wd_vehicle_*.svg mimari diyagramlari
├── smart_4wd_vehicle/              # C99 modullerinin birebir eslenigi Python paketi
├── stm32/
│   ├── common/                     # SSOT config.h, rf_protocol.h, Kalman, Odometry, ADAS, FSM
│   ├── vehicle/                    # Arac STM32CubeIDE HAL uygulamasi
│   └── glove/                      # Eldiven STM32CubeIDE HAL uygulamasi
└── tests/                          # Kategorize edilmis Pytest ve C99 testleri (control, firmware, platform)
```

---

## 8. Dokümantasyon ve Proje Hafızası

- [Teknik Hafıza ve Mimari Kararlar (AGENTS.md)](AGENTS.md)
- [Donanım BOM, Güç Dağıtımı ve Pin Tabloları](docs/hardware_bom_and_wiring.md)
- [Kontrol Algoritmaları ve Sinyal İşleme](docs/control_and_signal_processing.md)
- [STM32CubeIDE HAL Gömülü Yazılım Kılavuzu](stm32/README.md)
- [Analiz ve Doğrulama Araçları](analysis/README.md)
- [Değişiklik Geçmişi (CHANGELOG.md)](CHANGELOG.md)

---

## 9. Lisans ve Telif Hakkı

Bu proje [MIT Lisansı](LICENSE) kapsamında lisanslanmıştır. Yıldız Teknik Üniversitesi Kontrol ve Otomasyon Mühendisliği Bölümü Mekatronik dersi kapsamında geliştirilmiştir.
