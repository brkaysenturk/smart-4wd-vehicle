# ESP32 & ESP32-C3 SuperMini Gömülü Yazılım Mimarisi (`esp32/`)

Bu dizin; **Araç: `ESP32-WROOM-32` (CP2102, 38-Pin Type-C, Dahili PCB Antenli)** ve **Eldiven: `ESP32-C3 SuperMini` (RISC-V, Dahili Seramik Antenli, Boost'suz `18650 + Korumalı TP4056`)** kartları için **ESP-NOW** haberleşmeli, **sıfır harici kütüphane gerektiren** Arduino IDE (ve opsiyonel PlatformIO) projelerini içerir.

## Dizin Yapısı

```text
esp32/
├── common/                         # Tek kaynak (SSOT) saf C99 cekirdek algoritmalari
│   ├── config.h                    # Tum kalibrasyon, zamanlama, buzzer ve ESP-NOW sabitleri
│   ├── espnow_protocol.h           # 11-byte packed ESP-NOW kontrol paketi + CRC-8
│   ├── kalman_imu.h / .c           # 2-durumlu Adaptive-R Kalman filtresi ve Tare
│   ├── ultrasonic_filter.h / .c    # Medyan-5 + 1D mesafe/hiz Kalman filtresi
│   ├── wheel_odometry.h / .c       # 2x LM393 M/T odometri ve PI duz gidis sync
│   ├── drive_control.h / .c        # Deadzone/Expo, Cift Yonlu PD ADAS, FSM
│   └── oled_ssd1306.h / .c         # Callback tabanli SSD1306/SH1106 I2C surucusu
├── vehicle_esp32/                  # Arac alici dugumu (ESP32-WROOM-32 38-Pin)
│   ├── vehicle_esp32.ino           # LEDC PWM, 2x HC-SR04, 2x SG90, 2x LM393, ESP-NOW RX
│   ├── pins_vehicle.h              # 17 guvenli GPIO pin haritasi (LED'ler devre disi)
│   └── src/common/                 # common/ klasorunun birebir aynasi
├── glove_esp32/                    # Eldiven verici dugumu (ESP32-C3 SuperMini)
│   ├── glove_esp32.ino             # 100 Hz Adaptive-R Kalman + 50 Hz ESP-NOW TX (11 dBm)
│   ├── mpu6050_esp32.h / .cpp      # Harici kutuphanesiz Wire.h MPU-6050 surucusu
│   ├── pins_glove.h                # C3 SuperMini 5 guvenli GPIO (6/10, 3/1/4, durum LED'i yok)
│   └── src/common/                 # Gerekli common/ dosyalarinin birebir aynasi
├── bench_test_esp32/               # Sasisiz masaustu (bench) test sketchi (arac karti)
│   ├── bench_test_esp32.ino
│   ├── pins_vehicle.h
│   └── src/common/
└── platformio.ini                  # Opsiyonel PlatformIO yapilandirmasi
```

## Kritik Donanım Uyarıları

1. **Araç — HC-SR04 ECHO Gerilim Bölücü Zorunludur:** ESP32 pinleri `5V` toleranslı **değildir**. Ön (`GPIO 34`) ve arka (`GPIO 35`) ECHO hatlarının her birine mutlaka `1 kOhm` (seri) + `2 kOhm` (GND) gerilim bölücü takılmalıdır.
2. **Araç — LM393 Enkoderleri 3.3V ile Besleyin:** `GPIO 36` ve `GPIO 39` pinlerine doğrudan `5V` gelmemesi için LM393 modüllerini `3V3` hattından besleyin.
3. **Eldiven — Doğrudan `18650 + Korumalı TP4056 + 470 uF` (Boost YOK):** `ESP32-C3 SuperMini` düşük düşümlü `ME6211` LDO regülatörüne sahip olduğu için `MT3608` boost yükselticiye **gerek yoktur**. `18650` -> korumalı `TP4056` (`B+/B-`, `OUT+/OUT-`) -> ON/OFF Anahtar -> `470 uF` kondansatör -> `C3 SuperMini 5V/GND` şeklinde bağlanır. Kodda `WiFi.setTxPower(WIFI_POWER_11dBm)` ile pil tepe akımları yarıya indirilmiştir.
4. **Kod Yükleme & Şarj Güvenliği:** Bilgisayara USB Type-C takarken veya pili şarj ederken ON/OFF anahtarı mutlaka **KAPALI** olmalıdır. Windows araç kartında (`CP2102`) COM portu görmezse **Silicon Labs CP210x Universal Windows Driver** kurulmalıdır.

## Arduino IDE ile Yükleme

1. **Dosya -> Tercihler -> Ek Kart Yöneticisi URL'leri** alanına ekleyin:
   `https://espressif.github.io/arduino-esp32/package_esp32_index.json`
2. **Kart Yöneticisi**'nden **`esp32 by Espressif Systems`** paketini kurun (v2.x ve v3.x uyumlu; başka hiçbir harici kütüphane gerekmez).
3. **Araç Kartı (`esp32/vehicle_esp32/vehicle_esp32.ino`):**
   - Board: **`ESP32 Dev Module`** (`Flash Size: 4MB`, `Upload Speed: 921600`)
4. **Eldiven Kartı (`esp32/glove_esp32/glove_esp32.ino`):**
   - Board: **`ESP32C3 Dev Module`**
   - **`USB CDC On Boot`: `Enabled`** *(Seri Monitör'ün çalışması için önemli)*

> **Anında Çalışma (Broadcast) & Opsiyonel MAC Kilitleme:** Eldiven varsayılan olarak `FF:FF:FF:FF:FF:FF` broadcast adresiyle Kanal 1 üzerinden eşleşme beklemeden araca doğrudan bağlanır. Aynı sınıfta birden fazla ESP-NOW aracı varsa, araç Seri Monitör'de (`115200 baud`) yazan Wi-Fi MAC adresini `glove_esp32.ino` içindeki `ESPNOW_VEHICLE_MAC` dizisine girip `ESPNOW_USE_FIXED_MAC` değerini `1` yapabilirsiniz.
