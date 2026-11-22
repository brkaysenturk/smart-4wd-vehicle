# STM32F103C8T6 (HAL) Gömülü Yazılım Mimarisi (`firmware`)

Bu dizin, STM32CubeIDE üzerinde derlenmek üzere hazırlanmış modüler C99 HAL kaynak kodlarını içerir. Ortak algoritmalar `firmware/common/` altında izole edilmiş olup GCC ile doğrudan yerel birim testlerinden geçirilir.

## Dizin Yapısı

```text
firmware/
├── common/                         # Donanimdan bagimsiz ortak C99 modulleri
│   ├── config.h                    # SSOT tum kalibrasyon, kontrol ve zamanlama sabitleri
│   ├── rf_protocol.h               # 10-byte packed nRF24L01+ paketi ve checksum
│   ├── kalman_imu.h / .c           # 2-durumlu float Kalman filtresi ve Tare kalibrasyonu
│   ├── ultrasonic_filter.h / .c    # 5-orneklemli medyan + 1D mesafe/hiz Kalman filtresi
│   ├── drive_control.h / .c        # Deadzone/Expo, PD ADAS, Buton ve Durum Makinesi
│   └── nrf24l01.h                  # SPI1 nRF24L01+ surucu basligi
├── vehicle/                        # Arac Alici Dugumu (STM32F103C8T6)
│   └── Core/
│       ├── Inc/main.h              # FT (5V toleransli) pin haritasi ve timer tanimlari
│       ├── Inc/oled_ssd1306.h      # sprintf-siz I2C1 OLED kokpit arayuzu
│       ├── Inc/vehicle_app.h       # Arac uygulama basligi
│       └── Src/
│           ├── main.c              # CubeMX HAL init + TIM4 IC kesmesi + bloklamasiz loop
│           ├── vehicle_app.c       # 100 Hz kontrol, 25 Hz ultrasonik, 10 Hz OLED
│           ├── oled_ssd1306.c      # 5x7 font ve tamsayi kokpit gosterimi
│           └── nrf24l01.c          # SPI1 RX/TX surucu uygulamasi
└── glove/                          # Eldiven Verici Dugumu (STM32F103C8T6)
    └── Core/
        ├── Inc/main.h              # I2C1 MPU-6050, SPI1 nRF24, PB12..PB14 PULLUP butonlar
        ├── Inc/mpu6050.h           # MPU-6050 I2C register haritasi
        ├── Inc/glove_app.h         # Eldiven uygulama basligi
        └── Src/
            ├── main.c              # CubeMX HAL init + bloklamasiz ana dongu
            ├── glove_app.c         # 1 sn acilis Tare kalibrasyonu + 100 Hz Kalman + 50 Hz TX
            ├── mpu6050.c           # 14-byte burst okuma ve float olcekleme
            └── nrf24l01.c          # Ortak SPI1 TX surucu
```

## STM32CubeIDE İçine Aktarım

1. STM32CubeIDE'de `STM32F103C8Tx` hedefiyle iki ayrı proje (`vehicle` ve `glove`) oluşturun; `SYS` -> `Serial Wire`, `RCC` -> `HSE Crystal` (72 MHz PLL), `SPI1`, `I2C1` (400 kHz) ve araç tarafında `TIM2`, `TIM3`, `TIM4` birimlerini etkinleştirin.
2. `firmware/common` klasörünü her iki projenin Include Path listesine (`-I../common`) ekleyin ve `C/C++ Build -> Settings -> MCU GCC Compiler` altında `STM32F103xB` tanımlı olduğundan emin olun.
3. `vehicle/Core` veya `glove/Core` kaynak dosyalarını ilgili projeye bağlayıp derleyin ve ST-Link V2 ile yükleyin.
