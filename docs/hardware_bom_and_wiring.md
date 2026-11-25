# Donanım Malzeme Listesi (BOM), Güç Dağıtımı ve Pin Haritası

Bu belge; **Çift HC-SR04**, **Çift SG90 Servo** ve **2x LM393 (FC-03) Optik Enkoder** eklenmiş nihai donanım malzeme listesini, güç katmanı filtreleme kurallarını ve STM32F103C8T6 (Blue Pill) 5V toleranslı (FT) pin atama tablolarını içerir.

---

## 1. Güncel Malzeme Kontrol Listesi (BOM)

### Kontrol, Haberleşme ve Programlama (Ortak)
- [ ] STM32F103C8T6 (Blue Pill) — 2 adet (72 MHz Cortex-M3, 64 KB Flash / 20 KB RAM)
- [ ] ST-Link V2 Programlayıcı — 1 adet
- [ ] nRF24L01+ (PCB Antenli Siyah Modül) — 2 adet
- [ ] YL-105 nRF24L01 3.3V Regülatörlü Adaptör Kartı — 1 adet (araç tarafı için)

### Araç Tarafı
- [ ] 4WD Çift Katlı Akrilik Şasi + 4x Sarı TT Motor + Tekerlekler + 20 Yarıklı Enkoder Diskleri — 1 set
- [ ] Çift Kanallı Motor Sürücü — 1 adet (L298N veya TB6612FNG)
- [ ] **HC-SR04 Ultrasonik Mesafe Sensörü — 2 adet (1x ön burun, 1x arka tampon)**
- [ ] **SG90 Mikro Servo — 2 adet (1x ön HC-SR04, 1x arka HC-SR04 taraması)**
- [ ] HC-SR04 Sensör Tutucu (Bracket) — 2 adet (ön + arka)
- [ ] **LM393 (FC-03) U-Tipi Optik Hız Sensörü — 2 adet (sol ve sağ enkoder diskleri için)**
- [ ] I2C OLED Ekran (0.96" veya 1.3", 4 pinli) — 1 adet
- [ ] Aktif Buzzer (5V veya 3.3V) — 1 adet
- [ ] Ön/Arka Park Sensörü LED'i — 1x Ortak Katot RGB LED (veya 1x Yeşil + 1x Sarı + 1x Kırmızı 5mm LED)
- [ ] Arka Fren LED'i — 2x 5mm Kırmızı LED (her birinde kendi seri direnci ile paralel, tek GPIO'dan sürülür)
- [ ] Arka Geri Vites LED'i — 1x 5mm Beyaz LED (tek GPIO'dan sürülür)
- [ ] **3S LiPo Pil (11.1V nominal / 12.6V tam şarj, 1000–2200 mAh, 20C+, XT60 konnektörlü)** + XT60 karşı konnektör — 1 set
- [ ] **5A–10A Inline Sigorta (cam veya bıçak tip) + Sigorta Yuvası** — 1 adet (3S LiPo kısa devre koruması)
- [ ] **Yüksek Akım ON/OFF Rocker Anahtar (6A–10A, 12V uyumlu)** — 1 adet (ana kırmızı `+` hatta seri)
- [ ] **1S–8S LiPo Düşük Voltaj Buzzer Alarmı / Voltaj Ölçer** — 1 adet (balans ucuna takılı; 3.5V/hücre uyarı)
- [ ] **3S Balanslı LiPo Şarj Cihazı** (B3 / IMAX B6 vb.) — 1 adet
- [ ] **5V Step-Down (Buck) Regülatör** — 1 adet (LM2596, MP1584 veya XL4015 — `11.1V–12.6V -> 5.00V` için)

### Eldiven Tarafı
- [ ] MPU-6050 (GY-521) IMU Modülü — 1 adet
- [ ] 6x6 mm Taktik Buton (Push Button) — 3 adet (Mod, Hız +, Hız -)
- [ ] 3'lü AA Kapaklı ve Switchli Pil Yuvası + 3x AA Pil *(veya 4xAAA + 1N4007 diyot)*
- [ ] Eldiven — 1 adet

### Pasif Elemanlar, Kablolama ve Montaj
- [ ] 220 Ohm – 330 Ohm Direnç — 8–10 adet (LED'ler için)
- [ ] 10 uF Elektrolitik + 100 nF Seramik Kondansatör — 1'er adet (eldiven nRF24L01+ VCC–GND bacaklarına)
- [ ] 470 uF veya 1000 uF (25V) Elektrolitik Kondansatör — 2 adet (1x araç 5V buck çıkışı, 1x motor sürücü VM girişi; 12.6V + geri-EMF için 25V sınıfı)
- [ ] 100 nF (104) Seramik Kondansatör — 4 adet (4x sarı DC motor terminallerine paralel EMI bastırma için)
- [ ] Dişi-Dişi ve Dişi-Erkek Jumper Kablo Seti, Pertinaks (2 parça), KF301 klemensler, 20–22 AWG ve 24–26 AWG kablolar, makaron, kelepçe.

---

## 2. Güç Dağıtım Mimarisi

![Güç Dağıtım Şeması](assets/smart_4wd_vehicle_power.svg)

### 3S LiPo Güvenlik ve Motor Koruma Kuralları
- **3S LiPo Gerilim Aralığı (`11.1V` nominal / `12.6V` tam şarj / `9.9V` kesim):** Araç güç hattı XT60 konnektör -> `5A–10A` inline sigorta -> yüksek akım ON/OFF anahtarı sırasıyla motor sürücü `VM` girişine ve `5V Buck` regülatör girişine ayrılır.
- **6V TT Motor Koruması (`MAX_PWM = 540 / 999`):** 3S LiPo'nun düşük iç direnci ve `11.1V–12.6V` besleme gerilimi nedeniyle `stm32/common/config.h` içinde `MAX_PWM = 540` (`~%54` görev döngüsü = nominal `6.00V` / tam şarj `~6.81V` etkin motor gerilimi) ve `MIN_PWM = 250` olarak sınırlandırılmıştır.
- **TB6612FNG / Buck Sınırları:** TB6612FNG `VM` hattı `12.6V` tam şarjda güvenli aralıktadır (`<= 13.5V` önerilen, `15V` mutlak sınır); `VM` girişine paralel `470 uF 25V` kondansatör endüktif geri-EMF sıçramalarını bastırır. `5V Buck` çıkışı STM32 bağlanmadan önce multimetreyle tam `5.00V` olarak ayarlanmalıdır; **3S LiPo hiçbir koşulda doğrudan STM32 `5V` pinine bağlanmaz.**
- **Hücre Koruması:** Balans ucuna takılan LiPo alarmı `3.5V/hücre` (`10.5V`) eşiğine ayarlanır; sürüş sırasında hücre başına `3.3V` (`9.9V` toplam) altına inilmeden pil değiştirilir.

---

## 3. STM32F103C8T6 Pin Bağlantı Tabloları

### Araç Düğümü (`stm32/vehicle/Core/Inc/main.h`)

> **Önemli CubeMX / HAL Notu:** `PB3` (`NRF_CE`) ve `PB4` (`REAR_TRIG`) pinlerinin GPIO olarak kullanılabilmesi için `MX_GPIO_Init()` içinde `__HAL_AFIO_REMAP_SWJ_NOJTAG()` (CubeMX: `SYS -> Debug: Serial Wire`) aktifleştirilmiştir.

| Bileşen | STM32 Pini | Donanım Birimi / Türü | 5V Tolerans (FT) | Görev |
| :--- | :--- | :--- | :--- | :--- |
| Sol Motor PWM | `PA0` | `TIM2_CH1` | Hayır (3.3V çıkış) | Sol motor hız PWM'i |
| Sağ Motor PWM | `PA1` | `TIM2_CH2` | Hayır (3.3V çıkış) | Sağ motor hız PWM'i |
| Sol Motor IN1 / IN2 | `PA2` / `PA3` | GPIO Çıkış | Hayır | Sol motor yön kontrolü |
| Sağ Motor IN1 / IN2 | `PB12` / `PB13` | GPIO Çıkış | Evet (FT) | Sağ motor yön kontrolü |
| Motor Sürücü STBY | `PB14` | GPIO Çıkış | Evet (FT) | TB6612FNG Standby (HIGH = Aktif) |
| **Ön SG90 Servo** | **`PB0`** | **`TIM3_CH3` (50 Hz)** | Hayır (3.3V çıkış) | Ön tarama servosu (0°/90°/180°) |
| **Arka SG90 Servo** | **`PB1`** | **`TIM3_CH4` (50 Hz)** | Hayır (3.3V çıkış) | Arka tarama servosu (0°/90°/180°) |
| **Ön HC-SR04 ECHO** | **`PB8`** | **`TIM4_CH3` Input Capture** | **Evet (FT)** | Ön 5V Echo darbe ölçümü (us hassasiyet) |
| **Arka HC-SR04 ECHO** | **`PB9`** | **`TIM4_CH4` Input Capture** | **Evet (FT)** | Arka 5V Echo darbe ölçümü (us hassasiyet) |
| Ön HC-SR04 TRIG | `PB5` | GPIO Çıkış | Hayır (3.3V çıkış) | Ön 10 us tetikleme darbesi |
| Arka HC-SR04 TRIG | `PB4` | GPIO Çıkış | Evet (FT) | Arka 10 us tetikleme darbesi (SWD-Only) |
| **Sol LM393 Enkoder** | **`PB10`** | **`EXTI10` (Rising Edge)** | **Evet (FT)** | Sol 20 yarıklı optik hız/mesafe sensörü |
| **Sağ LM393 Enkoder** | **`PB11`** | **`EXTI11` (Rising Edge)** | **Evet (FT)** | Sağ 20 yarıklı optik hız/mesafe sensörü |
| OLED SCL / SDA | `PB6` / `PB7` | `I2C1` (400 kHz) | Evet (FT) | Kokpit ekranı (SSD1306 / SH1106) |
| nRF24L01+ SPI1 | `PA4..PA7` + `PB3` | `SPI1` + CE | 3.3V (`PB3` FT) | CSN(`PA4`), SCK(`PA5`), MISO(`PA6`), MOSI(`PA7`), CE(`PB3`) |
| Park LED (G/Y/R) | `PB15` / `PA8` / `PA9` | GPIO Çıkış | Evet (FT) | Yeşil / Sarı / Kırmızı park göstergesi |
| Arka Fren LED (2x Kırmızı) | `PA10` | GPIO Çıkış | Evet (FT) | Paralel 2x Kırmızı fren lambası |
| Arka Geri Vites LED | `PA11` | GPIO Çıkış | Evet (FT) | 1x Beyaz geri vites lambası |
| Aktif Buzzer | `PA12` | GPIO Çıkış | Evet (FT) | Park, geri vites, failsafe ve self-test |
| Dahili Durum LED'i | `PC13` | GPIO Çıkış | Hayır | Blue Pill dahili LED (Aktif LOW) |

### Eldiven Düğümü (`stm32/glove/Core/Inc/main.h`)

| Bileşen | STM32 Pini | Donanım Birimi / Türü | Görev |
| :--- | :--- | :--- | :--- |
| MPU-6050 SCL / SDA | `PB6` / `PB7` | `I2C1` (400 kHz, FT) | İvmeölçer ve jiroskop veri okuma |
| nRF24L01+ SPI1 | `PA4..PA7` + `PB1` | `SPI1` + CE | Kablosuz TX veri gönderimi |
| Buton 1 (Mod) | `PB12` | `GPIO_PULLUP` | Sadece mod geçişi (Mod 1 -> 2 -> 3 -> 4) |
| Buton 2 (Hız +) | `PB13` | `GPIO_PULLUP` | Sadece Mod 1'de sabit hızı +%10 artırır |
| Buton 3 (Hız -) | `PB14` | `GPIO_PULLUP` | Sadece Mod 1'de sabit hızı -%10 azaltır |
| Kalibrasyon LED'i | `PC13` | GPIO Çıkış | Açılış ~1 sn Tare kalibrasyon göstergesi |
