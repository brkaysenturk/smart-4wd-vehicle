# Donanım Malzeme Listesi (BOM), Güç Dağıtımı ve Pin Haritası

Bu belge; araç ve eldiven düğümlerinin eksiksiz malzeme kontrol listesini, güç katmanı filtreleme kurallarını, kablo kesiti standartlarını ve STM32F103C8T6 (Blue Pill) 5V toleranslı (FT) pin atama tablolarını içerir.

---

## 1. Güncel Malzeme Kontrol Listesi (BOM)

### Kontrol, Haberleşme ve Programlama (Ortak)
- [ ] STM32F103C8T6 (Blue Pill) — 2 adet (72 MHz Cortex-M3, 64 KB Flash / 20 KB RAM)
- [ ] ST-Link V2 Programlayıcı — 1 adet
- [ ] nRF24L01+ (PCB Antenli Siyah Modül) — 2 adet
- [ ] YL-105 nRF24L01 3.3V Regülatörlü Adaptör Kartı — 1 adet (araç tarafı için)

### Araç Tarafı
- [ ] 4WD Çift Katlı Akrilik Şasi + 4x Sarı TT Motor + Tekerlekler + Enkoder Diskleri — 1 set
- [ ] Çift Kanallı Motor Sürücü — 1 adet (L298N veya TB6612FNG)
- [ ] HC-SR04 Ultrasonik Mesafe Sensörü — 1 adet (ön burun)
- [ ] SG90 Mikro Servo — 1 adet
- [ ] HC-SR04 Mavi Akrilik Sensör Tutucu (Bracket) — 1 adet
- [ ] I2C OLED Ekran (0.96" veya 1.3", 4 pinli) — 1 adet
- [ ] Aktif Buzzer (5V veya 3.3V) — 1 adet
- [ ] Ön Park Sensörü LED'i — 1x Ortak Katot RGB LED (veya 1x Yeşil + 1x Sarı + 1x Kırmızı 5mm LED)
- [ ] Arka Fren LED'i — 2x 5mm Kırmızı LED (her birinde kendi seri direnci ile paralel, tek GPIO'dan sürülür)
- [ ] Arka Geri Vites LED'i — 1x 5mm Beyaz LED (tek GPIO'dan sürülür)
- [ ] 6'lı AA Kapaklı ve Switchli Pil Yuvası (IC125B S) — 1 adet (veya 4'lü + 2'li AA seri, biri switchli)
- [ ] AA Alkalin Pil (Duracell/Varta vb.) — 6 adet
- [ ] 5V Step-Down (Buck) Regülatör — 1 adet (LM2596, MP1584 veya XL4015)

### Eldiven Tarafı
- [ ] MPU-6050 (GY-521) IMU Modülü — 1 adet
- [ ] 6x6 mm Taktik Buton (Push Button) — 3 adet (Mod, Hız +, Hız -)
- [ ] 3'lü AA Kapaklı ve Switchli Pil Yuvası — 1 adet
- [ ] AA Alkalin Pil (Duracell/Varta vb.) — 3 adet
- [ ] Eldiven — 1 adet

### Pasif Elemanlar, Kablolama ve Montaj
- [ ] 220 Ohm – 330 Ohm Direnç — 8–10 adet (LED'ler için)
- [ ] 10 uF Elektrolitik + 100 nF Seramik Kondansatör — 1'er adet (eldiven nRF24L01+ VCC–GND bacaklarına)
- [ ] 470 uF veya 1000 uF (16V/25V) Elektrolitik Kondansatör — 1 adet (araç 5V buck çıkışına)
- [ ] 100 nF (104) Seramik Kondansatör — 4 adet (Önerilen: 4x sarı DC motorun terminallerine paralel EMI bastırma için)
- [ ] Dişi-Dişi ve Dişi-Erkek Jumper Kablo Seti — 1'er set
- [ ] Delikli Plaket (Pertinaks) + 2.54 mm Dişi/Erkek Header (1x ve 2x4) — 2 parça (araç güç barası + eldiven kartı)
- [ ] 2'li / 3'lü Klemens (KF301 veya Yaylı Klemens / Wago)
- [ ] 20–22 AWG Çok Damarlı Esnek Kablo (Kırmızı / Siyah) — yüksek akım motor/güç hatları için
- [ ] 24–26 AWG İnce Çok Damarlı Esnek Kablo — eldiven parmak butonları ve arka/ön LED hatları için
- [ ] Isıyla Daralan Makaron (2 mm – 4 mm), ince plastik kelepçe, sıcak silikon, çift taraflı köpük bant

### Opsiyonel Parçalar (İleri Aşama Genişleme)
- [ ] HC-SR04 Ultrasonik Mesafe Sensörü — 1 adet (arka tampona gerçek arka park sensörü için)
- [ ] LM393 (FC-03) U-Tipi Optik Hız Sensörü — 2 adet (şasideki 20 yarıklı enkoder diskleri için)
- [ ] BC547 / 2N2222 NPN Transistör + 1 kOhm Direnç — 1'er adet (5V buzzer'ı STM32 pinini zorlamadan sürmek için)

---

## 2. Güç Dağıtım Mimarisi

![Güç Dağıtım Şeması](assets/guc_dagitim_semasi.svg)

```text
[6xAA 9V Switchli Pil (IC125B S)]
   ├──(+)──► Motor Sürücü (VM / 12V girişi) ──► 4x DC Motor (Sağ 2 paralel, Sol 2 paralel)
   └──(+)──► 5V Buck Regülatör (+ 470-1000 uF çıkış kondansatörü)
                ├──► STM32 Blue Pill (5V pini) ──► [Dahili 3.3V] ──► OLED (VCC), Opsiyonel LM393
                ├──► SG90 Servo (Kırmızı)
                ├──► HC-SR04 (VCC)
                ├──► YL-105 Adaptör (VCC) ──► [Dahili 3.3V] ──► nRF24L01+
                └──► Aktif Buzzer (+) [Transistörlü sürüşte]
* Tüm GND hatları tek bir ortak yıldız GND barasında birleştirilir.

[3xAA 4.5V Switchli Pil]
   └──(+)──► STM32 Blue Pill (5V pini)
                └──► [Dahili 3.3V pini]
                        ├──► nRF24L01+ (VCC) + [10 uF // 100 nF kondansatör]
                        └──► MPU-6050 / GY-521 (VCC)
```

---

## 3. STM32F103C8T6 Pin Bağlantı Tabloları

### Araç Düğümü (`firmware/vehicle/Core/Inc/main.h`)

| Bileşen | STM32 Pini | Donanım Birimi / Türü | 5V Tolerans (FT) | Görev |
| :--- | :--- | :--- | :--- | :--- |
| Sol Motor PWM | `PA0` | `TIM2_CH1` | Hayır (3.3V çıkış) | Sol motor hız PWM'i |
| Sağ Motor PWM | `PA1` | `TIM2_CH2` | Hayır (3.3V çıkış) | Sağ motor hız PWM'i |
| Sol Motor IN1 / IN2 | `PA2` / `PA3` | GPIO Çıkış | Hayır | Sol motor yön kontrolü |
| Sağ Motor IN1 / IN2 | `PB12` / `PB13` | GPIO Çıkış | Evet (FT) | Sağ motor yön kontrolü |
| Motor Sürücü STBY | `PB14` | GPIO Çıkış | Evet (FT) | TB6612FNG Standby (HIGH = Aktif) |
| SG90 Servo PWM | `PB0` | `TIM3_CH3` (50 Hz) | Hayır (3.3V çıkış) | Ön tarama servosu (0°/90°/180°) |
| **HC-SR04 ECHO** | **`PB8`** | **`TIM4_CH3` Input Capture** | **Evet (FT)** | **5V Echo darbe ölçümü (us hassasiyet)** |
| HC-SR04 TRIG | `PB9` | GPIO Çıkış | Evet (FT) | 10 us ultrasonik tetikleme darbesi |
| OLED SCL / SDA | `PB6` / `PB7` | `I2C1` (400 kHz) | Evet (FT) | Kokpit ekranı (SSD1306 / SH1106) |
| nRF24L01+ SPI1 | `PA4..PA7` + `PB1` | `SPI1` + CE | 3.3V | CSN(`PA4`), SCK(`PA5`), MISO(`PA6`), MOSI(`PA7`), CE(`PB1`) |
| Ön Park LED (G/Y/R) | `PB15` / `PA8` / `PA9` | GPIO Çıkış | Evet (FT) | Yeşil / Sarı / Kırmızı park göstergesi |
| Arka Fren LED (2x Kırmızı) | `PA10` | GPIO Çıkış | Evet (FT) | Paralel 2x Kırmızı fren lambası |
| Arka Geri Vites LED | `PA11` | GPIO Çıkış | Evet (FT) | 1x Beyaz geri vites lambası |
| Aktif Buzzer | `PA12` | GPIO Çıkış | Evet (FT) | Park, geri vites, failsafe ve self-test |
| Rezerve Enkoder (Sol/Sağ) | `PB10` / `PB11` | `EXTI10` / `EXTI11` | Evet (FT) | İleride eklenecek 2x LM393/FC-03 |
| Dahili Durum LED'i | `PC13` | GPIO Çıkış | Hayır | Blue Pill dahili LED (Aktif LOW) |

### Eldiven Düğümü (`firmware/glove/Core/Inc/main.h`)

| Bileşen | STM32 Pini | Donanım Birimi / Türü | Görev |
| :--- | :--- | :--- | :--- |
| MPU-6050 SCL / SDA | `PB6` / `PB7` | `I2C1` (400 kHz, FT) | İvmeölçer ve jiroskop veri okuma |
| nRF24L01+ SPI1 | `PA4..PA7` + `PB1` | `SPI1` + CE | Kablosuz TX veri gönderimi |
| Buton 1 (Mod) | `PB12` | `GPIO_PULLUP` | Sadece mod geçişi (Mod 1 -> 2 -> 3 -> 4) |
| Buton 2 (Hız +) | `PB13` | `GPIO_PULLUP` | Sadece Mod 1'de sabit hızı +%10 artırır |
| Buton 3 (Hız -) | `PB14` | `GPIO_PULLUP` | Sadece Mod 1'de sabit hızı -%10 azaltır |
| Kalibrasyon LED'i | `PC13` | GPIO Çıkış | Açılış ~1 sn Tare kalibrasyon göstergesi |
