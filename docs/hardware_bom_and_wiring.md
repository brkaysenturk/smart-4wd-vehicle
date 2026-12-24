# Donanım Malzeme Listesi (BOM), Güç Dağıtımı ve Pin Haritası

Bu belge; **Araç: `ESP32-WROOM-32` (CP2102, 38-Pin Type-C, Dahili PCB Antenli)** ve **Eldiven: `ESP32-C3 SuperMini` (RISC-V, Dahili Seramik Antenli)** tabanlı, **ESP-NOW** haberleşmeli, **Çift HC-SR04**, **Çift SG90 Servo** ve **2x LM393 (FC-03) Optik Enkoder** donanımlı nihai malzeme listesini, güç katmanı filtreleme kurallarını ve pin atama tablolarını içerir.

> **KRİTİK DONANIM UYARILARI:**
> 1. **ESP32 Pinleri 5V Toleranslı DEĞİLDİR:** Araçta Ön (`GPIO 34`) ve arka (`GPIO 35`) HC-SR04 `ECHO` hatlarının her birine mutlaka **`1 kOhm` (seri) + `2 kOhm` (GND)** gerilim bölücü bağlayın (`5V -> ~3.33V`).
> 2. **2x LM393 Enkoderleri 3.3V ile Besleyin:** `GPIO 36` ve `GPIO 39` pinlerine doğrudan `5V` gelmemesi için LM393 modüllerinin `VCC` ucunu ESP32 `3V3` hattına bağlayın.
> 3. **Eldivende Boost Gerekmez (`ESP32-C3 SuperMini`):** `C3 SuperMini` üzerindeki düşük düşümlü `ME6211` LDO regülatör `1x 18650 (3.7V–4.2V)` ile doğrudan `5V` pininden çalışır (`MT3608` gerekmez). Ancak **`3V3` pinine asla doğrudan `18650` bağlamayın!**

---

## 1. Güncel Malzeme Kontrol Listesi (BOM)

### Kontrol ve Kablosuz Haberleşme
- [ ] **Araç: `ESP32-WROOM-32` (CP2102, 38-Pin Type-C, Dahili PCB Antenli)** — 1 adet
- [ ] **Eldiven: `ESP32-C3 SuperMini` (RISC-V, Type-C, Dahili Antenli)** — 1 adet

### Araç Tarafı
- [ ] 4WD Çift Katlı Akrilik Şasi + 4x Sarı TT Motor + Tekerlekler + 20 Yarıklı Enkoder Diskleri — 1 set
- [ ] Çift Kanallı Motor Sürücü — 1 adet (`TB6612FNG` önerilir veya `L298N`; TB6612FNG `STBY` -> `3V3`)
- [ ] **HC-SR04 Ultrasonik Mesafe Sensörü — 2 adet (1x ön burun, 1x arka tampon)**
- [ ] **SG90 Mikro Servo — 2 adet (1x ön HC-SR04, 1x arka HC-SR04 taraması; `10°–170°` yumuşak hız sınırı)**
- [ ] HC-SR04 Sensör Tutucu (Bracket) — 2 adet (ön + arka)
- [ ] **LM393 (FC-03) U-Tipi Optik Hız Sensörü — 2 adet (sol ve sağ enkoder diskleri, 3.3V besleme, `FALLING` kesme)**
- [ ] I2C OLED Ekran (SH1106 1.3" 128x64, 4 pinli, 3.3V — kodda `OLED_CONTROLLER_SH1106=1`; 0.96" SSD1306 icin `0`) — 1 adet
- [ ] Pasif Buzzer (LEDC 2500 Hz, 3.3V/5V modül veya 2-pin piezo + 100 Ohm / NPN transistör) — 1 adet
- [ ] **3S LiPo Pil (11.1V nominal / 12.6V tam şarj, 1000–2200 mAh, 20C+, XT60 konnektörlü)** + XT60 karşı konnektör — 1 set
- [ ] **5A–10A Inline Sigorta (cam veya bıçak tip) + Sigorta Yuvası** — 1 adet
- [ ] **Yüksek Akım ON/OFF Rocker Anahtar (6A–10A, 12V uyumlu)** — 1 adet (ana kırmızı `+` hatta seri)
- [ ] **1S–8S LiPo Düşük Voltaj Buzzer Alarmı / Voltaj Ölçer** — 1 adet (balans ucuna takılı; 3.5V/hücre uyarı)
- [ ] **3S Balanslı LiPo Şarj Cihazı** (B3 / IMAX B6 vb.) — 1 adet
- [ ] **5V Step-Down (Buck) Regülatör** — 1 adet (LM2596, MP1584 veya XL4015 — `11.1V–12.6V -> 5.00V`)

### Eldiven Tarafı (`ESP32-C3 SuperMini` — Boost YOK)
- [ ] MPU-6050 (GY-521) IMU Modülü — 1 adet (`3V3` besleme)
- [ ] 6x6 mm Taktik Buton (Push Button) — 3 adet (Mod, Hız +, Hız -)
- [ ] **1x `18650` Li-ion Pil (3.7V, 2000–3000 mAh) + Tekli `18650` Pil Yuvası** — 1 set
- [ ] **1x Korumalı `TP4056` Şarj Kartı** (6 pinli, `DW01A + 8205A` korumalı, `B+/B-` ve `OUT+/OUT-` çıkışlı)
- [ ] **1x `470 uF` (10V veya 16V) Elektrolitik Kondansatör** (anlık TX akım darbesini emmek için `5V–GND` arasına)
- [ ] *(Opsiyonel)* `100 uF` + `100 nF` seramik kondansatör (`3V3–GND` arasına)
- [ ] Fiziksel ON/OFF Anahtarı + Eldiven — 1 adet

### Pasif Elemanlar, Kablolama ve Montaj
- [ ] **2x `1 kOhm` + 2x `2 kOhm` Direnç** — 2x HC-SR04 `ECHO` gerilim bölücüsü (`5V -> ~3.33V`) için **ZORUNLU**
- [ ] `470 uF` veya `1000 uF` (`25V`) Elektrolitik Kondansatör — 2 adet (1x araç 5V buck çıkışı, 1x motor sürücü `VM` girişi)
- [ ] `100 nF` (104) Seramik Kondansatör — 4 adet (4x sarı DC motor terminallerine paralel EMI bastırma için)
- [ ] USB Type-C Veri Kablosu, Dişi-Dişi / Dişi-Erkek Jumper Kablolar, Pertinaks (2 parça), KF301 klemensler, 20–22 AWG ve 24–26 AWG kablolar, makaron, kelepçe.

> **Not:** Nihai v2.0 araç donanımında harici park/yaklaşma sensörü LED'leri, fren LED'leri ve geri vites LED'i (seri dirençleriyle birlikte) iptal edilmiştir; akustik uyarı pasif buzzer (`GPIO 23`) ve görsel durum OLED ekran (`GPIO 21/22`) üzerinden sağlanır.

---

## 2. Güç Dağıtım Mimarisi

![Güç Dağıtım Şeması](assets/smart_4wd_vehicle_power.svg)

### 3S LiPo Araç Güvenliği ve 1S 18650 Eldiven Beslemesi
- **Araç (`3S LiPo = 11.1V nominal / 12.6V tam şarj / 9.9V kesim`):** XT60 konnektör -> `5A–10A` inline sigorta -> yüksek akım ON/OFF anahtarı sırasıyla motor sürücü `VM` girişine ve `5V Buck` regülatör girişine ayrılır. `6V` TT motorları korumak için `MAX_PWM = 540/999` ve `MIN_PWM = 250/999` uygulanır. `5V Buck` çıkışı ESP32 bağlanmadan önce tam `5.00V` ayarlanmalıdır.
- **Eldiven (`18650 -> Korumalı TP4056 -> ON/OFF Anahtar -> 470 uF -> C3 SuperMini 5V`):** `C3 SuperMini` üzerindeki düşük düşümlü `ME6211` LDO sayesinde boost yükselticiye gerek yoktur; `~%85-90` verimlilikle ve anahtarlama gürültüsü olmadan çalışır. Yazılımda `WiFi.setTxPower(WIFI_POWER_11dBm)` ile tepe akımı düşürülür. **Kod yüklerken ve pili şarj ederken ON/OFF anahtarı daima KAPALI olmalıdır.**

---

## 3. Pin Bağlantı Tabloları

### Araç Düğümü (`ESP32-WROOM-32 CP2102 38-Pin`, `esp32/vehicle_esp32/pins_vehicle.h`)

> **Not:** `GPIO 0, 1, 3, 6-11, 12` pinleri boot/flash/UART güvenliği nedeniyle **boş bırakılmıştır** (**17 güvenli GPIO**). `TB6612FNG` kullanılıyorsa **`STBY` pinini doğrudan `3V3` hattına** bağlayın. Nihai v2.0 donanımında harici park, fren ve geri vites LED'leri kullanılmamaktadır.

| Bileşen | ESP32 Pini | Donanım Birimi / Türü | Gerilim Koruması | Görev |
| :--- | :--- | :--- | :--- | :--- |
| Sol Motor PWM (`PWMA`) | `GPIO 25` | `LEDC` (1 kHz, 10-bit) | 3.3V çıkış | Sol motor hız PWM'i (`0..999`) |
| Sağ Motor PWM (`PWMB`) | `GPIO 14` | `LEDC` (1 kHz, 10-bit) | 3.3V çıkış | Sağ motor hız PWM'i (`0..999`) |
| Sol Motor `AIN1` / `AIN2` | `GPIO 26` / `GPIO 27` | GPIO Çıkış | 3.3V çıkış | Sol motor yön kontrolü |
| Sağ Motor `BIN1` / `BIN2` | `GPIO 13` / `GPIO 32` | GPIO Çıkış | 3.3V çıkış | Sağ motor yön kontrolü |
| Motor Sürücü STBY | `3V3` | Sabit HIGH | 3.3V | TB6612FNG Standby (aktif) |
| **Ön SG90 Servo** | **`GPIO 18`** | **`LEDC` (50 Hz, 16-bit)** | 3.3V çıkış (5V servo) | Ön tarama servosu (`10°–170°`, `80 deg/s`) |
| **Arka SG90 Servo** | **`GPIO 19`** | **`LEDC` (50 Hz, 16-bit)** | 3.3V çıkış (5V servo) | Arka tarama servosu (`10°–170°`, `80 deg/s`) |
| Ön HC-SR04 TRIG | `GPIO 16` | GPIO Çıkış | 3.3V çıkış | Ön 12 us tetikleme darbesi |
| Arka HC-SR04 TRIG | `GPIO 17` | GPIO Çıkış | 3.3V çıkış | Arka 12 us tetikleme darbesi |
| **Ön HC-SR04 ECHO** | **`GPIO 34`** | **Input-Only + `CHANGE` ISR** | **`1k / 2k` bölücü ŞART** | Ön Echo darbe ölçümü (us hassasiyet) |
| **Arka HC-SR04 ECHO** | **`GPIO 35`** | **Input-Only + `CHANGE` ISR** | **`1k / 2k` bölücü ŞART** | Arka Echo darbe ölçümü (us hassasiyet) |
| **Sol LM393 Enkoder** | **`GPIO 36` (VP)** | **Input-Only + `FALLING` ISR** | **LM393 `3V3` ile besle** | Sol 20 yarıklı optik hız/mesafe sensörü |
| **Sağ LM393 Enkoder** | **`GPIO 39` (VN)** | **Input-Only + `FALLING` ISR** | **LM393 `3V3` ile besle** | Sağ 20 yarıklı optik hız/mesafe sensörü |
| OLED SDA / SCL | `GPIO 21` / `GPIO 22` | `I2C` (400 kHz / 100 kHz yedek) | 3.3V | Kokpit ekranı (SH1106 / SSD1306) |
| Pasif Buzzer | `GPIO 23` | `LEDC` (2500 Hz, 8-bit) | 3.3V çıkış | Park, geri vites, failsafe ve self-test |

### Eldiven Düğümü (`ESP32-C3 SuperMini`, `esp32/glove_esp32/pins_glove.h`)

> **Not:** `GPIO 2`, `GPIO 8` ve `GPIO 9` (BOOT) strapping pinleri güvenli açılış için **boş bırakılmıştır** (**5 güvenli GPIO**; durum LED'i devre dışı: `PIN_CALIB_LED = -1`).

| Bileşen | C3 SuperMini Pini | Donanım Birimi / Türü | Görev |
| :--- | :--- | :--- | :--- |
| MPU-6050 SDA / SCL | `GPIO 6` / `GPIO 10` | `I2C` (400 kHz, `3V3` + `i2c_bus_recover`) | İvmeölçer ve jiroskop 14-byte okuma |
| Buton 1 (Mod) | `GPIO 3` | `INPUT_PULLUP` (-> `GND`) | Mod geçişi (`Mod 1 -> 2 -> 3 -> 4 -> 1`) |
| Buton 2 (Yukarı / Aksiyon) | `GPIO 1` | `INPUT_PULLUP` (-> `GND`) | M1: Hız+, M2: Tavan+, M3: Başlat/Duraklat, M4: Sağ/Sol |
| Buton 3 (Aşağı / Hız / Başlat) | `GPIO 4` | `INPUT_PULLUP` (-> `GND`) | M1: Hız-, M2: Tavan-, M3: Hız 50/65/40, M4: Başlat/Durdur |

### HC-SR04 ECHO Gerilim Bölücü Bağlantısı (`2x`)
```text
HC-SR04 ECHO (5V) ---[ 1 kOhm ]---+---> ESP32 GPIO 34 (Ön) / GPIO 35 (Arka)  (~3.33V)
                                  |
                              [ 2 kOhm ]
                                  |
                                 GND (Ortak Toprak)
```
