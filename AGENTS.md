# ESP32-WROOM-32 (CP2102) & ESP-NOW Tabanlı Eldiven Kontrollü Akıllı Otonom 4WD Araç

## Kapsamlı Proje Hafızası, Mimari Kararlar ve Gelişim Dokümanı (AGENTS.md)

> Bu doküman; Mekatronik dersi kapsamında geliştirilen iki düğümlü akıllı araç projesinin tüm donanım (**Araç: ESP32-WROOM-32 CP2102 38-Pin + Eldiven: ESP32-C3 SuperMini + 2x HC-SR04 + 2x SG90 Servo + 2x LM393 Optik Enkoder**), güç elektroniği, 3.3V pin güvenliği, kontrol teorisi, durum makinesi kararlarını ve kodlama kurallarını içeren tek teknik hafızadır.

---

## 1. Kesin Biçimlendirme ve Mühendislik Kuralları (STRICT)

- **ÖNBELLEK YAZMA:** `setup_env.bat` proje ortamını kurarken Python bytecode, Ruff ve pip önbelleklerini kapatır. VS Code proje terminalleri de bu önbellekleri kapatır; pytest disk önbelleği proje ayarında kapalıdır. Bilgisayarın genel ortam değişkenlerini veya başka projelerin önbelleklerini değiştirmeyin.
- **ASLA LATEX VEYA DOLAR İŞARETİ KULLANILMAYACAK:** Tüm matematiksel ifadeler, açılar, birimler ve formüller düz metin olarak yazılacaktır (`45 derece`, `50 Hz`, `u(t) = Kp * e(t) + Kd * de(t)/dt`, `10 uF`, `+/- 12 derece`).
- **GIT COMMIT DİLİ VE FORMATI (STRICT ENGLISH):** Tüm Git commit mesajları istisnasız İngilizce ve Conventional Commits formatında (`feat:`, `fix:`, `docs:`, `refactor:`, `chore:`, `test:`) yazılacaktır.
- **SAF C99 / TEK DUYARLIKLI `float` KURALI:** Çekirdek C/C++ kodlarında (`esp32/common/`, `*.c`, `*.h`, `*.cpp`) kesinlikle `double` kullanılmayacaktır. Tüm sabitler `f` sonekli `float` ve tüm matematik çağrıları tek duyarlıklıdır (`atan2f`, `sqrtf`, `fabsf`). GCC test derlemesi `-Wdouble-promotion -Werror` bayrağıyla bunu zorunlu tutar. (Arduino `.ino` içinde yalnızca `Serial.printf` değişken argümanlı USB telemetri dönüşümünde `(double)` dökümü kabul edilir.)
- **`sprintf` YASAĞI:** OLED kokpit sürücüsü (`oled_ssd1306.c`) ve tüm `esp32/` kaynakları `sprintf`/`snprintf` kullanmaz; özel tamsayı dönüştürücüleri (`OLED_FormatUint`, `OLED_FormatSignedInt`) ile çalışır.
- **BLOKLAMASIZ `loop()` MİMARİSİ (`delay()` YASAĞI):** Araç ve eldiven ana döngülerinde (`loop()`) bloklayıcı gecikme bulunmaz; tüm görevler `millis()`, `esp_timer_get_time()`, `LEDC` PWM (Motor 1 kHz 10-bit, Servo 50 Hz 16-bit), `IRAM_ATTR` Echo/Encoder kesmeleri ve bağlantısız `ESP-NOW` geri çağrımları ile yönetilir. (Tek seferlik açılış OLED güç oturması için `setup()` içindeki kısa `delay(100U)`/`delay(50U)` izin verilir.)
- **3.3V PİN GÜVENLİĞİ VE DAHİLİ PCB ANTEN (v2.0 Nihai Harita):**
  - `ESP32-WROOM-32 (CP2102)` modülünde dahili `2.4 GHz` PCB anten vardır; **harici anten gerekmez**. Windows'ta COM portu görünmezse Silicon Labs CP210x sürücüsü kurulmalıdır.
  - **Araç (`17` güvenli GPIO):** Motorlar `PWMA=25`, `PWMB=14`, `AIN1/AIN2=26/27`, `BIN1/BIN2=13/32`; `SG90` Ön/Arka `18/19` (`10..170 deg`, `80 deg/s`); `HC-SR04` TRIG `16/17`, ECHO `34/35` (**`1 kOhm` seri + `2 kOhm` GND bölücü ZORUNLU**); `LM393` (`3V3` besleme, `FALLING` ISR) `36/39`; `OLED` `21/22` (`400 kHz`, `100 kHz` yedek); `Pasif Buzzer` `23`. Harici park/fren/geri vites LED'leri nihai v2.0 donanımında devre dışıdır.
  - **Eldiven (`5` güvenli GPIO):** `MPU-6050` `SDA=6 / SCL=10` (`i2c_bus_recover()` + Z ekseninde `+90 deg` dönüşüm); Butonlar `Mod=3`, `Yukarı=1`, `Aşağı=4`. Strapping pinleri `GPIO 2, 8, 9` boştur (`PIN_CALIB_LED = -1`).
  - Araçta `TB6612FNG` `STBY` pini doğrudan `3V3` hattına bağlanır. Strapping/Flash pinleri (`GPIO 0, 1, 3, 6-11, 12`) araçta boş bırakılmıştır.

---

## 2. Donanım ve Güç Mimarisi Kararları

- **Araç Gücü (`3S LiPo = 11.1V nominal / 12.6V tam şarj / 9.9V kesim`):** XT60 konnektör sonrasında kırmızı (+) hatta seri `5A-10A` inline sigorta ve yüksek akım (`6A-10A`) ON/OFF anahtarı bulunur; balans ucunda `3.5V/hücre` LiPo alarmı takılıdır. Ana hat motor sürücüyü (`TB6612FNG` / `L298N`, `VM` üzerinde `470 uF 25V` kondansatör) ve `5V Buck` regülatörü besler. `6V` sarı TT motorları korumak için `MAX_PWM = 540/999` (`~6.0V` etkin gerilim) ve `MIN_PWM = 250/999` sınırları uygulanır. Buck çıkışındaki `470-1000 uF (25V)` kondansatör 2x SG90 servo ve ESP32 ani akım darbelerinde reseti önler; Self-Test sırasında iki servo **aynı anda değil sırayla** taranır.
- **30 ms Ping-Pong Akustik Çakışma Önleme:** Ön ve arka HC-SR04 sensörleri aynı anda tetiklenmez; `ULTRASONIC_PINGPONG_MS (30 ms)` arayla sıralı tetiklenir (`Ön -> 30 ms -> Arka -> 30 ms -> Ön`).
- **Eldiven Gücü (`ESP32-C3 SuperMini` + `18650` + Korumalı `TP4056` + `470 uF`):** `C3 SuperMini` düşük düşümlü `ME6211` LDO kullandığı için boost yükseltici gerekmez; `18650 -> TP4056 (OUT+/OUT-) -> ON/OFF Anahtar -> 470 uF -> 5V` bağlanır ve yazılımda `WiFi.setTxPower(WIFI_POWER_11dBm)` ile tepe akımı düşürülür.
- **Moda Duyarlı 3 Buton Kuralı:** `Buton 1 (GPIO 3)` mod değiştirir (`1 -> 2 -> 3 -> 4 -> 1`). Mod 1: `Buton 2 (GPIO 1) / Buton 3 (GPIO 4)` hız `+/- %10`. Mod 2: `Buton 2/3` azami hız tavanı `+/- %10` (`%40-100`). Mod 3: `Buton 2` Başlat/Duraklat, `Buton 3` otonom hız (`%50 -> %65 -> %40`). Mod 4: `Buton 2` Sağ/Sol cep seçimi, `Buton 3` Parkı Başlat/Durdur (Sıfırla). Tüm modlarda `Buton 2+3` `1 sn` basılı tutma yeniden Tare yapar. Eldiven USB bağlıyken `5 Hz` (`115200 baud`) canlı yön/buton telemetrisi verir.

---

## 3. Bağımsız Açılış, Durum Makinesi ve Modlar

1. **Bağımsız Açılış (`BOOT_SELFTEST` -> `WAIT_SIGNAL`):** Sıralı yumuşak Ön SG90 (`10° -> 170° -> 90°`) + Arka SG90 (`10° -> 170° -> 90°`, `80 deg/s`, `8 x 1050 ms`) ve buzzer (`200 ms`) testinden sonra sinyal yoksa `SINYAL BEKLENIYOR` ekranında motorları kilitli tutar.
2. **Bağlantı Kurulduğu An:** Araç **Mod 1 ve %0 hızla** açılır.
3. **4 Çalışma Modu (v2.0 Saha Kalibrasyonu):**
   - **Mod 1 (Sabit Hız):** `%0` başlangıç, `Hız +/-` ile `%10` adım, Roll ile dönüş, LM393 düz gidiş senkronizasyonu (`5000 us` + `250 ms` motor-boşta titreşim kilidi) ve ön PD ADAS frenleme.
   - **Mod 2 (Tam Oransal Joystick):** Pitch ileri/geri (`PWM_SLEW_RATE_PER_SEC = 2200.0`), Roll dönüş; ileri yönde ön PD ADAS, geri yönde arka PD ADAS (`<= 18 cm` geri blokaj) ve gerçek arka mesafeye göre hızlanan park sensörü.
   - **Mod 3 (Otonom Dur-Bak-Dön):** Ön engel `<= 32 cm` görülünce durur, Ön SG90 ile sağa (`10°`, `1450 ms`) ve sola (`170°`, `2450 ms`) bakar, en açık yöne `90%` skid-steer güçle (`WHEEL_TRACK_WIDTH_CM = 28.00 cm`) döner; iki yön kapalıysa arka HC-SR04 korumalı geri kaçış (`480 ms`) yapar.
   - **Mod 4 (Enkoder + Çift Sensörlü Paralel Park):** Ön SG90 yana (`10°`/`170°`) döner, LM393 enkoderle `>= 32 cm` boşluk ölçer (enkoder yoksa `900 ms` zamanlayıcı yedeklemesi); `T1/T2/T3` (`950/550/950 ms`, `70%` manevra gücü) geri girişinde Arka SG90 + Arka HC-SR04 `<= 18 cm` erken durdurma korumasıyla parkı tamamlar ve her iki servoyu `90°` merkeze çevirir.
4. **500 ms Failsafe:** `FAILSAFE_TIMEOUT_MS` (500 ms) yeni ESP-NOW paketi gelmezse motorlar durur, pasif buzzer (`GPIO 23`) ikaz verir ve OLED'de (`150 ms` / `OLED_IsFlushBusy` korumalı) `SINYAL YOK - FAILSAFE` yazar.

---

## 4. Dizin Ağacı ve Doğrulama

- `esp32/common/`: SSOT saf C99 çekirdeği (`config.h`, `espnow_protocol.h`, `kalman_imu.c`, `ultrasonic_filter.c`, `wheel_odometry.c`, `drive_control.c`, `oled_ssd1306.c`).
- `esp32/vehicle_esp32/`, `esp32/glove_esp32/`, `esp32/bench_test_esp32/`: Sıfır harici kütüphaneli Arduino IDE projeleri (`src/common/` ayna dosyaları pytest ile SSOT'a karşı doğrulanır).
- `esp32/platformio.ini`: Opsiyonel PlatformIO yapılandırması.
- `component_test/`: Masaüstü donanım bileşen doğrulama rehberi ve referans kodu.
- `smart_4wd_vehicle/`: Python dijital ikiz paketi (`config.py`, `odometry.py`, `filters.py`, `controller.py`, `espnow_protocol.py`).
- `tests/`: Kategorize edilmiş doğrulama paketleri (`tests/platform/test_config_consistency.py`, `tests/control/`, `tests/firmware/` — GCC `-std=c99 -Wall -Wextra -Werror -Wdouble-promotion` yerel C99 testi).
- `docs/`: Donanım BOM/pinout, kontrol dokümanı ve İngilizce SVG şemaları (`docs/assets/smart_4wd_vehicle_*.svg`).
- `analysis/`: 300 DPI doğrulama grafikleri ve SVG diyagram üreticisi.

---

## Release ve Repo Standartları (YTÜ Repo Serisi)

- **Sürüm Formatı:** Tüm projelerde sürüm numarası 2 haneli `X.Y` olarak tutulur (etiket: `vX.Y`); 3 haneli `X.Y.Z` kullanılmaz.
- **Git Etiket ve Release Commit Kuralı:**
  - Etiketler daima annotated olarak oluşturulur: `git tag -a vX.Y -m "Release vX.Y: ..."`.
  - Release commit mesajı standardı: `chore(release): bump vX.Y and sync release metadata`.
- **Eşzamanlı Güncellenecek Dosyalar:** Her sürümde `pyproject.toml` (`version = "X.Y"`), `CITATION.cff` (`version: X.Y` ve `date-released`), `CHANGELOG.md` (`## [X.Y] - YYYY-MM-DD`) ve `README.md` release rozeti (`Pre-release` için turuncu `#f59e0b`, `Production` için yeşil) birlikte senkronize edilir.
- **Ortak Grafik ve Diyagram Yolları:**
  - Python 300 DPI tez stili: `analysis/thesis_style.py`
  - İngilizce SVG mimari/akış diyagram üreteci: `analysis/generate_diagrams.py`
  - MATLAB R2025b ortak grafik yardımcıları (eklendiğinde): `apply_thesis_theme.m`, `create_thesis_figure.m`, `save_thesis_figure.m` ve `run_all_matlab_analysis.m`.
