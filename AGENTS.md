# STM32F103 & nRF24L01+ Tabanlı Eldiven Kontrollü Akıllı Otonom 4WD Araç

## Kapsamlı Proje Hafızası, Mimari Kararlar ve Gelişim Dokümanı (AGENTS.md)

> Bu doküman; Mekatronik dersi kapsamında geliştirilen iki düğümlü akıllı araç projesinin tüm donanım (**2x HC-SR04 + 2x SG90 Servo + 2x LM393 Optik Enkoder**), güç elektroniği, 5V/3.3V pin güvenliği, kontrol teorisi, durum makinesi kararlarını ve kodlama kurallarını içeren tek teknik hafızadır.

---

## 1. Kesin Biçimlendirme ve Mühendislik Kuralları (STRICT)

- **ÖNBELLEK YAZMA:** `setup_env.bat` proje ortamını kurarken Python bytecode, Ruff ve pip önbelleklerini kapatır. VS Code proje terminalleri de bu önbellekleri kapatır; pytest disk önbelleği proje ayarında kapalıdır. Bilgisayarın genel ortam değişkenlerini veya başka projelerin önbelleklerini değiştirmeyin.
- **ASLA LATEX VEYA DOLAR İŞARETİ KULLANILMAYACAK:** Tüm matematiksel ifadeler, açılar, birimler ve formüller düz metin olarak yazılacaktır (`45 derece`, `50 Hz`, `u(t) = Kp * e(t) + Kd * de(t)/dt`, `10 uF`, `+/- 12 derece`).
- **GIT COMMIT DİLİ VE FORMATI (STRICT ENGLISH):** Tüm Git commit mesajları istisnasız İngilizce ve Conventional Commits formatında (`feat:`, `fix:`, `docs:`, `refactor:`, `chore:`, `test:`) yazılacaktır.
- **FPU OLMAYAN CORTEX-M3 KURALI:** STM32F103C8T6 donanımsal FPU barındırmaz (`64 KB Flash / 20 KB RAM`). C kodlarında kesinlikle `double` kullanılmayacaktır. Tüm sabitler `f` sonekli `float` ve tüm matematik çağrıları tek duyarlıklıdır (`atan2f`, `sqrtf`, `fabsf`). GCC test derlemesi `-Wdouble-promotion -Werror` bayrağıyla bunu zorunlu tutar.
- **FLASH TASARRUFU (`sprintf` YASAĞI):** OLED kokpit sürücüsü (`oled_ssd1306.c`) `sprintf`/`snprintf` float formatlamasını çekmemek için özel tamsayı dönüştürücüleri (`OLED_FormatUint`, `OLED_FormatSignedInt`) kullanır.
- **BLOKLAMASIZ MİMARİ (`HAL_Delay` YASAĞI):** Araç ve eldiven ana döngülerinde bloklayıcı gecikme bulunmaz; tüm görevler `HAL_GetTick()`, `TIM2` (PWM), `TIM3` (50 Hz Çift Servo), `TIM4` Input Capture (mikrosaniye hassasiyetli Çift HC-SR04 Echo) ve `EXTI10/11` (2x LM393) ile yönetilir.
- **5V TOLERANSLI (FT) PİN VE SWD-ONLY GÜVENLİĞİ:**
  - Ön `HC-SR04 ECHO` (`5V`) -> **FT** `PB8` (`TIM4_CH3`), Arka `HC-SR04 ECHO` (`5V`) -> **FT** `PB9` (`TIM4_CH4`).
  - `Sol/Sağ LM393 Enkoder` -> **FT** `PB10` (`EXTI10`) ve `PB11` (`EXTI11`).
  - `TIM3_CH3` (`PB0`) Ön SG90 ve `TIM3_CH4` (`PB1`) Arka SG90 olarak atanmıştır; bu nedenle `NRF_CE` pini **FT** `PB3`'e, `REAR_TRIG` ise **FT** `PB4`'e taşınıp `MX_GPIO_Init()` içinde `__HAL_AFIO_REMAP_SWJ_NOJTAG()` ile JTAG kapatılarak SWD-Only modu açılmıştır.

---

## 2. Donanım ve Güç Mimarisi Kararları

- **Araç Gücü (`3S LiPo = 11.1V nominal / 12.6V tam şarj / 9.9V kesim`):** XT60 konnektör sonrasında kırmızı (+) hatta seri `5A-10A` inline sigorta ve yüksek akım (`6A-10A`) ON/OFF anahtarı bulunur; balans ucunda `3.5V/hücre` LiPo alarmı takılıdır. Ana hat motor sürücüyü (`TB6612FNG` / `L298N`, `VM` üzerinde `470 uF 25V` kondansatör) ve `5V Buck` regülatörü besler. `6V` sarı TT motorları korumak için `MAX_PWM = 540/999` (`~6.0V` etkin gerilim) ve `MIN_PWM = 250/999` sınırları uygulanır. Buck çıkışındaki `470-1000 uF (25V)` kondansatör 2x SG90 servo kalkışlarında STM32 resetini önler; ayrıca Self-Test sırasında iki servo **aynı anda değil sırayla** taranarak ani akım darbesi yarıya düşürülür.
- **30 ms Ping-Pong Akustik Çakışma Önleme:** Ön ve arka HC-SR04 sensörleri aynı anda tetiklenmez; `ULTRASONIC_PINGPONG_MS (30 ms)` arayla sıralı tetiklenir (`Ön -> 30 ms -> Arka -> 30 ms -> Ön`).
- **Eldiven Gücü (`3xAA = 4.5V`):** Fiziksel anahtar üzerinden STM32 `5V` pinine gider; dahili 3.3V regülatör nRF24L01+'ı (`10 uF // 100 nF` ile) ve MPU-6050'yi besler.
- **Sabit Görevli 3 Buton Kuralı:** `Buton 1 (PB12)` yalnızca mod değiştirir (`1 -> 2 -> 3 -> 4 -> 1`). `Buton 2 (PB13)` ve `Buton 3 (PB14)` yalnızca Mod 1'de sabit hızı `+/- %10` değiştirir; Mod 2, 3 ve 4'te tamamen işlevsizdir.

---

## 3. Bağımsız Açılış, Durum Makinesi ve Modlar

1. **Bağımsız Açılış (`BOOT_SELFTEST` -> `WAIT_SIGNAL`):** Sıralı Ön SG90 (`0° -> 180° -> 90°`) + Arka SG90 (`0° -> 180° -> 90°`), Park/Fren/Geri LED ve buzzer testinden sonra sinyal yoksa `SINYAL BEKLENIYOR` ekranında motorları kilitli tutar.
2. **Bağlantı Kurulduğu An:** Araç **Mod 1 ve %0 hızla** açılır.
3. **4 Çalışma Modu:**
   - **Mod 1 (Sabit Hız):** `%0` başlangıç, `Hız +/-` ile `%10` adım, Roll ile dönüş, LM393 düz gidiş senkronizasyonu ve ön PD ADAS frenleme.
   - **Mod 2 (Tam Oransal Joystick):** Pitch ileri/geri, Roll dönüş; ileri yönde ön PD ADAS, geri yönde arka PD ADAS (`<= 18 cm` geri blokaj) ve gerçek arka mesafeye göre hızlanan park sensörü.
   - **Mod 3 (Otonom Dur-Bak-Dön):** Ön engel `<= 32 cm` görülünce durur, Ön SG90 ile sağa (`0°`) ve sola (`180°`) bakar, en açık yöne döner; iki yön kapalıysa arka HC-SR04 korumalı geri kaçış yapar.
   - **Mod 4 (Enkoder + Çift Sensörlü Paralel Park):** Ön SG90 yana (`0°`) döner, LM393 enkoderle `>= 32 cm` boşluk ölçer (enkoder yoksa `900 ms` zamanlayıcı yedeklemesi); `T1/T2/T3` geri girişinde Arka SG90 + Arka HC-SR04 `<= 18 cm` erken durdurma korumasıyla çarpmadan parkı tamamlar ve her iki servoyu `90°` merkeze çevirir.
4. **500 ms Failsafe:** `FAILSAFE_TIMEOUT_MS` (500 ms) yeni RF paketi gelmezse motorlar durur, arka fren LED'i yanar, buzzer ikaz verir ve OLED'de `SINYAL YOK - FAILSAFE` yazar.

---

## 4. Dizin Ağacı ve Doğrulama

- `stm32/common/`: `config.h`, `rf_protocol.h`, `kalman_imu.c`, `ultrasonic_filter.c`, `wheel_odometry.c`, `drive_control.c`, `nrf24l01.h`.
- `stm32/vehicle/` ve `stm32/glove/`: STM32CubeIDE HAL düğüm uygulamaları.
- `component_test/`: Masaüstü donanım bileşen doğrulama yazılımı.
- `smart_4wd_vehicle/`: Python dijital ikiz paketi (`config.py`, `odometry.py`, `filters.py`, `controller.py`, `rf_protocol.py`).
- `tests/`: Kategorize edilmiş doğrulama paketleri (`tests/platform/test_config_consistency.py`, `tests/control/`, `tests/firmware/` — GCC `-std=c99 -Wall -Wextra -Werror -Wdouble-promotion` yerel C99 testi).
- `docs/`: Donanım BOM/pinout, kontrol dokümanı ve İngilizce SVG şemaları (`docs/assets/smart_4wd_vehicle_*.svg`).
- `analysis/`: 300 DPI doğrulama grafikleri üreticisi.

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
