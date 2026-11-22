# STM32F103 & nRF24L01+ Tabanlı Eldiven Kontrollü Akıllı Otonom 4WD Araç

## Kapsamlı Proje Hafızası, Mimari Kararlar ve Gelişim Dokümanı (AGENTS.md)

> Bu doküman; Mekatronik dersi kapsamında geliştirilen iki düğümlü akıllı araç projesinin tüm donanım, güç elektroniği, 5V/3.3V pin güvenliği, kontrol teorisi, durum makinesi kararlarını ve kodlama kurallarını içeren tek teknik hafızadır.

---

## 1. Kesin Biçimlendirme ve Mühendislik Kuralları (STRICT)

- **ASLA LATEX VEYA DOLAR İŞARETİ KULLANILMAYACAK:** Tüm matematiksel ifadeler, açılar, birimler ve formüller düz metin olarak yazılacaktır (`45 derece`, `50 Hz`, `u(t) = Kp * e(t) + Kd * de(t)/dt`, `10 uF`, `+/- 12 derece`).
- **FPU OLMAYAN CORTEX-M3 KURALI:** STM32F103C8T6 donanımsal FPU barındırmaz (`64 KB Flash / 20 KB RAM`). C kodlarında kesinlikle `double` kullanılmayacaktır. Tüm sabitler `f` sonekli `float` (`0.01f`, `12.0f`) ve tüm matematik çağrıları tek duyarlıklıdır (`atan2f`, `sqrtf`, `fabsf`). GCC test derlemesi `-Wdouble-promotion -Werror` bayrağıyla bunu zorunlu tutar.
- **FLASH TASARRUFU (`sprintf` YASAĞI):** OLED kokpit sürücüsü (`oled_ssd1306.c`) `sprintf`/`snprintf` float formatlamasını çekmemek için özel tamsayı dönüştürücüleri (`OLED_FormatUint`, `OLED_FormatSignedInt`) kullanır.
- **BLOKLAMASIZ MİMARİ (`HAL_Delay` YASAĞI):** Araç ve eldiven ana döngülerinde `HAL_Delay()` bulunmaz; tüm görevler `HAL_GetTick()`, `TIM2` (PWM), `TIM3` (50 Hz Servo) ve `TIM4` Input Capture (mikrosaniye hassasiyetli HC-SR04 Echo) ile yönetilir.
- **5V TOLERANSLI (FT) PİN GÜVENLİĞİ:** HC-SR04 `ECHO` çıkışı `5V` olduğundan yalnızca STM32F103 datasheet'ine göre **FT (Five-volt Tolerant)** `PB8` (`TIM4_CH3`) pinine atanmıştır. İleride eklenecek 2x LM393 optik enkoder için `PB10` ve `PB11` (`FT`, `EXTI`) pinleri rezerve edilmiştir.

---

## 2. Donanım ve Güç Mimarisi Kararları

- **Araç Gücü (`6xAA = 9V`):** Kırmızı (+) hatta seri fiziksel `IC125B S` ON/OFF anahtarı bulunur (GPIO pini kullanmaz). 9V hat doğrudan motor sürücüyü (`L298N` / `TB6612FNG`) ve `5V Step-Down (Buck)` regülatörü besler. Buck çıkışındaki `470-1000 uF` elektrolitik kondansatör motor/servo kalkışında STM32 resetini önler. `YL-105` adaptörü `5V -> 3.3V` yerel regülasyonla `nRF24L01+` modülünü besler.
- **Eldiven Gücü (`3xAA = 4.5V`):** Kırmızı (+) hatta seri fiziksel anahtar üzerinden STM32 `5V` pinine gider; dahili 3.3V regülatör MPU-6050 ve nRF24L01+ modülünü besler (`10 uF // 100 nF` kondansatör nRF24 bacaklarına en yakın noktadadır).
- **Sabit Görevli 3 Buton Kuralı:** `Buton 1 (PB12)` yalnızca mod değiştirir (`1 -> 2 -> 3 -> 4 -> 1`). `Buton 2 (PB13)` ve `Buton 3 (PB14)` yalnızca Mod 1'de sabit hızı `+/- %10` değiştirir; Mod 2, 3 ve 4'te tamamen işlevsizdir. Butonlara ikincil görev veya uzun basış atanmaz.

---

## 3. Bağımsız Açılış, Durum Makinesi ve Modlar

1. **Bağımsız Açılış (`BOOT_SELFTEST` -> `WAIT_SIGNAL`):** Hangi tarafın önce açıldığı fark etmez. Araç açılışta donanımı test eder (`0° -> 180° -> 90°` servo, park/fren/geri LED'leri, buzzer) ve eldiven sinyali gelene kadar `SINYAL BEKLENIYOR` ekranında motorları kilitli tutar.
2. **Bağlantı Kurulduğu An:** Araç **Mod 1 ve %0 hızla** açılır; kullanıcı `Hız +` butonuna basmadan veya Mod 2'ye geçmeden kendiliğinden hareket etmez.
3. **Eldiven Kalibrasyonu:** Açılışta ~1 saniye boyunca gyro bias ve elin rahat duruş açısı (Tare) otomatik kalibre edilir (`PC13` LED ile gösterilir).
4. **4 Çalışma Modu:**
   - **Mod 1 (Sabit Hız):** Başlangıç `%0`, `Hız +/-` ile `%10` adımlar, Roll ile oransal dönüş, ADAS PD frenleme aktif.
   - **Mod 2 (Tam Oransal Joystick):** Pitch ile ileri/geri hız, Roll ile dönüş keskinliği (arcade miksaj), ADAS PD frenleme aktif.
   - **Mod 3 (Otonom Dur-Bak-Dön):** İleri giderken `<= 32 cm` engel görünce durur, SG90 servo ile `0°` sağa ve `180°` sola bakar, en açık yöne dönüp devam eder.
   - **Mod 4 (Otomatik Paralel Park):** Servo yana (`0°`) döner, yavaşça düz ilerleyerek zamanlayıcı tabanlı boşluk ölçer; yeterli boşlukta durur ve `T1`, `T2`, `T3`, `T4` süreleriyle paralel parkı tamamlayıp servoyu `90°` merkeze çevirir.
5. **500 ms Failsafe:** `FAILSAFE_TIMEOUT_MS` (500 ms) yeni RF paketi alınamazsa motorlar anında durdurulur, arka fren LED'leri yanar, buzzer ikaz verir ve OLED'de `SINYAL YOK` yazar.

---

## 4. Dizin Ağacı ve Doğrulama

- `firmware/common/`: Ortak C99 algoritmaları (`config.h`, `rf_protocol.h`, `kalman_imu.c`, `ultrasonic_filter.c`, `drive_control.c`, `nrf24l01.h`).
- `firmware/vehicle/` ve `firmware/glove/`: STM32CubeIDE HAL düğüm uygulamaları.
- `component_test/`: Masaüstü (tekerlekler havada) donanım bileşen doğrulama yazılımı.
- `smart_4wd_vehicle/`: C99 kodunun birebir eşleniği Python doğrulama paketi.
- `tests/`: SSOT senkronizasyon testleri, Python birim testleri ve GCC `-std=c99 -Wall -Wextra -Werror -Wdouble-promotion` ile gerçek C kodunu derleyip koşan `test_c_firmware_native.py`.
- `analysis/`: 300 DPI sinyal işleme ve kontrol doğrulama grafikleri üreticisi.
