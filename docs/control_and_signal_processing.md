# Kontrol Algoritmaları ve Sinyal İşleme Mimarisi

Bu doküman, `stm32/common/` altında C99 (tek duyarlıklı `float`) ve `smart_4wd_vehicle/` altında Python eşleniği olarak uygulanan kestirim, odometri ve kontrol algoritmalarını açıklar.

---

## 1. Eldiven Tarafı Uyarlamalı Kalman Filtresi ve Duraganlik Kontrollu Tare Kalibrasyonu

Açılışta `GLOVE_CALIB_DURATION_MS` (1000 ms) boyunca MPU-6050 verilerinden jiroskop sıfır sapması (`gyro_bias_x_dps`, `gyro_bias_y_dps`) ve elin doğal duruş açısı (`tare_pitch_deg`, `tare_roll_deg`) otomatik sıfırlanır. Hareketli örnekler (`|gyro| > 12 deg/s` veya `| ||a|| - 1g | > 0.25 g`) reddedilir; yeterli durağan örnek toplanamazsa pencere otomatik tekrarlanır. Çalışma sırasında iki hız butonuna 1 saniye birlikte basılarak yeniden Tare alınabilir.

Ardından 100 Hz hızında `[angle_deg, bias_dps]` Kalman filtresi çalışır:
* **Doğrusal İvme Reddi (Adaptive R):** `| ||a|| - 1g | > 0.15 g` olduğunda ivmeölçer ölçüm gürültüsü varyansı `25x` artırılarak ani el sallamalarının sahte eğim üretmesi engellenir.

![IMU Kalman ve Expo Haritalaması](../analysis/figures/fig1_imu_kalman_and_expo_mapping.png)

---

## 2. Çift HC-SR04 (Ön + Arka) 30 ms Ping-Pong ve Medyan + 1D Kalman Filtresi

Ön (`PB8`, `TIM4_CH3`) ve arka (`PB9`, `TIM4_CH4`) ultrasonik sensörler 40 kHz akustik yankı çakışmasını (crosstalk) önlemek için **30 ms arayla sıralı (ping-pong)** tetiklenir (her bir sensör etkin 60 ms / ~16.7 Hz yenileme hızındadır):

1. **Aykırı Değer Reddi, Açık Alan Kilidi Açma ve Medyan-5:** `2.0 cm` altındaki kısa devre hataları elenir; `400.0 cm` üstü veya `35 ms` echo timeout durumu ardışık `2` örnekte onaylanarak açık alana geçişte filtrenin eski yakın mesafede kilitli kalması önlenir.
2. **Servo Geçiş Sıfırlaması:** SG90 servo açısı değiştiğinde (`UltrasonicPipeline_Invalidate`) eski açıdaki ölçümler temizlenir ve servo oturma süresi boyunca gelen yankılar atlanır.
3. **Beyaz İvme Gürültülü 1D Kalman (`[d_cm, d_dot_cms]`):** `KF_DIST_Q_VEL = 1200.0 (cm/s^2)^2` sürekli zamanlı süreç gürültüsü matrisi ile ani hızlanma/frenlemede yaklaşma hızı (`approach_speed_cms = -d_dot_cms`) gecikmesiz kestirilir.

![Ultrasonik Medyan ve Kalman Filtresi](../analysis/figures/fig2_ultrasonic_median_kalman_filter.png)

---

## 3. Çift Yönlü (Ön + Arka) Öngörülü PD ADAS, Histerezis ve Short-Brake

* **Öngörülü PD Frenleme:** Etkin mesafe `eff_dist = dist_cm - 0.5 * ADAS_KD * v_approach` üzerinden `ADAS_KP = 1.00` kazancı ile `55.0 cm` altında kademeli fren uygulanır.
* **Histerezis ve Acil Durdurma:** `<= 18.0 cm` altında ilgili yön bloke edilir (`+3.0 cm` histerezis ile `21.0 cm` üstüne kadar kilit korunur). Acil blokaj ve fren durumlarında PWM slew-rate rampası atlanır ve TB6612FNG **Short-Brake** (`IN1 = HIGH, IN2 = HIGH`) ile duruş mesafesi kısaltılır.
* **Yumuşak Geçişli PWM ve Desaturasyon:** `0.01..0.08` aralığında doğrusal ön rampa ile sıfır geçişindeki `+/- 320 PWM` sıçraması önlenir; diferansiyel mikserde doyum anında direksiyon oranı korunur.

![Kapalı Çevrim PD ADAS Frenleme](../analysis/figures/fig3_closed_loop_pd_adas_braking.png)

---

## 4. 2x LM393 (FC-03) M/T Hız Kestirimi, 32-bit Zaman Damgası ve PI Senkronizasyon

* **32-bit Monoton Mikrosaniye ve Glitch Reddi:** `TIM4` taşma kesmesiyle 32-bit'e genişletilmiş mikrosaniye sayacı (`get_monotonic_us`) sayesinde `1500 us` altı optik titreşimler 16-bit taşma hatası olmadan elenir.
* **Hibrit M/T (1/T) Hız Kestirimi:** 20 yarıklı düşük çözünürlüklü diskte 100 Hz döngüde oluşan kuantalama testere dişi salınımını önlemek için tek darbe adımlarında darbeler arası süre (`1 / T`) ve timeout sönümlemesi kullanılır.
* **Çift Kanal Sağlık Kontrolü ve PI Düz Gidiş Senkronizasyonu:** İki enkoder de sağlıklıysa ve komut gerçekten düz ise (`|L - R| < 0.02`) hız farkı (`ENC_SYNC_KP = 2.20`) ile birlikte kümülatif mesafe farkı (`ENC_SYNC_KI = 6.00`) dengelenir.
* **Enkoderli Dönüş ve Mod 4 Paralel Park:** Mod 3 otonom dönüş (`90 deg` / iki taraf kapalıysa `180 deg`) ve Mod 4 `T1/T3` manevraları enkoder yön açısı (`heading_deg`) desteğiyle yürütülür; `PASS_FIRST_OBSTACLE` önce yan aracı (`<= 25 cm`) doğruladıktan sonra boşluk arar.

---

## 5. CRC-8 Haberleşme, Zaman Dilimli OLED ve Güvenli Re-Arming

* **CRC-8 ve RX FIFO Boşaltma:** 11 byte RF paketi CRC-8 (init `0x5A`, poly `0x07`) ile doğrulanır; araç her döngüde FIFO'daki eski paketleri boşaltarak en güncel komutu işler.
* **Zaman Dilimli I2C OLED:** 8 sayfalık ekran güncellemesi her 10 ms kontrol döngüsüne 1 sayfa (~3 ms) olarak bölünerek I2C bloklaması engellenir.
* **Güvenli Re-Arming:** Açılış veya 500 ms Failsafe sonrası araç, eldiven nötr/sıfır hız konumuna (`armed`) gelene kadar motorları kilitli tutar.

![Durum Makinesi Akışı](assets/smart_4wd_vehicle_flowchart.svg)

![Modlar ve Failsafe Doğrulaması](../analysis/figures/fig4_autonomous_modes_and_failsafe.png)
