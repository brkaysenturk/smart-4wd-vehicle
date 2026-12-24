# Kontrol Algoritmaları ve Sinyal İşleme Mimarisi

Bu doküman, `esp32/common/` altında C99 (tek duyarlıklı `float`) ve `smart_4wd_vehicle/` altında Python eşleniği olarak uygulanan kestirim, odometri ve kontrol algoritmalarını açıklar.

---

## 1. Eldiven Tarafı Uyarlamalı Kalman Filtresi ve Duraganlik Kontrollu Tare Kalibrasyonu

Açılışta `GLOVE_CALIB_DURATION_MS` (1000 ms) boyunca MPU-6050 verilerinden jiroskop sıfır sapması (`gyro_bias_x_dps`, `gyro_bias_y_dps`) ve elin doğal duruş açısı (`tare_pitch_deg`, `tare_roll_deg`) otomatik sıfırlanır. Hareketli örnekler (`|gyro| > 12 deg/s` veya `| ||a|| - 1g | > 0.25 g`) reddedilir; yeterli durağan örnek toplanamazsa pencere otomatik tekrarlanır. Çalışma sırasında iki hız butonuna 1 saniye birlikte basılarak yeniden Tare alınabilir.

Ardından 100 Hz hızında `[angle_deg, bias_dps]` Kalman filtresi çalışır:
* **Doğrusal İvme Reddi (Adaptive R):** `| ||a|| - 1g | > 0.15 g` olduğunda ivmeölçer ölçüm gürültüsü varyansı `25x` artırılarak ani el sallamalarının sahte eğim üretmesi engellenir.
* **I2C Veri Yolu Kurtarma, Eksen Dönüşümü ve USB Telemetri (`glove_esp32.ino`):** Reset anında yarım kalan okumada kilitlenen MPU-6050 SDA hattı `i2c_bus_recover()` (9 saat darbesi + STOP) ile otomatik açılır ve IMU hatasında `500 ms` aralıklarla yeniden başlatılır. Fiziksel montaj yönünü hizalamak için Z ekseni etrafında `+90 derece` sağ-el dönüşümü (`remap_imu_to_glove_frame`: Sensör `+Y -> Pitch+`, `-X -> Roll+`) uygulanır. USB Seri Monitör bağlıyken bloklamasız `5 Hz` canlı yön/buton telemetrisi (`115200 baud`) akıtılır.

![IMU Kalman ve Expo Haritalaması](../analysis/figures/fig1_imu_kalman_and_expo_mapping.png)

---

## 2. Çift HC-SR04 (Ön + Arka) 30 ms Ping-Pong ve Medyan + 1D Kalman Filtresi

Ön (`GPIO 34`, `1k/2k` bölücülü) ve arka (`GPIO 35`, `1k/2k` bölücülü) ultrasonik sensörler 40 kHz akustik yankı çakışmasını (crosstalk) önlemek için **30 ms arayla sıralı (ping-pong)** tetiklenir (her bir sensör etkin 60 ms / ~16.7 Hz yenileme hızındadır):

1. **Aykırı Değer Reddi, Açık Alan Kilidi Açma ve Medyan-5:** `2.0 cm` altındaki kısa devre hataları elenir; `400.0 cm` üstü veya `35 ms` echo timeout durumu ardışık `2` örnekte onaylanarak açık alana geçişte filtrenin eski yakın mesafede kilitli kalması önlenir.
2. **Yumuşak Servo Hız Sınırlayıcı ve Geçiş Sıfırlaması:** SG90 servolar mekanik sarsıntıyı ve 5V Buck akım darbelerini azaltmak için `10..170 derece` aralığında `SERVO_SLEW_DEG_PER_SEC = 80.0 deg/s` hız sınırıyla sürülür (`AUTO_SERVO_SETTLE_MS = 1450 ms`, `AUTO_SERVO_SWEEP180_MS = 2450 ms`, `AUTO_SERVO_RECENTER_MS = 1100 ms`). Hedef açı değiştiğinde (`UltrasonicPipeline_Invalidate`) eski açıdaki ölçümler temizlenir ve hareket/oturma süresi boyunca gelen yankılar atlanır.
3. **Beyaz İvme Gürültülü 1D Kalman (`[d_cm, d_dot_cms]`):** `KF_DIST_Q_VEL = 1200.0 (cm/s^2)^2` sürekli zamanlı süreç gürültüsü matrisi ile ani hızlanma/frenlemede yaklaşma hızı (`approach_speed_cms = -d_dot_cms`) gecikmesiz kestirilir.

![Ultrasonik Medyan ve Kalman Filtresi](../analysis/figures/fig2_ultrasonic_median_kalman_filter.png)

---

## 3. Çift Yönlü (Ön + Arka) Öngörülü PD ADAS, Histerezis ve Short-Brake

* **Öngörülü PD Frenleme:** Etkin mesafe `eff_dist = dist_cm - 0.5 * ADAS_KD * v_approach` üzerinden `ADAS_KP = 1.00` kazancı ile `55.0 cm` altında kademeli fren uygulanır.
* **Histerezis ve Acil Durdurma:** `<= 18.0 cm` altında ilgili yön bloke edilir (`+3.0 cm` histerezis ile `21.0 cm` üstüne kadar kilit korunur). Acil blokaj ve fren durumlarında PWM slew-rate rampası atlanır ve TB6612FNG **Short-Brake** (`IN1 = HIGH, IN2 = HIGH`) ile duruş mesafesi kısaltılır.
* **Yumuşak Geçişli PWM ve Desaturasyon:** `0.01..0.08` aralığında doğrusal ön rampa ile sıfır geçişindeki `+/- 320 PWM` sıçraması önlenir; diferansiyel mikserde doyum anında direksiyon oranı korunur.

![Kapalı Çevrim PD ADAS Frenleme](../analysis/figures/fig3_closed_loop_pd_adas_braking.png)

---

## 4. 2x LM393 (FC-03) M/T Hız Kestirimi, Titreşim Kilidi ve PI Senkronizasyon

* **32-bit Monoton Mikrosaniye, `FALLING` Kesme ve Titreşim Kilidi:** ESP32 donanım sayacından (`esp_timer_get_time()`) üretilen 32-bit monoton mikrosaniye zaman damgası ve `FALLING` kenar kesmesi üzerinde `ENC_MIN_PULSE_INTERVAL_US = 5000 us` altı optik titreşimler elenir. Motor durduğunda `ENC_IDLE_GATE_HOLD_MS = 250 ms` atalet payından sonra kanal bazlı titreşim kilidi devreye girerek sahte tick birikimini önler.
* **Hibrit M/T (1/T) Hız Kestirimi ve 4WD Skid-Steer İzi:** 20 yarıklı düşük çözünürlüklü diskte 100 Hz döngüde oluşan kuantalama testere dişi salınımını önlemek için tek darbe adımlarında darbeler arası süre (`1 / T`) ve timeout sönümlemesi kullanılır. 4WD skid-steer sürtünmesini modellemek için etkili dönüş iz genişliği `WHEEL_TRACK_WIDTH_CM = 28.00 cm` olarak kalibre edilmiştir.
* **Çift Kanal Sağlık Kontrolü ve PI Düz Gidiş Senkronizasyonu:** İki enkoder de sağlıklıysa ve komut gerçekten düz ise (`|L - R| < 0.02`) hız farkı (`ENC_SYNC_KP = 2.20`) ile birlikte kümülatif mesafe farkı (`ENC_SYNC_KI = 6.00`) dengelenir.
* **Enkoderli Dönüş ve Mod 4 Paralel Park:** Mod 3 otonom dönüş (`90 deg` / iki taraf kapalıysa `180 deg`, `AUTO_TURN_SPEED_PCT = 90%`) ve Mod 4 `T1/T3` manevraları (`PARK_MANEUVER_SPEED_PCT = 70%`) enkoder yön açısı (`heading_deg`) desteğiyle yürütülür; `PASS_FIRST_OBSTACLE` önce yan aracı (`<= 25 cm`) doğruladıktan sonra boşluk arar.

---

## 5. ESP-NOW Haberleşme, CRC-8, Zaman Dilimli OLED ve Güvenli Re-Arming

* **11-byte Bağlantısız ESP-NOW Paketi ve CRC-8:** Sabit Kanal 1 (`2.412 GHz`) üzerinde `~1-3 ms` gecikmeyle iletilen `11-byte` kontrol paketi (`magic 0xA5`) CRC-8 (init `0x5A`, poly `0x07`) ile `esp32/common/espnow_protocol.h` üzerinden doğrulanır; menzilden çıkıp geri girildiğinde eşleşme beklemeden anında toparlar.
* **Zaman Dilimli I2C OLED (`OLED_IsFlushBusy`) ve Hız Yedeği:** 8 sayfalık ekran güncellemesi `OLED_REFRESH_PERIOD_MS = 150 ms` (~6.7 Hz) periyodunda her 10 ms kontrol döngüsüne 1 sayfa (`16 byte` parçalı güvenli `Wire` yazımı) olarak bölünür. `OLED_IsFlushBusy()` kilidi önceki 8 sayfa tamamlanmadan yeni kare tamponunun üzerine yazılmasını engeller; açılışta `400 kHz` I2C başarısız olursa otomatik `100 kHz` yedek hızına geçer.
* **Güvenli Re-Arming:** Açılış veya 500 ms Failsafe sonrası araç, eldiven nötr/sıfır hız konumuna (`armed`) gelene kadar motorları kilitli tutar.

![Durum Makinesi Akışı](assets/smart_4wd_vehicle_flowchart.svg)

![Modlar ve Failsafe Doğrulaması](../analysis/figures/fig4_autonomous_modes_and_failsafe.png)
