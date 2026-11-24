# Kontrol Algoritmaları ve Sinyal İşleme Mimarisi

Bu doküman, `stm32/common/` altında C99 (tek duyarlıklı `float`) ve `smart_4wd_vehicle/` altında Python eşleniği olarak uygulanan kestirim, odometri ve kontrol algoritmalarını açıklar.

---

## 1. Eldiven Tarafı 2-Durumlu Kalman Filtresi ve Tare Kalibrasyonu

Açılışta `GLOVE_CALIB_DURATION_MS` (1000 ms) boyunca MPU-6050 verilerinden jiroskop sıfır sapması (`gyro_bias_x_dps`, `gyro_bias_y_dps`) ve elin doğal duruş açısı (`tare_pitch_deg`, `tare_roll_deg`) otomatik sıfırlanır. Ardından 100 Hz hızında `[angle_deg, bias_dps]` Kalman filtresi çalışır.

![IMU Kalman ve Expo Haritalaması](../analysis/figures/fig1_imu_kalman_and_expo_mapping.png)

---

## 2. Çift HC-SR04 (Ön + Arka) 30 ms Ping-Pong ve Medyan + 1D Kalman Filtresi

Ön (`PB8`, `TIM4_CH3`) ve arka (`PB9`, `TIM4_CH4`) ultrasonik sensörler 40 kHz akustik yankı çakışmasını (crosstalk) önlemek için **30 ms arayla sıralı (ping-pong)** tetiklenir (her bir sensör etkin 60 ms / ~16.7 Hz yenileme hızındadır):

1. **Aykırı Değer Reddi ve Medyan-5:** `2.0 cm` altındaki timeout okumaları ve `400.0 cm` üstündeki sıçramalar elenir; 5 örneklemli kayan medyan uygulanır.
2. **Bağımsız 1D Kalman (`[d_cm, d_dot_cms]`):** Hem ön hem arka sensör için gürültüsüz mesafe ve yaklaşma hızı (`approach_speed_cms = -d_dot_cms`) ayrı ayrı kestirilir.

![Ultrasonik Medyan ve Kalman Filtresi](../analysis/figures/fig2_ultrasonic_median_kalman_filter.png)

---

## 3. Çift Yönlü (Ön + Arka) Kapalı Çevrim PD ADAS Frenleme

* **İleri Yön (Mod 1 & Mod 2):** Ön sensör `ADAS_ENGAGE_DIST_CM` (55.0 cm) altında yaklaşma hızına duyarlı PD frenleme uygular; `<= 18.0 cm` altında ileri hareketi tamamen bloke eder.
* **Geri Yön (Mod 2, Mod 3 Kaçış, Mod 4 Park):** Arka sensör geri viteste aynı PD frenleme ve `<= 18.0 cm` geri blokaj korumasını uygular; geri viteste gerçek arka mesafeye göre hızlanan park sensörü bip ikazı verir.

![Kapalı Çevrim PD ADAS Frenleme](../analysis/figures/fig3_closed_loop_pd_adas_braking.png)

---

## 4. 2x LM393 (FC-03) Optik Enkoder Odometri ve Düz Gidiş Senkronizasyonu

* **Glitch Reddi:** `PB10` (`EXTI10`) ve `PB11` (`EXTI11`) kesmelerinde `ENC_MIN_PULSE_INTERVAL_US` (1500 us) altındaki mekanik/optik titreşim darbeleri reddedilir.
* **Hız ve Mesafe Kestirimi:** `20 yarıklı` disk ve `6.50 cm` tekerlek çapıyla (`1.021 cm/yarık`) 100 Hz EMA filtreli tekerlek hızları (`vel_left_cms`, `vel_right_cms`) ve kat edilen net/mutlak mesafe hesaplanır.
* **Düz Gidiş Senkronizasyonu:** Dönüş komutu yokken (`|steer| <= 0.05`) sol ve sağ TT motor hız farkı `ENC_SYNC_KP = 2.20f` ile dengelenir (`+/- 80 PWM` sınırı içinde), böylece araç düz gidişte sağa/sola çekmez.
* **Mod 4 Gerçek Park Cebi Ölçümü:** `odom->active` ise boşluk boyu zaman yerine gerçek `PARK_MIN_GAP_CM` (32.0 cm) ile ölçülür; arka SG90 servo (`0 deg` -> `90 deg`) ve arka HC-SR04 geri manevrada çarpışmayı önler.

---

## 5. Durum Makinesi ve Aydınlatma/Akustik Senaryoları

![Durum Makinesi Akışı](assets/smart_4wd_vehicle_flowchart.svg)

![Modlar ve Failsafe Doğrulaması](../analysis/figures/fig4_autonomous_modes_and_failsafe.png)
