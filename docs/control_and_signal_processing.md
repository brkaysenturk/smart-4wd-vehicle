# Kontrol Algoritmaları ve Sinyal İşleme Mimarisi

Bu doküman, `firmware/common/` altında C99 (tek duyarlıklı `float`) ve `smart_4wd_vehicle/` altında Python eşleniği olarak uygulanan kestirim ve kontrol algoritmalarını açıklar.

---

## 1. Eldiven Tarafı 2-Durumlu Kalman Filtresi ve Tare Kalibrasyonu

Açılışta `GLOVE_CALIB_DURATION_MS` (1000 ms) boyunca MPU-6050 verilerinden jiroskop sıfır sapması (`gyro_bias_x_dps`, `gyro_bias_y_dps`) ve kullanıcının elini rahat tuttuğu başlangıç açısı (`tare_pitch_deg`, `tare_roll_deg`) ortalama alınarak otomatik sıfırlanır.

Her `dt_s = 0.01 saniye` (100 Hz) adımda tek duyarlıklı `float` ile iki durumlu `[angle_deg, bias_dps]` Kalman filtresi koşturulur:

```text
1) Tahmin (Predict):
   rate = gyro_rate_dps - bias_dps
   angle_k = angle_{k-1} + dt_s * rate
   P = F * P * F^T + Q * dt_s

2) Guncelleme (Update):
   S = P[0][0] + KF_IMU_R_MEASURE
   K0 = P[0][0] / S
   K1 = P[1][0] / S
   y_innov = accel_angle_deg - angle_k
   angle_k += K0 * y_innov
   bias_dps += K1 * y_innov
```

![IMU Kalman ve Expo Haritalaması](../analysis/figures/fig1_imu_kalman_and_expo_mapping.png)

---

## 2. Araç Tarafı 5-Örneklemli Medyan + 1D Kalman Mesafe Filtresi

Ön burundaki HC-SR04 ultrasonik sensör `TIM4_CH3` Input Capture (`PB8` 5V toleranslı FT pin) üzerinden 25 Hz (`40 ms`) hızında bloklamasız ölçülür:

1. **Aykırı Değer Reddi ve Medyan-5:** `US_MIN_VALID_CM` (2.0 cm) altındaki `0 cm` zaman aşımları ve `US_MAX_VALID_CM` (400.0 cm) üstündeki sıçramalar reddedilir; geçerli ölçümler 5 örneklemli kayan medyan penceresinden geçirilir.
2. **1D Kalman Konum/Hız Kestirimi:** Durum vektörü `x = [d_cm, d_dot_cms]^T` olarak modellenir. Yaklaşma hızı `v_yaklasma = max(0.0, -d_dot_cms)` olarak hesaplanır ve doğrudan ADAS PD frenleme türev terimine beslenir.

![Ultrasonik Medyan ve Kalman Filtresi](../analysis/figures/fig2_ultrasonic_median_kalman_filter.png)

---

## 3. Kapalı Çevrim PD Tabanlı ADAS Frenleme

Mod 1 ve Mod 2'de ileri yönde hareket ederken engel mesafesi `ADAS_ENGAGE_DIST_CM` (55.0 cm) altına indiğinde kapalı çevrim PD frenleme devreye girer:

```text
e(t) = dist_cm - ADAS_REF_DIST_CM          (ADAS_REF_DIST_CM = 20.0 cm)
de(t)/dt = -approach_speed_cms
u(t) = Kp * pos_ratio + (Kd * approach_speed_cms) / 50.0
```

- Engele hızlı yaklaşan araçta (`approach_speed_cms` yüksekken) frenleme daha erken başlar.
- `dist_cm <= ADAS_CRITICAL_DIST_CM` (18.0 cm) olduğunda ileri yön PWM komutu tamamen bloke edilir; yalnızca geri gitmeye veya yerinde dönmeye izin verilir.

![Kapalı Çevrim PD ADAS Frenleme](../analysis/figures/fig3_closed_loop_pd_adas_braking.png)

---

## 4. Deadzone, Expo, MIN_PWM/MAX_PWM ve Rampa Sınırlayıcı

- **Deadzone:** Pitch ve Roll eksenlerinde `+/- 12.0 derece` ölü bölge uygulanır (`DEADZONE_PITCH_DEG`, `DEADZONE_ROLL_DEG`).
- **Kübik Expo Eğrisi:** `f(x) = (1 - expo) * x + expo * x^3` (`EXPO_FACTOR = 0.45f`) ile düşük eğim açılarında hassas manevra sağlanır.
- **Skid-Steer Sürtünme Telafisi ve Motor Koruması:** Sıfır olmayan komutlar doğrudan `MIN_PWM = 320` tabanından başlar ve `6xAA` (9V) pil altında `6V` sarı TT motorları korumak için `MAX_PWM = 720` (`PWM_TIMER_PERIOD = 999`) ile sınırlandırılır.
- **Slew-Rate Limiter:** Ani akım sıçramalarını ve şasi mekanik sarsıntılarını önlemek için PWM değişimi `PWM_SLEW_RATE_PER_SEC = 1800.0f` ile rampalanır.

---

## 5. Durum Makinesi ve Aydınlatma/Akustik Senaryoları

![Durum Makinesi Akışı](assets/durum_makinesi_akisi.svg)

![Modlar ve Failsafe Doğrulaması](../analysis/figures/fig4_autonomous_modes_and_failsafe.png)
