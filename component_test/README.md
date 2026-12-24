# Donanım Bileşen Testi (`component_test/`)

Bu klasör, şasi mekanik montajı tamamlanmadan önce masaüstünde (tekerlekler havada olacak şekilde) **ESP32-WROOM-32 (CP2102, Dahili PCB Antenli)**, **Çift HC-SR04**, **Çift SG90 Servo**, **2x LM393 Optik Enkoder**, pasif buzzer, motorlar ve **ESP-NOW** bileşenlerini adım adım doğrulamak için hazırlanmıştır.

> **Canlı ESP32 Test Kodu:** Doğrudan Arduino IDE ile açıp yüklemek için [`esp32/bench_test_esp32/bench_test_esp32.ino`](../esp32/bench_test_esp32/bench_test_esp32.ino) dosyasını kullanın (Seri Monitör: `115200 baud`).

## Masaüstü Doğrulama Adımları

1. **5V -> 3.3V Pin Güvenliği Kontrolü (ZORUNLU):**
   - Ön (`GPIO 34`) ve arka (`GPIO 35`) HC-SR04 `ECHO` hatlarında **`1 kOhm` (seri) + `2 kOhm` (GND)** gerilim bölücünün bağlı olduğunu multimetreyle doğrulayın (`~3.3V` tepe gerilimi).
   - `2x LM393` enkoder modüllerinin (`GPIO 36`, `GPIO 39`) **`3V3`** hattından beslendiğini doğrulayın.
2. **Güç ve Regülasyon Testi (3S LiPo + Multimetre):**
   - 3S LiPo pil hücrelerinin dengeli ve `>= 3.7V/hücre` (`11.1V–12.6V`) olduğunu, XT60 kutuplamasının ve `5A–10A` inline sigortanın doğru bağlandığını doğrulayın; balans ucuna düşük voltaj alarmını (`3.5V/hücre`) takın.
   - ESP32 bağlanmadan önce 5V Buck regülatör trimpotunu `11.1V–12.6V` 3S LiPo girişi altında multimetre ile tam `5.00 V` çıkışa ayarlayın.
   - `470 uF` – `1000 uF` (`25V` sınıfı) Buck çıkış ve motor `VM` kondansatörlerinin kutuplarına (`+` / `-`) dikkat edin.
   - Eldiven tarafında (`ESP32-C3 SuperMini`) boost gerekmeden `18650 -> korumalı TP4056 -> ON/OFF Anahtar -> 470 uF -> 5V` bağlantısını kullanın.
3. **Pasif Buzzer (`BENCH_BUZZER`):**
   - Pasif buzzerın (`GPIO 23`, LEDC `2500 Hz`) açılışta kısa bip tonu verdiğini doğrulayın. Nihai v2.0 araç donanımında harici park, fren ve geri vites LED'leri devre dışıdır (`17` güvenli GPIO).
4. **Çift SG90 Servo Yumuşak Sıralı Tarama (`BENCH_DUAL_SERVO_SWEEP`):**
   - Ön (`GPIO 18`) ve Arka (`GPIO 19`) 50 Hz LEDC üzerinden sırayla `10 -> 170 -> 90 derece` hareketinin `80 deg/s` yumuşak hız sınırıyla takılma olmadan gerçekleştiğini doğrulayın.
5. **Çift HC-SR04 Ping-Pong (`BENCH_DUAL_ULTRASONIC_READ`):**
   - Ön (`TRIG GPIO 16 / ECHO GPIO 34`) ve Arka (`TRIG GPIO 17 / ECHO GPIO 35`) hatlarının `30 ms` ping-pong tetiklemeyle doğru mesafe okuduğunu Seri Monitör'de (`ON:XXcm | ARK:YYcm`) doğrulayın.
6. **Motor Yönü ve 2x LM393 Optik Enkoder (`BENCH_MOTOR_AND_ENCODER`):**
   - Şasi yerden yüksekte iken sol (`PWMA GPIO 25`, `AIN1/AIN2 GPIO 26/27`) ve sağ (`PWMB GPIO 14`, `BIN1/BIN2 GPIO 13/32`) motor çiftlerinin önce ileri, sonra geri döndüğünü ve `FALLING` kesmeli Seri Monitör'de `ENC L/R` sayacı ile `HIZ: cm/s` değerinin aktığını teyit edin.
7. **Eldiven Kalibrasyonu ve ESP-NOW (`BENCH_ESPNOW_LINK_PING`):**
   - Eldiven (`GPIO 6 SDA / GPIO 10 SCL`, butonlar `GPIO 3/1/4`, durum LED'i kapalı) açıldığında ~1 sn otomatik Tare kalibrasyonu yapar ve `115200 baud` USB Seri Monitör'de 5 Hz canlı telemetri verir; eşleşme beklemeden araç Seri Monitör'de `ENOW_PKT` sayacı düzenli olarak artmalıdır.
