# Donanım Bileşen Testi (`component_test/`)

Bu klasör, şasi mekanik montajı tamamlanmadan önce masaüstünde (tekerlekler havada olacak şekilde) **Çift HC-SR04**, **Çift SG90 Servo**, **2x LM393 Optik Enkoder**, aydınlatma, motor ve RF bileşenlerini adım adım doğrulamak için hazırlanmıştır.

## Masaüstü Doğrulama Adımları

1. **Güç ve Regülasyon Testi (Multimetre):**
   - Anahtar açılmadan önce 5V Buck regülatör trimpotunu multimetre ile tam `5.00 V` çıkışa ayarlayın.
   - `470 uF` – `1000 uF` çıkış kondansatörünün kutuplarına (`+` / `-`) dikkat edin.
2. **Aydınlatma ve Buzzer (`BENCH_LED_BUZZER`):**
   - Ön/arka park LED (Yeşil-Sarı-Kırmızı), arka 2x kırmızı fren LED'i ve arka 1x beyaz geri vites LED'inin `220 Ohm` – `330 Ohm` seri dirençlerle doğru yandığını doğrulayın.
3. **Çift SG90 Servo Sıralı Tarama (`BENCH_DUAL_SERVO_SWEEP`):**
   - `TIM3_CH3` (`PB0` Ön) ve `TIM3_CH4` (`PB1` Arka) üzerinden 50 Hz darbeyle sırayla `0 -> 180 -> 90 derece` hareketinin takılma olmadan gerçekleştiğini doğrulayın.
4. **Çift HC-SR04 5V Toleranslı Input Capture (`BENCH_DUAL_ULTRASONIC_READ`):**
   - Ön (`PB8` FT) ve Arka (`PB9` FT) `ECHO` hatlarının `30 ms` ping-pong tetiklemeyle birbirini bozmadan doğru mesafe okuduğunu OLED üzerinden izleyin (`ON:XX ARK:YY CM`).
5. **Motor Yönü ve 2x LM393 Optik Enkoder (`BENCH_MOTOR_AND_ENCODER`):**
   - Şasi yerden yüksekte iken sol ve sağ motor çiftlerinin önce ileri, sonra geri döndüğünü ve OLED'de `CM/S` hız değerinin `LM393` (`PB10`/`PB11`) kesmeleriyle sıfırdan farklı aktığını teyit edin.
6. **Eldiven Kalibrasyonu ve RF Link (`BENCH_RF_LINK_PING`):**
   - Eldiven açıldığında `PC13` LED 1 sn kalibrasyon gösterir; ardından araç OLED'de `MOD 1: SABIT HIZ` ve `HIZ: %0` yazısına geçer.
