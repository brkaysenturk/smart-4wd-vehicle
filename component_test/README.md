# Donanım Bileşen Testi (`component_test`)

Bu klasör, şasi mekanik montajı tamamlanmadan önce masaüstünde (tekerlekler havada olacak şekilde) tüm sensör, eyleyici, aydınlatma ve haberleşme bileşenlerini adım adım doğrulamak için hazırlanmıştır.

## Masaüstü Doğrulama Adımları

1. **Güç ve Regülasyon Testi (Multimetre):**
   - 6xAA pil (9V) anahtarı açılmadan önce buck regülatör trimpotunu multimetre ile tam `5.00 V` çıkışa ayarlayın.
   - `470 uF` – `1000 uF` çıkış kondansatörünün kutuplarına (`+` / `-`) dikkat edin.
2. **Aydınlatma ve Buzzer (`BENCH_LED_BUZZER`):**
   - Ön park LED (Yeşil-Sarı-Kırmızı), arka 2x kırmızı fren LED'i ve arka 1x beyaz geri vites LED'inin `220 Ohm` – `330 Ohm` seri dirençlerle doğru parlaklıkta yandığını doğrulayın.
3. **SG90 Servo Tarama (`BENCH_SERVO_SWEEP`):**
   - `TIM3_CH3` (`PB0`) üzerinden 50 Hz darbeyle `0 derece -> 180 derece -> 90 derece` hareketinin mekanik takılma olmadan gerçekleştiğini doğrulayın.
4. **HC-SR04 5V Toleranslı Input Capture (`BENCH_ULTRASONIC_READ`):**
   - `ECHO` (`PB8`, FT pin) hattının doğru mesafe döndürdüğünü ve elinizi yaklaştırdığınızda park LED'inin Yeşil -> Sarı -> Kırmızı geçişi yaptığını izleyin.
5. **Motor Yönü (`BENCH_MOTOR_DIRECTION`):**
   - Şasi yerden yüksekte iken sol ve sağ motor çiftlerinin önce ileri, sonra geri yönde doğru döndüğünü kontrol edin. Ters dönen motor çiftinin kablolarını değiştirin.
6. **Eldiven Kalibrasyonu ve RF Link (`BENCH_RF_LINK_PING`):**
   - Eldiven açıldığında ilk 1 saniye boyunca elinizi rahat konumda sabit tutun (`PC13` LED hızlı yanıp söner, bitince söner). Araç OLED ekranında `SINYAL BEKLENIYOR` yazısının `MOD 1: SABIT HIZ` ve `HIZ: %0` değerine geçtiğini doğrulayın.
