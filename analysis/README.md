# Analiz ve Doğrulama Araçları (`analysis/`)

Bu dizin, STM32F103 gömülü yazılımındaki sinyal işleme, kontrol teorisi ve durum makinesi algoritmalarının davranışını doğrulamak için 300 DPI çözünürlükte teknik grafikler üreten betikleri barındırır.

## Üretilen Doğrulama Grafikleri

1. [fig1_imu_kalman_and_expo_mapping.png](figures/fig1_imu_kalman_and_expo_mapping.png):
   - Eldiven MPU-6050 2-durumlu Kalman filtresi tepkisi (ham gürültülü ivmeölçer vs. kestirilmiş açı).
   - `+/- 12 derece` ölü bölge, `Expo = 0.45` eğrisi ve `MIN_PWM = 320` – `MAX_PWM = 720` haritalaması.
2. [fig2_ultrasonic_median_kalman_filter.png](figures/fig2_ultrasonic_median_kalman_filter.png):
   - HC-SR04 sensöründen gelen `0 cm` ve `310 cm` ani hatalı okumaların 5 örneklemli medyan filtresi ile temizlenmesi ve 1D Kalman filtresiyle yaklaşma hızı kestirimi.
3. [fig3_closed_loop_pd_adas_braking.png](figures/fig3_closed_loop_pd_adas_braking.png):
   - Kapalı çevrim PD ADAS frenleme davranışının yavaş (`5 cm/s`) ve hızlı (`55 cm/s`) yaklaşma hızlarındaki erken müdahale ve kritik mesafe (`18 cm`) blokaj karakteristiği.
4. [fig4_autonomous_modes_and_failsafe.png](figures/fig4_autonomous_modes_and_failsafe.png):
   - Açılış Self-Test -> Sinyal Bekleme -> Mod 1 (`%0` başlangıç hızı -> `%50` hız artışı) -> Mod 2 geri vites -> `500 ms` Failsafe (`SINYAL YOK`) ve arka fren/geri vites LED senaryosu.

## Çalıştırma

```bash
python -B analysis/generate_validation_plots.py
```
