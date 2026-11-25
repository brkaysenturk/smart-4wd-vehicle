# Analiz ve Doğrulama Araçları (`analysis/`)

Bu dizin, STM32F103 gömülü yazılımındaki sinyal işleme, kontrol teorisi ve durum makinesi algoritmalarının davranışını doğrulamak için 300 DPI tez/IEEE standardında teknik grafikler ve vektörel sistem diyagramları üreten betikleri barındırır.

## Araçlar ve Çıktılar

- **`thesis_style.py`:** Tüm Python figürleri için ortak IEEE/tez Matplotlib stili (`Times New Roman` / `DejaVu Serif`, 300 DPI beyaz arka plan, birleşik renk paleti ve `safe_savefig`).
- **`generate_validation_plots.py`:** `figures/` altında dört adet 300 DPI doğrulama grafiği üretir:
  1. [fig1_imu_kalman_and_expo_mapping.png](figures/fig1_imu_kalman_and_expo_mapping.png): Eldiven MPU-6050 2-durumlu Kalman filtresi tepkisi, `+/- 12 derece` ölü bölge, `Expo = 0.45` eğrisi ve 3S LiPo motor koruma sınırlarında `MIN_PWM = 250` – `MAX_PWM = 540` haritalaması.
  2. [fig2_ultrasonic_median_kalman_filter.png](figures/fig2_ultrasonic_median_kalman_filter.png): HC-SR04 sensöründen gelen `0 cm` ve `310 cm` ani hatalı okumaların 5-örneklemli medyan filtresi ile temizlenmesi ve 1D `[d, d_dot]` Kalman filtresiyle yaklaşma hızı kestirimi.
  3. [fig3_closed_loop_pd_adas_braking.png](figures/fig3_closed_loop_pd_adas_braking.png): Çift yönlü kapalı çevrim PD ADAS frenlemenin farklı yaklaşma hızlarındaki (`5`, `30`, `55 cm/s`) erken müdahale ve kritik blokaj (`18 cm`) karakteristiği.
  4. [fig4_autonomous_modes_and_failsafe.png](figures/fig4_autonomous_modes_and_failsafe.png): Sıralı çift servo self-test, Mod 1 (`%0 -> %50` hız artışı, LM393 sync), Mod 2 geri vites, `500 ms` Failsafe (`SINYAL YOK`) ve arka fren/geri vites LED senaryosu.
- **`generate_diagrams.py`:** `smart_4wd_vehicle.CONFIG` üzerinden doğrudan okuyarak `docs/assets/` altına üç adet beyaz zeminli tez-tipi vektörel SVG diyagramı üretir:
  - `smart_4wd_vehicle_architecture.svg`
  - `smart_4wd_vehicle_flowchart.svg`
  - `smart_4wd_vehicle_power.svg`

## Çalıştırma

```bash
python -B analysis/generate_validation_plots.py
python -B analysis/generate_diagrams.py
```
