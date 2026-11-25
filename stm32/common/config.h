#ifndef SMART_4WD_CONFIG_H
#define SMART_4WD_CONFIG_H

/**
 * ================================================================================
 * STM32F103 & nRF24L01+ ELDIVEN KONTROLLU AKILLI OTONOM 4WD ARAC
 * MERKEZI KONFIGURASYON VE KALIBRASYON DOSYASI (SINGLE SOURCE OF TRUTH - SSOT)
 * ================================================================================
 * Donanim Yapilandirmasi:
 *   - 2x HC-SR04 Ultrasonik Sensor (On + Arka, TIM4_CH3/CH4 5V FT Input Capture)
 *   - 2x SG90 Mikro Servo (On + Arka, TIM3_CH3/CH4 50 Hz)
 *   - 2x LM393 / FC-03 Optik Enkoder (Sol + Sag, PB10/PB11 5V FT EXTI, 20 Yarik)
 * FPU bulunmayan Cortex-M3 cekirdegi icin tum ondalikli sabitler tek duyarlikli
 * 'float' (f soneki) olarak tanimlanmistir.
 * ================================================================================
 */

/* 1. DONANIM SECIM MAKROLARI */
#define MOTOR_DRIVER_L298N          1
#define MOTOR_DRIVER_TB6612FNG      2
#define MOTOR_DRIVER_TYPE           MOTOR_DRIVER_TB6612FNG

#define OLED_CONTROLLER_SH1106      0   /* 0: SSD1306 (0.96"), 1: SH1106 (1.3") */
#define PARK_LED_IS_RGB             1   /* 1: Ortak Katot RGB LED, 0: Ayrik G/Y/R LED */

/* 2. ZAMANLAMA VE KALIBRASYON PERIYOTLARI (MILISANIYE) */
#define GLOVE_CALIB_DURATION_MS     1000U   /* Acilis gyro bias ve Tare suresi */
#define IMU_SAMPLE_PERIOD_MS        10U     /* 100 Hz MPU-6050 okuma ve Kalman adimi */
#define RF_TX_PERIOD_MS             20U     /* 50 Hz nRF24L01+ veri yayin periyodu */
#define FAILSAFE_TIMEOUT_MS         500U    /* 500 ms sinyal kesilirse acil durus */
#define ULTRASONIC_PERIOD_MS        60U     /* Her bir HC-SR04 etkin ornekleme periyodu (ms) */
#define ULTRASONIC_PINGPONG_MS      30U     /* On/Arka sirali tetikleme araligi (crosstalk onleme) */
#define CONTROL_LOOP_PERIOD_MS      10U     /* 100 Hz arac kontrol, odometri ve rampa dongusu */
#define OLED_REFRESH_PERIOD_MS      100U    /* 10 Hz kokpit OLED guncelleme */
#define BTN_DEBOUNCE_MS             35U     /* Buton yazilimsal ark sondurme suresi */

/* 3. ELDIVEN MPU-6050 2-DURUMLU KALMAN FILTRESI VE KALIBRASYON PARAMETRELERI */
#define KF_IMU_Q_ANGLE              0.001f  /* Aci surec gurultusu kovaryansi */
#define KF_IMU_Q_BIAS               0.003f  /* Jiroskop bias surec gurultusu */
#define KF_IMU_R_MEASURE            0.030f  /* Ivmeolcer olcum gurultusu varyansi */
#define KF_IMU_ACCEL_GATE_G         0.15f   /* | ||a|| - 1g | ustu ivme red esigi (g) */
#define KF_IMU_ACCEL_R_MULT         25.0f   /* Dogrusal ivme aninda R carpani */
#define GLOVE_CALIB_MAX_GYRO_DPS    12.0f   /* Kalibrasyonda izin verilen azami el hareketi */
#define GLOVE_CALIB_MIN_SAMPLES     20U     /* Gecerli kalibrasyon icin asgari duragan ornek */

/* 4. ARAC CIFT HC-SR04 (ON + ARKA) MEDYAN + 1D KALMAN FILTRESI */
#define MEDIAN_WINDOW_SIZE          5U      /* Anlik spike reddi icin medyan penceresi */
#define US_MIN_VALID_CM             2.0f    /* Fiziksel minimum gecerli olcum (cm) */
#define US_MAX_VALID_CM             400.0f  /* Fiziksel maksimum gecerli olcum (cm) */
#define KF_DIST_Q_POS               0.25f   /* Mesafe durum surec gurultusu */
#define KF_DIST_Q_VEL               1200.0f /* Beyaz ivme gurultusu varyansi (cm/s^2)^2 */
#define KF_DIST_R_MEAS              4.00f   /* HC-SR04 olcum gurultusu varyansi */
#define US_OPEN_SPACE_CONFIRM_COUNT 2U      /* Acik alan/timeout onay ardisik ornek sayisi */
#define US_ECHO_TIMEOUT_MS          35U     /* Echo gelmezse acik alan timeout suresi (ms) */

/* 5. CIFT YONLU (ON + ARKA) KAPALI CEVRIM PD ADAS FRENLEME */
#define ADAS_ENGAGE_DIST_CM         55.0f   /* ADAS PD frenleme mudahale esigi (cm) */
#define ADAS_REF_DIST_CM            20.0f   /* Hedef yumusak durus mesafesi (cm) */
#define ADAS_CRITICAL_DIST_CM       18.0f   /* Kritik mesafe: ilgili yon tamamen bloke (cm) */
#define ADAS_KP                     1.00f   /* Konum hatasi oransal fren kazanci */
#define ADAS_KD                     0.85f   /* Yaklasma hizi ongorulu turevsel fren kazanci */
#define ADAS_HYSTERESIS_CM          3.0f    /* Blokaj kaldirma histerezis payi (cm) */

/* 6. 2x LM393 (FC-03) OPTIK ENKODER VE ODOMETRI PARAMETRELERI */
#define ENC_SLOTS_PER_REV           20U     /* Sari TT motor optik enkoder disk yarik sayisi */
#define WHEEL_DIAMETER_CM           6.50f   /* Standart 4WD sari TT tekerlek capi (cm) */
#define WHEEL_CIRCUMFERENCE_CM      20.4204f /* PI * 6.50 cm -> 1.021 cm / yarik */
#define WHEEL_TRACK_WIDTH_CM        14.50f  /* Sol-sag tekerlek iz genisligi (cm) */
#define ENC_MIN_PULSE_INTERVAL_US   1500U   /* Optik glitch reddi minimum darbe araligi (us) */
#define ENC_PULSE_TIMEOUT_US        250000U /* Darbe gelmezse hiz sifirlama zaman asimi (us) */
#define ENC_VEL_EMA_ALPHA           0.25f   /* Tekerlek hizi alcak geciren EMA katsayisi */
#define ENC_SYNC_KP                 2.20f   /* Duz gidiste hiz farki oransal kazanci */
#define ENC_SYNC_KI                 6.00f   /* Duz gidiste kumulatif mesafe farki kazanci */
#define ENC_SYNC_MAX_PWM_TRIM       80.0f   /* Duz gidis senkronizasyonu azami PWM duzeltmesi */

/* 7. 3S LIPO BESLEME, DEADZONE, EXPO, PWM SINIRLARI VE SLEW-RATE RAMPA KORUMASI */
#define BATTERY_NOMINAL_V           11.1f   /* 3S LiPo nominal gerilim (V) */
#define BATTERY_MAX_V               12.6f   /* 3S LiPo tam sarj gerilimi (V) */
#define BATTERY_MIN_V               9.9f    /* 3S LiPo hucre basina 3.3V kesim esigi (V) */
#define DEADZONE_PITCH_DEG          12.0f   /* Eldiven one/arkaya olu bolge (+/- derece) */
#define DEADZONE_ROLL_DEG           12.0f   /* Eldiven saga/sola olu bolge (+/- derece) */
#define MAX_TILT_DEG                45.0f   /* Tam olcek egim acisi (+/- derece) */
#define EXPO_FACTOR                 0.45f   /* Hassas dusuk hiz kontrolu expo katsayisi */
#define PWM_TIMER_PERIOD            999U    /* TIM2 ARR degeri (0..999) */
#define MIN_PWM                     250U    /* 3S LiPo altinda 4WD skid-steer baslangic PWM */
#define MAX_PWM                     540U    /* 3S LiPo (11.1V/12.6V) ile 6V TT motor koruma tavani */
#define PWM_SLEW_RATE_PER_SEC       1500.0f /* Saniyede izin verilen azami PWM degisimi */
#define CRUISE_SPEED_STEP_PCT       10U     /* Mod 1 Hiz +/- buton artis adimi (%) */
#define CRUISE_MAX_SPEED_PCT        100U    /* Mod 1 azami hiz yuzdesi */

/* 8. AYDINLATMA, ON/ARKA PARK SENSORU VE BUZZER ESIKLERI */
#define PARK_LED_GREEN_CM           50.0f   /* > 50 cm: Yesil guvenli bolge */
#define PARK_LED_YELLOW_CM          25.0f   /* 25..50 cm: Sari uyari, < 25 cm: Kirmizi */
#define PARK_BEEP_MIN_MS            80U     /* Cok yakin engelde en hizli bip periyodu */
#define PARK_BEEP_MAX_MS            700U    /* Uzak engelde en yavas bip periyodu */
#define REVERSE_BEEP_PERIOD_MS      350U    /* Geri viteste engel uzakken sabit ikaz periyodu */
#define FAILSAFE_BEEP_PERIOD_MS     250U    /* Sinyal yok failsafe ikaz periyodu */
#define BRAKE_LIGHT_HOLD_MS         300U    /* Yavaslama sonrasi fren lambasi tutma suresi */

/* 9. CIFT SG90 MIKRO SERVO ACILARI VE DARBE GENISLIKLERI (TIM3 50 HZ) */
#define SERVO_ANGLE_RIGHT_DEG       0U      /* 0 derece: Sag tarama acisi */
#define SERVO_ANGLE_CENTER_DEG      90U     /* 90 derece: Tam merkez (on veya arka) */
#define SERVO_ANGLE_LEFT_DEG        180U    /* 180 derece: Sol tarama acisi */
#define SERVO_MIN_PULSE_US          500U    /* 0 derece PWM darbesi (us) */
#define SERVO_MAX_PULSE_US          2400U   /* 180 derece PWM darbesi (us) */

/* 10. MOD 3 (OTONOM DUR-BAK-DON) VE MOD 4 (SENSOR + ENKODERLI PARALEL PARK) */
#define AUTO_CRUISE_SPEED_PCT       50U     /* Mod 3 otonom ileri seyir hizi (%) */
#define AUTO_TURN_SPEED_PCT         60U     /* Mod 3 donus motor gucu (%) */
#define AUTO_OBSTACLE_STOP_CM       32.0f   /* Mod 3 engel durma mesafesi (cm) */
#define AUTO_BRAKE_WAIT_MS          250U    /* Durduktan sonra sarsinti sonumleme suresi */
#define AUTO_SERVO_SETTLE_MS        450U    /* SG90 90 derece donus + HC-SR04 oturma suresi */
#define AUTO_SERVO_SWEEP180_MS      600U    /* SG90 0->180 tam tarama + oturma suresi */
#define AUTO_SERVO_RECENTER_MS      320U    /* SG90 merkeze donus + taze on okuma suresi */
#define AUTO_TURN_TARGET_DEG        90.0f   /* Enkoderli otonom donus hedef acisi (derece) */
#define AUTO_TURN_DURATION_MS       480U    /* Enkoder yoksa ~90 derece donus suresi (ms) */
#define AUTO_REVERSE_ESCAPE_MS      380U    /* Iki yon de kapaliysa arka sensor korumali geri cikis */

#define PARK_SEARCH_SPEED_PCT       38U     /* Mod 4 bosluk arama hizi (%) */
#define PARK_MANEUVER_SPEED_PCT     52U     /* Mod 4 manevra motor gucu (%) */
#define PARK_SIDE_WALL_MAX_CM       25.0f   /* Yandaki ilk engeli/araci tanima siniri (cm) */
#define PARK_GAP_MIN_DEPTH_CM       35.0f   /* Park boslugu kabul minimum derinligi (cm) */
#define PARK_GAP_HYSTERESIS_CM      3.0f    /* Bosluk olcumu gurultu histerezisi (cm) */
#define PARK_MIN_GAP_CM             32.0f   /* LM393 enkoderle olculen asgari park cebi boyu (cm) */
#define PARK_MIN_GAP_TIME_MS        900U    /* Enkoder yoksa yedek bosluk zamanlayici esigi (ms) */
#define PARK_TURN_TARGET_DEG        42.0f   /* Enkoderli T1 geri-sag giris hedef acisi (derece) */
#define PARK_T1_BACK_RIGHT_MS       650U    /* T1: Geri-saga kirarak cebe giris suresi */
#define PARK_T2_BACK_STRAIGHT_MS    550U    /* T2: Duz geri giris suresi (Arka HC-SR04 korumali) */
#define PARK_T3_BACK_LEFT_MS        650U    /* T3: Geri-sola toparlama suresi */
#define PARK_T4_FORWARD_ALIGN_MS    300U    /* T4: Cep icinde ileri kisa duzeltme suresi */

/* 11. ACILIS SELF-TEST ZAMANLAMASI (SIRALI CIFT SERVO + LED + BUZZER) */
#define SELFTEST_STEP_MS            220U    /* Her self-test adiminin suresi (ms) */

/* 12. nRF24L01+ HABERLESME PARAMETRELERI */
#define RF_CHANNEL                  76U     /* 2.476 GHz (Wi-Fi kalabaligindan uzak kanal) */
#define RF_PAYLOAD_SIZE             11U     /* RfControlPacket_t boyutu (byte, < 32) */

#endif /* SMART_4WD_CONFIG_H */
