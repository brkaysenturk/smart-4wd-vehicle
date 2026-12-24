#include "ultrasonic_filter.h"
#include "config.h"

void Median5_Init(Median5Filter_t *mf, float initial_cm)
{
    uint8_t i;
    if (mf == 0)
    {
        return;
    }
    for (i = 0U; i < US_MEDIAN_MAX_WINDOW; ++i)
    {
        mf->buffer[i] = initial_cm;
    }
    mf->count = 0U;
    mf->write_idx = 0U;
    mf->out_of_range_count = 0U;
    mf->last_valid_cm = initial_cm;
}

float Median5_Push(Median5Filter_t *mf, float raw_cm, float min_valid_cm, float max_valid_cm,
                   bool *out_valid)
{
    float sorted[US_MEDIAN_MAX_WINDOW];
    uint8_t i;
    uint8_t j;
    uint8_t n;
    float key;

    if (mf == 0)
    {
        if (out_valid != 0)
        {
            *out_valid = false;
        }
        return raw_cm;
    }

    if (raw_cm < min_valid_cm)
    {
        if (out_valid != 0)
        {
            *out_valid = false;
        }
        return mf->last_valid_cm;
    }

    if (raw_cm > max_valid_cm)
    {
        if (mf->out_of_range_count < 255U)
        {
            mf->out_of_range_count += 1U;
        }
        if (mf->out_of_range_count < US_OPEN_SPACE_CONFIRM_COUNT)
        {
            if (out_valid != 0)
            {
                *out_valid = false;
            }
            return mf->last_valid_cm;
        }
        raw_cm = max_valid_cm;
    }
    else
    {
        mf->out_of_range_count = 0U;
    }

    mf->buffer[mf->write_idx] = raw_cm;
    mf->write_idx = (uint8_t)((mf->write_idx + 1U) % US_MEDIAN_MAX_WINDOW);
    if (mf->count < US_MEDIAN_MAX_WINDOW)
    {
        mf->count += 1U;
    }

    n = mf->count;
    for (i = 0U; i < n; ++i)
    {
        sorted[i] = mf->buffer[i];
    }

    for (i = 1U; i < n; ++i)
    {
        key = sorted[i];
        j = i;
        while (j > 0U && sorted[j - 1U] > key)
        {
            sorted[j] = sorted[j - 1U];
            j -= 1U;
        }
        sorted[j] = key;
    }

    mf->last_valid_cm = sorted[n / 2U];
    if (out_valid != 0)
    {
        *out_valid = true;
    }
    return mf->last_valid_cm;
}

void UltrasonicKalman_Init(UltrasonicKalman_t *ukf, float q_pos, float q_vel, float r_meas)
{
    if (ukf == 0)
    {
        return;
    }
    ukf->q_pos = q_pos;
    ukf->q_vel = q_vel;
    ukf->r_meas = r_meas;
    UltrasonicKalman_Reset(ukf, 100.0f);
    ukf->initialized = false;
}

void UltrasonicKalman_Reset(UltrasonicKalman_t *ukf, float initial_d_cm)
{
    if (ukf == 0)
    {
        return;
    }
    ukf->d_cm = initial_d_cm;
    ukf->d_dot_cms = 0.0f;
    ukf->P[0][0] = 4.0f;
    ukf->P[0][1] = 0.0f;
    ukf->P[1][0] = 0.0f;
    ukf->P[1][1] = 10.0f;
    ukf->initialized = true;
}

void UltrasonicKalman_Update(UltrasonicKalman_t *ukf, float z_cm, float dt_s,
                             float *out_d_cm, float *out_approach_cms)
{
    float p00;
    float p01;
    float p10;
    float p11;
    float d_pred;
    float v_pred;
    float S;
    float K0;
    float K1;
    float innov;

    if (ukf == 0)
    {
        return;
    }

    if (!ukf->initialized)
    {
        UltrasonicKalman_Reset(ukf, z_cm);
        if (out_d_cm != 0) { *out_d_cm = ukf->d_cm; }
        if (out_approach_cms != 0) { *out_approach_cms = 0.0f; }
        return;
    }

    if (dt_s <= 0.0f)
    {
        dt_s = (float)ULTRASONIC_PERIOD_MS * 0.001f;
    }

    /* 1. Adim: Sabit hizli hareket + beyaz ivme gurultusu (Q) modeliyle tahmin (Predict) */
    d_pred = ukf->d_cm + ukf->d_dot_cms * dt_s;
    if (d_pred < 0.0f)
    {
        d_pred = 0.0f;
    }
    v_pred = ukf->d_dot_cms;

    {
        float dt2 = dt_s * dt_s;
        float dt3 = dt2 * dt_s;
        float dt4 = dt2 * dt2;
        float q_acc = ukf->q_vel;

        p00 = ukf->P[0][0] + dt_s * (ukf->P[1][0] + ukf->P[0][1] + dt_s * ukf->P[1][1])
              + ukf->q_pos * dt_s + 0.25f * dt4 * q_acc;
        p01 = ukf->P[0][1] + dt_s * ukf->P[1][1] + 0.5f * dt3 * q_acc;
        p10 = ukf->P[1][0] + dt_s * ukf->P[1][1] + 0.5f * dt3 * q_acc;
        p11 = ukf->P[1][1] + dt2 * q_acc;
    }

    /* 2. Adim: Olcum guncellemesi (Update, H = [1, 0]) */
    S = p00 + ukf->r_meas;
    if (S < 1e-6f)
    {
        S = 1e-6f;
    }
    K0 = p00 / S;
    K1 = p10 / S;

    innov = z_cm - d_pred;
    ukf->d_cm = d_pred + K0 * innov;
    if (ukf->d_cm < 0.0f)
    {
        ukf->d_cm = 0.0f;
    }
    ukf->d_dot_cms = v_pred + K1 * innov;

    ukf->P[0][0] = (1.0f - K0) * p00;
    ukf->P[0][1] = (1.0f - K0) * p01;
    ukf->P[1][0] = p10 - K1 * p00;
    ukf->P[1][1] = p11 - K1 * p01;

    {
        float p_sym = 0.5f * (ukf->P[0][1] + ukf->P[1][0]);
        ukf->P[0][1] = p_sym;
        ukf->P[1][0] = p_sym;
    }

    if (out_d_cm != 0)
    {
        *out_d_cm = ukf->d_cm;
    }
    if (out_approach_cms != 0)
    {
        /* Engele yaklasirken d_dot negatif oldugundan yaklasma hizi -d_dot_cms olur */
        *out_approach_cms = (ukf->d_dot_cms < 0.0f) ? (-ukf->d_dot_cms) : 0.0f;
    }
}

void UltrasonicPipeline_Init(Median5Filter_t *mf, UltrasonicKalman_t *ukf, float initial_cm)
{
    Median5_Init(mf, initial_cm);
    UltrasonicKalman_Init(ukf, KF_DIST_Q_POS, KF_DIST_Q_VEL, KF_DIST_R_MEAS);
    UltrasonicKalman_Reset(ukf, initial_cm);
}

void UltrasonicPipeline_Invalidate(Median5Filter_t *mf, UltrasonicKalman_t *ukf)
{
    if (mf != 0)
    {
        mf->count = 0U;
        mf->write_idx = 0U;
        mf->out_of_range_count = 0U;
        mf->last_valid_cm = US_MAX_VALID_CM;
    }
    if (ukf != 0)
    {
        ukf->d_cm = US_MAX_VALID_CM;
        ukf->initialized = false;
        ukf->d_dot_cms = 0.0f;
    }
}

void UltrasonicPipeline_Step(Median5Filter_t *mf, UltrasonicKalman_t *ukf,
                             float raw_cm, float dt_s, UltrasonicState_t *out_state)
{
    bool valid = false;
    float med_cm;
    float filt_cm = raw_cm;
    float approach_cms = 0.0f;

    med_cm = Median5_Push(mf, raw_cm, US_MIN_VALID_CM, US_MAX_VALID_CM, &valid);
    if (valid)
    {
        UltrasonicKalman_Update(ukf, med_cm, dt_s, &filt_cm, &approach_cms);
    }
    else if (ukf != 0)
    {
        filt_cm = ukf->d_cm;
        approach_cms = (ukf->d_dot_cms < 0.0f) ? (-ukf->d_dot_cms) : 0.0f;
    }

    if (out_state != 0)
    {
        out_state->raw_cm = raw_cm;
        out_state->median_cm = med_cm;
        out_state->filtered_cm = filt_cm;
        out_state->approach_speed_cms = approach_cms;
        out_state->measurement_valid = valid;
    }
}
