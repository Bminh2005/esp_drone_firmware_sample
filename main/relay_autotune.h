#ifndef RELAY_AUTOTUNE_H
#define RELAY_AUTOTUNE_H

#include <stdbool.h>
#include <math.h>

/**
 * Relay Feedback Auto-Tuner (chuẩn công nghiệp — ArduPilot AutoTune / Betaflight chirp).
 *
 * Nguyên lý:
 *   1. Thay PID bằng bộ relay (bang-bang) ±d quanh setpoint, kích dao động nhỏ có kiểm soát.
 *   2. Đo chu kỳ dao động tới hạn Tu và biên độ a (từ gyro rate).
 *   3. Tính ultimate gain: Ku = 4d / (π·a)
 *   4. Tính PID theo Tyreus–Luyben (an toàn hơn Ziegler–Nichols cho drone):
 *        Kp = 0.45·Ku
 *        Ki = Kp / (2.2·Tu)
 *        Kd = Kp · Tu / 6.3
 *
 * Dùng cho vòng RATE (giống ArduPilot rate autotune). Chạy trên test rig 1 trục
 * hoặc hover có dây bảo hiểm — mini drone quán tính xoay rất nhỏ, dễ lật nếu d quá lớn.
 *
 * Gyro đã được LPF ~35Hz trong state_estimator (đủ chống nhiễu motor coreless).
 */

typedef struct
{
    bool active;         // đang chạy relay
    bool done;           // đã tính xong
    int axis;            // 0=roll, 1=pitch, 2=yaw

    float amplitude;     // biên relay (sai lệch lực đẩy ±d)
    float hysteresis;    // dải trễ trên gyro rate (°/s)

    bool relay_state;    // trạng thái relay hiện tại
    float max_val, min_val;

    float period_sum, amp_sum;
    int cycle_count;
    uint32_t last_edge_us;

    // kết quả
    float Tu, a, Ku;
    float Kp, Ki, Kd;
} relay_autotune_t;

static inline void relay_autotune_reset(relay_autotune_t *t, int axis, float amplitude)
{
    t->active = true;
    t->done = false;
    t->axis = axis;
    t->amplitude = amplitude;
    t->hysteresis = 0.5f; // °/s — lọc nhiễu rung motor

    t->relay_state = true;
    t->max_val = -1000.0f;
    t->min_val = 1000.0f;
    t->period_sum = 0.0f;
    t->amp_sum = 0.0f;
    t->cycle_count = 0;
    t->last_edge_us = 0;

    t->Tu = t->a = t->Ku = 0.0f;
    t->Kp = t->Ki = t->Kd = 0.0f;
}

/**
 * Cập nhật relay autotune. Trả về lực điều khiển relay cho trục đang tune.
 * setpoint = 0 (rate mode). error = -gyro_rate.
 */
static inline float relay_autotune_update(relay_autotune_t *t, float gyro_rate, uint32_t now_us)
{
    if (!t->active)
        return 0.0f;

    float error = -gyro_rate;

    if (gyro_rate > t->max_val)
        t->max_val = gyro_rate;
    if (gyro_rate < t->min_val)
        t->min_val = gyro_rate;

    // Relay có trễ (hysteresis) để bỏ qua rung motor
    if (t->relay_state && error < -t->hysteresis)
    {
        t->relay_state = false;

        if (t->last_edge_us > 0)
        {
            float Tu = (now_us - t->last_edge_us) / 1000000.0f;
            float a = (t->max_val - t->min_val) * 0.5f;

            // Kiểm tra hợp lệ: Tu 0.02..2s, a 5..500°/s
            if (Tu > 0.02f && Tu < 2.0f && a > 5.0f && a < 500.0f)
            {
                t->period_sum += Tu;
                t->amp_sum += a;
                t->cycle_count++;
            }
        }
        t->last_edge_us = now_us;
        t->max_val = -1000.0f;
    }
    else if (!t->relay_state && error > t->hysteresis)
    {
        t->relay_state = true;
        t->min_val = 1000.0f;
    }

    // Đủ 5 chu kỳ -> tính PID
    if (t->cycle_count >= 5 && !t->done)
    {
        t->Tu = t->period_sum / (float)t->cycle_count;
        t->a = t->amp_sum / (float)t->cycle_count;
        t->Ku = (4.0f * t->amplitude) / (3.14159265f * t->a);

        // Tyreus–Luyben
        t->Kp = 0.45f * t->Ku;
        t->Ki = t->Kp / (2.2f * t->Tu);
        t->Kd = t->Kp * (t->Tu / 6.3f);

        // Kẹp an toàn cho drone nhỏ (motor coreless trễ ~100ms)
        if (t->Kp < 0.00030f) t->Kp = 0.00030f;
        if (t->Kp > 0.00120f) t->Kp = 0.00120f;
        if (t->Ki < 0.00050f) t->Ki = 0.00050f;
        if (t->Ki > 0.00600f) t->Ki = 0.00600f;
        if (t->Kd < 0.00005f) t->Kd = 0.00005f;
        if (t->Kd > 0.00050f) t->Kd = 0.00050f;

        t->done = true;
        t->active = false;
    }

    return t->relay_state ? t->amplitude : -t->amplitude;
}

#endif // RELAY_AUTOTUNE_H
