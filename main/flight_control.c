#include "flight_control.h"
#include "state_estimator.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "relay_autotune.h"
#include <math.h>

#define RAD_TO_DEG (180.0f / 3.1415926535f)
#define DEG_TO_RAD (3.1415926535f / 180.0f)
// Mức ga lơ lửng nền chuẩn hóa (45%)

typedef struct
{
    float kp, ki, kd;
    float i_term;
    float last_input;
    float d_lpf; // [CẢI TIẾN XINWEI] Lưu giá trị D-term đã qua bộ lọc LPF
    float i_max;
    float out_max;
} pid_t;
static float s_current_motor_targets[4] = {0.0f, 0.0f, 0.0f, 0.0f};
// Các bộ điều khiển PID phân tầng
static pid_t pid_alt_pos, pid_alt_vel;
static pid_t pid_pos_x, pid_pos_y;
static pid_t pid_vel_x, pid_vel_y;
static pid_t pid_angle_roll, pid_angle_pitch;
static pid_t pid_rate_roll, pid_rate_pitch, pid_rate_yaw;

// Relay Feedback Auto-Tuner (ArduPilot/Betaflight style)
static relay_autotune_t s_autotune;
static bool s_autotune_apply_pending = false;

// Trim cố định bù mô-men lệch cơ khí (âm roll = đẩy bên phải lên, chống nghiêng phải)
static float s_roll_trim = -0.01f;

static float s_pitch_trim = -0.03f;
static float s_yaw_trim = 0.0f;

// Vị trí tham chiếu cho pos hold (chốt lúc cất cánh)
static float s_pos_ref_x = 0.0f, s_pos_ref_y = 0.0f;
static bool s_pos_ref_set = false;

static float s_motor_pwm[4] = {0.0f};
static float s_inverted_timer = 0.0f; // Bộ đếm thời gian lật ngửa
static const char *TAG = "FLIGHT_CTRL";
static flight_ctrl_debug_t s_debug_data = {0};

// --- THUẬT TOÁN PID COMPUTATION ĐÃ NÂNG CẤP BỘ LỌC D-TERM LPF ---
static inline float pid_compute(pid_t *pid, float setpoint, float input, float dt)
{
    if (dt < 0.0005f || dt > 0.02f)
    {                                    // reject bad dt
        return pid->i_term + pid->d_lpf; // keep previous output roughly
    }

    float error = setpoint - input;

    // P-term
    float p_out = pid->kp * error;

    // I-term với anti-windup (kẹp trực tiếp theo i_max)
    // BUG FIX: trước đây chia i_max/ki (≈200) khiến i_term gần như không bị giới hạn → windup.
    pid->i_term += pid->ki * error * dt;
    if (pid->i_term > pid->i_max)
        pid->i_term = pid->i_max;
    if (pid->i_term < -pid->i_max)
        pid->i_term = -pid->i_max;

    // D-term trên MEASUREMENT (không phải error) để tránh derivative kick
    float d_raw = -pid->kd * (input - pid->last_input) / dt;
    pid->last_input = input;

    // LPF alpha=0.05 @ 250Hz (loop thực tế 250Hz, dt=0.004) → fc ≈ 2Hz
    // Lọc mạnh noise gyro do rung motor (trước đây alpha=0.15 @ "500Hz" cho fc≈6.5Hz → lọt noise)
    pid->d_lpf += 0.15f * (d_raw - pid->d_lpf);

    // Clamp D-term chặt hơn: ±0.10 -> ±0.03 (chặn D-term khuếch đại noise chiếm ưu thế)
    if (pid->d_lpf > 0.06f)
        pid->d_lpf = 0.06f;
    if (pid->d_lpf < -0.06f)
        pid->d_lpf = -0.06f;

    // Tổng hợp
    float output = p_out + pid->i_term + pid->d_lpf;
    if (output > pid->out_max)
        output = pid->out_max;
    if (output < -pid->out_max)
        output = -pid->out_max;

    return output;
}

static inline void pid_reset(pid_t *pid)
{
    pid->i_term = 0.0f;
    pid->last_input = 0.0f;
    pid->d_lpf = 0.0f;
}

void flight_control_init(void)
{
    // 1. CẤU HÌNH PHẦN CỨNG LEDC PWM DRIVER CHO 4 ĐỘNG CƠ
    ledc_timer_config_t ledc_timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_num = LEDC_TIMER_0,
        .duty_resolution = LEDC_PWM_RES,
        .freq_hz = LEDC_PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK};
    ESP_ERROR_CHECK(ledc_timer_config(&ledc_timer));

    gpio_num_t motor_gpios[4] = {MOTOR_1_GPIO, MOTOR_2_GPIO, MOTOR_3_GPIO, MOTOR_4_GPIO};
    for (int i = 0; i < 4; i++)
    {
        ledc_channel_config_t ledc_channel = {
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = (ledc_channel_t)i,
            .timer_sel = LEDC_TIMER_0,
            .intr_type = LEDC_INTR_DISABLE,
            .gpio_num = motor_gpios[i],
            .duty = 0,
            .hpoint = 0};
        ESP_ERROR_CHECK(ledc_channel_config(&ledc_channel));
    }

    // 2. CẤU HÌNH BỘ THAM SỐ PID TỐI ƯU (CHUẨN XINWEI E1)

    // ============ TẦNG 4: RATE PID (VÒNG TRONG CÙNG) ============
    // Giá trị đã bay được 0.26m (log 180622): kp thấp tránh lật, I bù mô-men lệch.
    // Tăng ki 0.001 -> 0.003: bù mô-men lệch nhanh hơn (log 070719 nghiêng +13° do I quá chậm).
    pid_rate_roll = (pid_t){.kp = 0.00035f, .ki = 0.003f, .kd = 0.00006f, .i_max = 0.08f, .out_max = 0.20f};
    pid_rate_pitch = (pid_t){.kp = 0.00035f, .ki = 0.003f, .kd = 0.00006f, .i_max = 0.08f, .out_max = 0.20f};
    pid_rate_yaw = (pid_t){.kp = 0.020f, .ki = 0.010f, .kd = 0.000000f, .i_max = 0.12f, .out_max = 0.40f};

    // Khởi tạo bộ tự hiệu chỉnh mờ cho rate roll/pitch (bám quanh hệ số nền trên)

    // ============ TẦNG 3: ANGLE PID (GÓC NGHIÊNG → RATE MỤC TIÊU) ============
    pid_angle_roll = (pid_t){.kp = 3.0f, .ki = 0.0f, .kd = 0.0f, .i_max = 0.0f, .out_max = 80.0f};
    pid_angle_pitch = (pid_t){.kp = 3.0f, .ki = 0.0f, .kd = 0.0f, .i_max = 0.0f, .out_max = 80.0f};
    // ============ TẦNG 2: VELOCITY PID (POS HOLD OPTICAL FLOW) ============
    pid_vel_x = (pid_t){.kp = 16.0f, .ki = 0.0f, .kd = 0.0f, .i_max = 0.0f, .out_max = 12.0f};
    pid_vel_y = (pid_t){.kp = 16.0f, .ki = 0.0f, .kd = 0.0f, .i_max = 0.0f, .out_max = 12.0f};
    // ============ TẦNG 1.5: POSITION PID (KÉO VỀ ĐIỂM XUẤT PHÁT) ============
    pid_pos_x = (pid_t){.kp = 1.4f, .ki = 0.02f, .kd = 0.0f, .i_max = 0.5f, .out_max = 0.7f};
    pid_pos_y = (pid_t){.kp = 1.4f, .ki = 0.02f, .kd = 0.0f, .i_max = 0.5f, .out_max = 0.7f};
    // ============ TẦNG ALT ============
    // pid_alt_pos = (pid_t){.kp = 0.20f, .ki = 0.0f, .kd = 0.0f, .i_max = 0.0f, .out_max = 0.15f};
    pid_alt_pos = (pid_t){.kp = 0.25f, .ki = 0.0f, .kd = 0.0f, .i_max = 0.0f, .out_max = 0.12f};
    pid_alt_vel = (pid_t){.kp = 0.18f, .ki = 0.03f, .kd = 0.06f, .i_max = 0.15f, .out_max = 0.15f};
    ESP_LOGI(TAG, "LEDC Motors & LPF Filtered PID Controller Initialized");
    flight_control_disarm_motors();
}

void flight_control_disarm_motors(void)
{
    for (int i = 0; i < 4; i++)
    {
        s_motor_pwm[i] = 0.0f;
        ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)i, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)i);
    }
}

// Helper hàm kẹp giá trị inline gọn gàng
static inline float clampf(float val, float min, float max)
{
    if (val < min)
        return min;
    if (val > max)
        return max;
    return val;
}
void flight_control_step(const uav_state_t *state, const drone_setpoint_t *setpoint, float dt)
{
    // === TELEMETRY LOGGING ===
    s_debug_data.z_target = setpoint->z_target;
    s_debug_data.z_state = state->z;
    s_debug_data.vx_state = state->vx;
    s_debug_data.vy_state = state->vy;
    s_debug_data.roll_deg = state->roll_deg;
    s_debug_data.pitch_deg = state->pitch_deg;
    s_debug_data.gyro_x = state->gyro_x * RAD_TO_DEG;
    s_debug_data.gyro_y = state->gyro_y * RAD_TO_DEG;
    s_debug_data.gyro_z = state->gyro_z * RAD_TO_DEG;

    static float s_ramped_z_target = 0.0f;
    static float s_filtered_target_pitch = 0.0f;
    static float s_filtered_target_roll = 0.0f;

    // === BẢO VỆ 1: KHI TẮT ĐỘNG CƠ (DISARM) ===
    if (!setpoint->armed)
    {
        s_inverted_timer = 0.0f;
        s_ramped_z_target = 0.0f;
        s_filtered_target_pitch = 0.0f;
        s_filtered_target_roll = 0.0f;

        // Reset rate PID khi disarmed để xoá I-term của lần bay trước
        // (khi đã armed mà còn trên sàn thì KHÔNG reset để I-term bù được gyro bias DC)
        pid_reset(&pid_rate_roll);
        pid_reset(&pid_rate_pitch);
        pid_reset(&pid_rate_yaw);

        s_debug_data.u_z = 0.0f;
        s_debug_data.target_pitch_deg = 0.0f;
        s_debug_data.target_roll_deg = 0.0f;
        s_debug_data.target_rate_roll = 0.0f;
        s_debug_data.target_rate_pitch = 0.0f;
        s_debug_data.u_roll = 0.0f;
        s_debug_data.u_pitch = 0.0f;
        s_debug_data.u_yaw = 0.0f;

        flight_control_disarm_motors();
        return;
    }
    if (setpoint->motor_test_active)
    {
        float t = clampf(setpoint->motor_test_thrust, 0.0f, 0.5f);
        uint8_t mask = setpoint->motor_test_mask;
        if (mask == 0)
            mask = 0x0F; // 0 = chạy cả 4
        for (int i = 0; i < 4; i++)
        {
            float ti = (mask & (1u << i)) ? t : 0.0f;
            s_motor_pwm[i] = ti;
            uint32_t duty = (uint32_t)(ti * 2047.0f);
            ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)i, duty);
            ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)i);
        }
        // Cập nhật debug để telemetry phản ánh đúng
        s_debug_data.u_z = t;
        s_debug_data.u_roll = 0.0f;
        s_debug_data.u_pitch = 0.0f;
        s_debug_data.u_yaw = 0.0f;
        return; // bỏ qua toàn bộ logic bay
    }

    // === BẢO VỆ 2: INVERTED FAILSAFE (TÍNH THEO RADIAN ĐỒNG BỘ) ===
    float cos_tilt = cosf(state->roll_deg * DEG_TO_RAD) * cosf(state->pitch_deg * DEG_TO_RAD);
    if (cos_tilt < 0.0f) // Nghiêng vượt 90 độ
    {
        s_inverted_timer += dt;
        if (s_inverted_timer > 0.3f)
        {
            ESP_LOGE(TAG, "Inverted Failsafe Triggered! Tilt > 90deg. Disarming.");
            flight_control_disarm_motors();
            return;
        }
    }
    else
    {
        s_inverted_timer = 0.0f;
    }

    // === BẢO VỆ 3: RESET I-TERM KHI NẰM SÀN (TÁCH BIỆT CAO ĐỘ VÀ OPTICAL FLOW) ===
    if (setpoint->z_target <= 0.01f)
    {
        pid_reset(&pid_alt_pos);
        pid_reset(&pid_alt_vel);
    }

    // === BẢO VỆ 4: RESET PID KHI CÒN TRÊN MẶT ĐẤT ===
    // Chỉ reset vel PID + target góc (pos hold chưa hoạt động trên sàn).
    // KHÔNG reset rate PID khi armed: cần I-term tích lũy để bù gyro bias DC (~+5°/s)
    // và mô-men lệch cơ khí ngay khi spin-up (trước đây reset mỗi vòng làm bias không được bù).
    // Khi disarmed, rate PID đã được reset ở BẢO VỆ 1.
    if (state->z < GROUND_RESET_ALTITUDE_M)
    {
        pid_reset(&pid_vel_x);
        pid_reset(&pid_vel_y);
        s_filtered_target_pitch = 0.0f;
        s_filtered_target_roll = 0.0f;
    }

    // === TẦNG 1: ALTITUDE CONTROL (ĐÃ PHỤC HỒI RAMPING THỜI GIAN THỰC) ===
    if (setpoint->z_target > 0.01f)
    {
        if (s_ramped_z_target < setpoint->z_target)
        {
            s_ramped_z_target += 0.50f * dt; // Tăng 30cm/s khi cất cánh
            if (s_ramped_z_target > setpoint->z_target)
                s_ramped_z_target = setpoint->z_target;
        }
        else if (s_ramped_z_target > setpoint->z_target)
        {
            s_ramped_z_target -= 0.40f * dt; // Hạ 40cm/s khi hạ cánh
            if (s_ramped_z_target < setpoint->z_target)
                s_ramped_z_target = setpoint->z_target;
        }
    }
    else
    {
        // z_target = 0 (lệnh hạ cánh): hạ từ từ 0.40 m/s thay vì đặt ngay 0
        // → trước đây giảm đột ngột → target_thrust=0.06 → drone rơi bụp xuống đất
        if (s_ramped_z_target > 0.40f * dt)
            s_ramped_z_target -= 0.40f * dt;
        else
            s_ramped_z_target = 0.0f;
    }

    float target_thrust = 0.0f;

    if (s_ramped_z_target > 0.01f)
    {
        float z_error = s_ramped_z_target - state->z;
        float vz_target = clampf(pid_alt_pos.kp * z_error, -pid_alt_pos.out_max, pid_alt_pos.out_max);
        float thrust_offset = pid_compute(&pid_alt_vel, vz_target, state->vz, dt);
        thrust_offset = clampf(thrust_offset, -0.20f, 0.20f);

        target_thrust = HOVER_BASE_THRUST + thrust_offset;

        // Tilt compensation
        float cos_roll = cosf(state->roll_deg * DEG_TO_RAD);
        float cos_pitch = cosf(state->pitch_deg * DEG_TO_RAD);
        float tilt_comp = cos_roll * cos_pitch;
        if (tilt_comp < 0.85f)
            tilt_comp = 0.85f; // giới hạn bù tối đa 15%
        target_thrust /= tilt_comp;

        // ============ TAKEOFF BOOST: THAY ĐỔI HOÀN TOÀN ============
        // Boost NHỎ và giảm dần theo độ cao, không override clamp
        if (state->z < UNSTICK_ALTITUDE_M)
        {
            // Boost tỉ lệ nghịch với z: ở z=0 boost tối đa, ở z=8cm boost = 0
            float boost_ratio = 1.0f - (state->z / UNSTICK_ALTITUDE_M);
            float boost = 0.02f * boost_ratio; // tăng cho drone nặng hơn (vòng bảo vệ cánh) // boost nhẹ để không vọt quá vz_target (giảm nhấp nhô/hạ độ cao)
            target_thrust += boost;
        }

        // === CHỐNG HẠ ĐỘ CAO ===
        // Khi còn dưới mục tiêu, không cho ga tụt dưới hover (tránh vòng vận tốc cắt ga quá tay làm drone rơi).
        if (state->z < s_ramped_z_target)
            target_thrust = fmaxf(target_thrust, HOVER_BASE_THRUST);

        // === BÙ ĐIỆN ÁP PIN (giữ lực đẩy ổn định khi pin tụt) ===
        // Thrust ∝ V² nên PWM cần ∝ 1/V. Dùng điện áp TẢI (đã sụt) và mốc 3.4V = pin đầy có tải.
        static float s_vbat = 3.4f;
        static uint32_t s_vbat_cnt = 0;
        if (++s_vbat_cnt >= 50)
        {
            s_vbat_cnt = 0;
            float v = battery_read_voltage();
            if (v > 2.5f && v < 4.5f)
                s_vbat = v;
        }
        float vbat_scale = 3.4f / s_vbat;
        if (vbat_scale < 0.85f)
            vbat_scale = 0.85f;
        if (vbat_scale > 1.25f)
            vbat_scale = 1.25f;
        target_thrust *= vbat_scale;
        // Clamp SAU CÙNG (bao gồm cả boost)
        target_thrust = clampf(target_thrust, 0.05f, 0.85f);
    }
    else
    {
        pid_reset(&pid_alt_vel);
        target_thrust = 0.06f;
    }

    // === TẦNG 2: POS HOLD (POSITION → VELOCITY → ANGLE) ===
    float target_pitch_deg = 0.0f;
    float target_roll_deg = 0.0f;

    if (state->z >= (UNSTICK_ALTITUDE_M - 0.07f))
    {
        // Chốt vị trí tham chiếu khi mới rời mặt đất
        if (!s_pos_ref_set)
        {
            s_pos_ref_x = state->x;
            s_pos_ref_y = state->y;
            s_pos_ref_set = true;
        }
        // Vị trí → vận tốc mục tiêu (kéo drone về điểm xuất phát)
        float pos_vx = pid_compute(&pid_pos_x, s_pos_ref_x, state->x, dt);
        float pos_vy = pid_compute(&pid_pos_y, s_pos_ref_y, state->y, dt);
        // Vận tốc mục tiêu = pos hold + lệnh người dùng
        float vx_cmd = pos_vx + setpoint->vx_target;
        float vy_cmd = pos_vy + setpoint->vy_target;
        // Vận tốc → góc nghiêng
        target_pitch_deg = pid_compute(&pid_vel_x, vx_cmd, state->vx, dt);
        target_roll_deg = pid_compute(&pid_vel_y, vy_cmd, state->vy, dt);
    }
    else
    {
        pid_reset(&pid_vel_x);
        pid_reset(&pid_vel_y);
        pid_reset(&pid_pos_x);
        pid_reset(&pid_pos_y);
        s_pos_ref_set = false;
        s_filtered_target_pitch = 0.0f;
        s_filtered_target_roll = 0.0f;
    }
    s_filtered_target_pitch += 0.15f * (target_pitch_deg - s_filtered_target_pitch);
    s_filtered_target_roll += 0.15f * (target_roll_deg - s_filtered_target_roll);

    // === TẦNG 3: ATTITUDE ANGLE PID ===
    float target_rate_roll = pid_compute(&pid_angle_roll, s_filtered_target_roll, state->roll_deg, dt);
    float target_rate_pitch = pid_compute(&pid_angle_pitch, s_filtered_target_pitch, state->pitch_deg, dt);
    float target_rate_yaw = setpoint->yaw_rate_target;

    // === TẦNG 4: ATTITUDE RATE PID ===
    float roll_rate_deg = state->gyro_x * RAD_TO_DEG;
    float pitch_rate_deg = state->gyro_y * RAD_TO_DEG;
    float yaw_rate_deg = state->gyro_z * RAD_TO_DEG;

    float u_roll = pid_compute(&pid_rate_roll, target_rate_roll, roll_rate_deg, dt);
    float u_pitch = pid_compute(&pid_rate_pitch, target_rate_pitch, pitch_rate_deg, dt);
    // da chinh sua nguoc dau
    float u_yaw = pid_compute(&pid_rate_yaw, target_rate_yaw, yaw_rate_deg, dt);

    // === RELAY FEEDBACK AUTO-TUNE: TẠM THỜI COMMENT (cánh cong) ===
#if 0
    // === RELAY FEEDBACK AUTO-TUNE ===
    // Thay PID của trục đang tune bằng relay bang-bang để đo Tu, a -> tính Kp,Ki,Kd.
    uint32_t now_us = (uint32_t)esp_timer_get_time();
    if (s_autotune.active)
    {
        float gr = (s_autotune.axis == 0) ? roll_rate_deg
                                          : (s_autotune.axis == 1 ? pitch_rate_deg : yaw_rate_deg);
        float relay_out = relay_autotune_update(&s_autotune, gr, now_us);
        if (s_autotune.axis == 0)
            u_roll = relay_out;
        else if (s_autotune.axis == 1)
            u_pitch = relay_out;
        else
            u_yaw = relay_out;
    }
    // Khi đủ 5 chu kỳ: áp hệ số vừa tính vào PID của trục đó
    if (s_autotune.done && s_autotune_apply_pending)
    {
        if (s_autotune.axis == 0)
        {
            pid_rate_roll.kp = s_autotune.Kp;
            pid_rate_roll.ki = s_autotune.Ki;
            pid_rate_roll.kd = s_autotune.Kd;
        }
        else if (s_autotune.axis == 1)
        {
            pid_rate_pitch.kp = s_autotune.Kp;
            pid_rate_pitch.ki = s_autotune.Ki;
            pid_rate_pitch.kd = s_autotune.Kd;
        }
        else
        {
            pid_rate_yaw.kp = s_autotune.Kp;
            pid_rate_yaw.ki = s_autotune.Ki;
            pid_rate_yaw.kd = s_autotune.Kd;
        }
        s_autotune_apply_pending = false;
        pid_reset(&pid_rate_roll);
        pid_reset(&pid_rate_pitch);
        pid_reset(&pid_rate_yaw);
        ESP_LOGI(TAG, "AUTOTUNE axis=%d Tu=%.3fs a=%.1f Ku=%.6f -> Kp=%.6f Ki=%.6f Kd=%.6f",
                 s_autotune.axis, s_autotune.Tu, s_autotune.a, s_autotune.Ku,
                 s_autotune.Kp, s_autotune.Ki, s_autotune.Kd);
    }

#endif
    u_yaw = clampf(u_yaw, -0.40f, 0.40f);
    // Thêm ngay trước khi cộng vào target_thrust:
    u_roll = clampf(u_roll, -0.20f, 0.20f);
    u_pitch = clampf(u_pitch, -0.20f, 0.20f);

    // === GIỚI HẠN VI SAI THÍCH NGHI ===
    // - Gần cân bằng (|roll|,|pitch| < 12°) VÀ còn trên sàn: kẹp ±0.08 để 4 motor đều -> nhấc lên.
    // - Đã nghiêng lớn (>12°) hoặc trên không: cho ±0.20 để đủ mô-men hồi phục (log 110647 kẹt +71° do bị kẹp 0.08).
    // - Yaw: ±0.35 để đủ chống xoay.
    {
        float diff_limit;
        bool near_level = (fabsf(state->roll_deg) < 12.0f && fabsf(state->pitch_deg) < 12.0f);
        if (state->z < GROUND_RESET_ALTITUDE_M && near_level)
            diff_limit = 0.08f;
        else
            diff_limit = 0.20f;
        u_roll = clampf(u_roll, -diff_limit, diff_limit);
        u_pitch = clampf(u_pitch, -diff_limit, diff_limit);
        // Khi còn trên sàn: kẹp yaw nhỏ để ưu tiên nhấc lên.
        // Trước đây yaw bù mạnh làm M3 chạm 90% + desat kéo avg 53% -> không nhấc nổi (log 173641).
        // Ngưỡng 0.08m (không phải 0.03m): z đo được trên sàn là 0.03–0.04m nên
        // điều kiện z<0.03 không bao giờ bật -> yaw vẫn kẹp ±0.35, motor vẫn lệch (log 175023).
        if (state->z < 0.08f)
            u_yaw = clampf(u_yaw, -0.12f, 0.12f);
        else
            u_yaw = clampf(u_yaw, -0.35f, 0.35f);
    }

    // === BÙ MÔ-MEN LỆCH CƠ KHÍ (roll/pitch trim) ===
    // Mô-men lệch tỉ lệ với lực đẩy → scale trim theo thrust.
    // Trước đây trim cố định -0.08 làm M2 bão hòa ngay lúc idle (log 202117: u_z=6% mà M2=20%,
    // rồi spool-up M2 kẹt 85% → drone nghiêng/xoay, không nhấc nổi).
    {
        float trim_scale = target_thrust / HOVER_BASE_THRUST;
        if (trim_scale < 0.0f)
            trim_scale = 0.0f;
        if (trim_scale > 1.6f)
            trim_scale = 1.6f;
        u_roll += s_roll_trim * trim_scale;
        u_pitch += s_pitch_trim * trim_scale;
        u_yaw += s_yaw_trim * trim_scale;
    }

    // === TẦNG 5: MOTOR MIXER MATRIX ===
    // Khôi phục cấu hình 180622 (bay tốt): +u_yaw -> M2/M4 (CW) tăng, đi cặp gz_body=+gz_filt.
    float motor_targets[4];
    motor_targets[0] = target_thrust - u_pitch - u_roll - u_yaw; // M1 CCW (Front-Right)
    motor_targets[1] = target_thrust + u_pitch - u_roll + u_yaw; // M2 CW  (Rear-Right)
    motor_targets[2] = target_thrust + u_pitch + u_roll - u_yaw; // M3 CCW (Rear-Left)
    motor_targets[3] = target_thrust - u_pitch + u_roll + u_yaw; // M4 CW  (Front-Left)

    // === CHỐNG BÃO HÒA MIXER (MOTOR DESATURATION) ===
    float max_motor = motor_targets[0];
    for (int i = 1; i < 4; i++)
    {
        if (motor_targets[i] > max_motor)
            max_motor = motor_targets[i];
    }

    if (max_motor > MAX_MOTOR_PWM)
    {
        float excess = max_motor - MAX_MOTOR_PWM;
        for (int i = 0; i < 4; i++)
        {
            motor_targets[i] -= excess;
        }
    }

    // === CHỐT VÀ XUẤT XUNG PHẦN CỨNG LEDC PWM (ĐÃ PHỤC HỒI) ===
    for (int i = 0; i < 4; i++)
    {
        motor_targets[i] = clampf(motor_targets[i], MIN_MOTOR_PWM, MAX_MOTOR_PWM);

        // Limiter gia tốc PWM chống sụt áp LDO/Pin
        float max_step = MAX_PWM_SLEW_RATE * dt;
        float diff = motor_targets[i] - s_motor_pwm[i];
        diff = clampf(diff, -max_step, max_step);

        s_motor_pwm[i] += diff;
        s_current_motor_targets[i] = s_motor_pwm[i];

        uint32_t duty = (uint32_t)(s_motor_pwm[i] * 2047.0f);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)i, duty);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)i);
    }

    // Lưu dữ liệu Telemetry
    s_debug_data.u_z = target_thrust;
    s_debug_data.target_pitch_deg = target_pitch_deg;
    s_debug_data.target_roll_deg = target_roll_deg;
    s_debug_data.target_rate_roll = target_rate_roll;
    s_debug_data.target_rate_pitch = target_rate_pitch;
    s_debug_data.u_roll = u_roll;
    s_debug_data.u_pitch = u_pitch;
    s_debug_data.u_yaw = u_yaw;
}

void flight_control_get_motors(float motors[4])
{
    if (motors == NULL)
        return;
    motors[0] = s_current_motor_targets[0];
    motors[1] = s_current_motor_targets[1];
    motors[2] = s_current_motor_targets[2];
    motors[3] = s_current_motor_targets[3];
}
void flight_control_get_debug(flight_ctrl_debug_t *out_debug)
{
    if (out_debug)
        *out_debug = s_debug_data;
}
// ============================================================================
// PID TUNING ONLINE — đổi hệ số PID ngay lúc chạy qua UDP (không cần flash lại)
// param_id -> {pid, trường}: 0..40. Xem bảng in ra bởi pid_tune.py (lệnh list).
// ============================================================================
int flight_control_set_param(uint8_t id, float v)
{
    switch (id)
    {
    // ----- RATE ROLL -----
    case 0:
        pid_rate_roll.kp = v;
        break;
    case 1:
        pid_rate_roll.ki = v;
        break;
    case 2:
        pid_rate_roll.kd = v;
        break;
    case 3:
        pid_rate_roll.i_max = v;
        break;
    case 4:
        pid_rate_roll.out_max = v;
        break;
    // ----- RATE PITCH -----
    case 5:
        pid_rate_pitch.kp = v;
        break;
    case 6:
        pid_rate_pitch.ki = v;
        break;
    case 7:
        pid_rate_pitch.kd = v;
        break;
    case 8:
        pid_rate_pitch.i_max = v;
        break;
    case 9:
        pid_rate_pitch.out_max = v;
        break;
    // ----- RATE YAW -----
    case 10:
        pid_rate_yaw.kp = v;
        break;
    case 11:
        pid_rate_yaw.ki = v;
        break;
    case 12:
        pid_rate_yaw.i_max = v;
        break;
    case 13:
        pid_rate_yaw.out_max = v;
        break;
    // ----- ANGLE ROLL / PITCH -----
    case 14:
        pid_angle_roll.kp = v;
        break;
    case 15:
        pid_angle_roll.out_max = v;
        break;
    case 16:
        pid_angle_pitch.kp = v;
        break;
    case 17:
        pid_angle_pitch.out_max = v;
        break;
    // ----- POSITION X / Y -----
    case 18:
        pid_pos_x.kp = v;
        break;
    case 19:
        pid_pos_x.ki = v;
        break;
    case 20:
        pid_pos_y.kp = v;
        break;
    case 21:
        pid_pos_y.ki = v;
        break;
    // ----- VELOCITY X / Y -----
    case 22:
        pid_vel_x.kp = v;
        break;
    case 23:
        pid_vel_y.kp = v;
        break;
    // ----- ALTITUDE -----
    case 24:
        pid_alt_pos.kp = v;
        break;
    case 25:
        pid_alt_pos.out_max = v;
        break;
    case 26:
        pid_alt_vel.kp = v;
        break;
    case 27:
        pid_alt_vel.ki = v;
        break;
    case 28:
        s_roll_trim = v;
        break;
    case 29:
        s_pitch_trim = v;
        break;
    case 30:
        pid_alt_vel.kd = v;
        break;
    case 31:
        s_yaw_trim = v;
        break;
        // ---- Relay Auto-Tune commands: TẠM THỜI COMMENT ----
#if 0
    case 100:
        relay_autotune_reset(&s_autotune, 0, v);
        s_autotune_apply_pending = true;
        break;
    case 101:
        relay_autotune_reset(&s_autotune, 1, v);
        s_autotune_apply_pending = true;
        break;
    case 102:
        relay_autotune_reset(&s_autotune, 2, v);
        s_autotune_apply_pending = true;
        break;
    case 103:
        s_autotune.active = false;
        s_autotune_apply_pending = false;
        break;
#endif
    case 40:
    {
        float f, q;
        int e;
        state_estimator_get_notch(&f, &q, &e);
        state_estimator_set_notch(v, q, e);
        break;
    }
    case 41:
    {
        float f, q;
        int e;
        state_estimator_get_notch(&f, &q, &e);
        state_estimator_set_notch(f, v, e);
        break;
    }
    case 42:
    {
        float f, q;
        int e;
        state_estimator_get_notch(&f, &q, &e);
        state_estimator_set_notch(f, q, (int)v);
        break;
    }
    // ----- ACCEL WORLD BIAS (online) -----
    case 32:
    {
        float ax, ay;
        int am;
        state_estimator_get_accel_bias(&ax, &ay, &am);
        state_estimator_set_accel_bias(v, ay, 0);
        break;
    }
    case 33:
    {
        float ax, ay;
        int am;
        state_estimator_get_accel_bias(&ax, &ay, &am);
        state_estimator_set_accel_bias(ax, v, 0);
        break;
    }
    case 34:
    {
        float ax, ay;
        int am;
        state_estimator_get_accel_bias(&ax, &ay, &am);
        state_estimator_set_accel_bias(ax, ay, (int)v);
        break;
    }
    default:
        return -1;
    }
    return 0;
}

float flight_control_get_param(uint8_t id)
{
    switch (id)
    {
    case 0:
        return pid_rate_roll.kp;
    case 1:
        return pid_rate_roll.ki;
    case 2:
        return pid_rate_roll.kd;
    case 3:
        return pid_rate_roll.i_max;
    case 4:
        return pid_rate_roll.out_max;
    case 5:
        return pid_rate_pitch.kp;
    case 6:
        return pid_rate_pitch.ki;
    case 7:
        return pid_rate_pitch.kd;
    case 8:
        return pid_rate_pitch.i_max;
    case 9:
        return pid_rate_pitch.out_max;
    case 10:
        return pid_rate_yaw.kp;
    case 11:
        return pid_rate_yaw.ki;
    case 12:
        return pid_rate_yaw.i_max;
    case 13:
        return pid_rate_yaw.out_max;
    case 14:
        return pid_angle_roll.kp;
    case 15:
        return pid_angle_roll.out_max;
    case 16:
        return pid_angle_pitch.kp;
    case 17:
        return pid_angle_pitch.out_max;
    case 18:
        return pid_pos_x.kp;
    case 19:
        return pid_pos_x.ki;
    case 20:
        return pid_pos_y.kp;
    case 21:
        return pid_pos_y.ki;
    case 22:
        return pid_vel_x.kp;
    case 23:
        return pid_vel_y.kp;
    case 24:
        return pid_alt_pos.kp;
    case 25:
        return pid_alt_pos.out_max;
    case 26:
        return pid_alt_vel.kp;
    case 27:
        return pid_alt_vel.ki;
    case 28:
        return s_roll_trim;
    case 29:
        return s_pitch_trim;
    case 30:
        return pid_alt_vel.kd;
    case 31:
        return s_yaw_trim;
    case 40:
    {
        float f, q;
        int e;
        state_estimator_get_notch(&f, &q, &e);
        return f;
    }
    case 41:
    {
        float f, q;
        int e;
        state_estimator_get_notch(&f, &q, &e);
        return q;
    }
    case 42:
    {
        float f, q;
        int e;
        state_estimator_get_notch(&f, &q, &e);
        return (float)e;
    }
    case 32:
    {
        float ax, ay;
        int am;
        state_estimator_get_accel_bias(&ax, &ay, &am);
        return ax;
    }
    case 33:
    {
        float ax, ay;
        int am;
        state_estimator_get_accel_bias(&ax, &ay, &am);
        return ay;
    }
    case 34:
    {
        float ax, ay;
        int am;
        state_estimator_get_accel_bias(&ax, &ay, &am);
        return (float)am;
    }
    default:
        return 0.0f;
    }
}
