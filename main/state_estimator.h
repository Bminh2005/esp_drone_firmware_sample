#ifndef STATE_ESTIMATOR_H
#define STATE_ESTIMATOR_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

// ===== CHẾ ĐỘ ĐO NHIỄU =====
// 1 = ĐO: DLPF 184Hz, task IMU/raw 1kHz (chỉ để đo FFT)
// 0 = BAY: DLPF 41Hz, task 250Hz (bình thường)
#define IMU_MEASURE_MODE 0
#if IMU_MEASURE_MODE
#define IMU_LOOP_PERIOD_MS 2   // 500Hz: đủ cho notch, không trùng timestamp
#else
#define IMU_LOOP_PERIOD_MS 4   // 250Hz khi bay
#endif

// Struct trạng thái ước lượng từ IMU + Sensors
typedef struct
{
    float roll;       // rad
    float pitch;      // rad
    float yaw;        // rad
    float roll_deg;   // deg
    float pitch_deg;  // deg
    float yaw_deg;    // deg
    float gyro_x;     // rad/s (Trục X Body)
    float gyro_y;     // rad/s (Trục Y Body)
    float gyro_z;     // rad/s (Trục Z Body)
    float x;          // m (Position X)
    float y;          // m (Position Y)
    float z;          // m (Altitude ToF)
    float vx;         // m/s (Velocity X)
    float vy;         // m/s (Velocity Y)
    float vz;         // m/s (Velocity Z)
    float ax_world;   // m/s² (World accel X) - diagnostic
    float ay_world;   // m/s² (World accel Y) - diagnostic
    float flow_raw_vx;// m/s (Raw flow velocity X, pre-EKF) - diagnostic
    float flow_raw_vy;// m/s (Raw flow velocity Y, pre-EKF) - diagnostic
    uint16_t dist_mm; // Khoảng cách thô ToF (mm)
    uint8_t squal;    // Chất lượng ảnh Optical Flow
    bool is_initialized;
} uav_state_t;

// Mẫu raw cho log FFT nhiễu motor/cánh quạt (UDP 8891, 250Hz)
typedef struct
{
    uint32_t t_us;      // thời gian (µs)
    float gx, gy, gz;   // gyro raw (°/s) trước LPF/notch
    float ax, ay, az;   // accel raw (g)
    float m[4];         // motor PWM 0..1
} uav_raw_t;

// Debug PMW3901 (truy lỗi flow ở độ cao thấp) - không đổi uav_state_t để giữ tương thích stream 8890
typedef struct
{
    int16_t dx;          // deltaX thô
    int16_t dy;          // deltaY thô
    uint8_t motion;      // motionOccured (0/1)
    uint8_t squal;
    float dt_mon;        // dt_monitor thực (s)
    float z_flow;        // z dùng cho flow (m)
    uint32_t upd;        // số lần gọi flow_filter_update
    uint32_t skip;       // số lần bỏ qua (motionOccured=0 hoặc squal<15 hoặc |delta|>=300)
} flow_debug_t;

// Struct lệnh điều khiển nhận từ UDP
typedef struct
{
    float roll_target;       // deg (-30 đến +30)
    float pitch_target;      // deg (-30 đến +30)
    float yaw_rate_target;   // deg/s
    float z_target;          // m
    float vx_target;         // m/s
    float vy_target;         // m/s
    float base_thrust;       // 0.0f -> 1.0f (PWM ratio)
    bool armed;              // Trạng thái cho phép chạy motor
    uint32_t last_packet_ms; // Timestamp gói tin UDP cuối cùng
    float motor_test_thrust; // [MỚI] 0..1 - test motor không bay
    bool motor_test_active;  // [MỚI] true = override mọi thứ
    uint8_t motor_test_mask; // [MỚI] bit0..3 = M1..M4 (0 = tất cả)
} drone_setpoint_t;

// Public APIs
esp_err_t state_estimator_init(void);
void battery_adc_init(void);
float battery_read_voltage(void);
esp_err_t state_estimator_calibrate_gyro(void);
bool state_estimator_get_state(uav_state_t *out_state);
bool state_estimator_get_raw(uav_raw_t *out_raw);
void state_estimator_set_notch(float frot_max_hz, float q, int enable);
void state_estimator_get_notch(float *frot_max_hz, float *q, int *enable);
void state_estimator_set_accel_bias(float ax_bias, float ay_bias, int auto_mode);
void state_estimator_get_accel_bias(float *ax_bias, float *ay_bias, int *auto_mode);
bool state_estimator_get_flow_debug(flow_debug_t *out_dbg);
void state_estimator_stream_telemetry(const uav_state_t *state);

#endif // STATE_ESTIMATOR_H