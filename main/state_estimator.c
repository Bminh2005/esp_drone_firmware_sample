#include "state_estimator.h"

#include <stdio.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "driver/i2c_master.h"
#include "esp_adc/adc_oneshot.h"
// Hardware Drivers & Filters
#include "pmw3901.h"
#include "vl53l0x.h"
#include "driver_mpu6500_basic.h"
#include "maholy.h"
#include "altitude_filter.h"
#include "flow_filter.h"
#include "flight_control.h"
static const char *TAG = "STATE_ESTIMATOR";

// --- HẰNG SỐ ĐƠN VỊ & NGƯỠNG KHỬ NHIỄU ---
#define RAD_TO_DEG (180.0f / 3.1415926535f)
#define DEG_TO_RAD (3.1415926535f / 180.0f)
#define GRAVITY_MSS 9.80665f
#define GYRO_DEADBAND_RAD (0.12f * DEG_TO_RAD)

// ============================================================
// NOTCH FILTER GYRO — lọc nhiễu động cơ / cánh quạt (gx, gy, gz)
// ============================================================
// Nhiễu rung cánh quạt tập trung ở:
//   f_rot  = RPM/60                 (mất cân bằng)
//   f_bpf  = 2 * f_rot (cánh 2 lá)  (blade-pass)
// Tần số tỉ lệ với throttle → biquad notch "động", cập nhật theo motor PWM.
#define GYRO_NOTCH_ENABLE 1
// FFT 500Hz đo được: rung yaw ~21Hz (gz), rung pitch/roll ~210Hz (gx/gy, > Nyquist 125Hz khi bay 250Hz)
#define GYRO_NOTCH_STATIC_HZ 21.0f // notch tĩnh cho gz
#define GYRO_NOTCH_Q 6.0f
#define GYRO_NOTCH_FROT_MAX_HZ 250.0f // giữ cho tương thích API cũ

typedef struct
{
    float b0, b1, b2, a1, a2;
    float x1, x2, y1, y2;
    float f0;
} gyro_notch_t;

static gyro_notch_t s_notch[3];
static float s_notch_frot_max = GYRO_NOTCH_FROT_MAX_HZ;
static float s_notch_q = GYRO_NOTCH_Q;
static bool s_notch_enabled = GYRO_NOTCH_ENABLE;

static void gyro_notch_design(gyro_notch_t *n, float f0, float fs, float q)
{
    const float w0 = 2.0f * 3.1415926535f * f0 / fs;
    const float cw = cosf(w0);
    const float alpha = sinf(w0) / (2.0f * q);
    const float a0 = 1.0f + alpha;
    n->b0 = 1.0f / a0;
    n->b1 = -2.0f * cw / a0;
    n->b2 = 1.0f / a0;
    n->a1 = -2.0f * cw / a0;
    n->a2 = (1.0f - alpha) / a0;
    n->f0 = f0;
}

static float gyro_notch_apply(gyro_notch_t *n, float x)
{
    if (n->f0 <= 0.0f)
        return x;
    const float y = n->b0 * x + n->b1 * n->x1 + n->b2 * n->x2 - n->a1 * n->y1 - n->a2 * n->y2;
    n->x2 = n->x1;
    n->x1 = x;
    n->y2 = n->y1;
    n->y1 = y;
    return y;
}

static void gyro_notch_update(float throttle, float fs)
{
    (void)throttle;
    if (!s_notch_enabled)
        return;
    // Notch TĨNH 21Hz cho gz (s_notch[2]) — mode rung yaw, không phụ thuộc throttle.
    // gx/gy: rung 210Hz đã được DLPF 41Hz khử khi bay 250Hz → không notch.
    if (s_notch[2].f0 <= 0.0f ||
        fabsf(GYRO_NOTCH_STATIC_HZ - s_notch[2].f0) > 0.05f)
        gyro_notch_design(&s_notch[2], GYRO_NOTCH_STATIC_HZ, fs, s_notch_q);
    s_notch[0].f0 = 0.0f;
    s_notch[1].f0 = 0.0f;
}

// --- BIAS ACCEL WORLD (online tunable qua pid_tune) ---
static float s_acc_bias_x = 0.0068f;
static float s_acc_bias_y = -0.0152f;
static bool s_acc_bias_auto = false; // true = low-pass tự động, false = giữ manual
static bool s_acc_bias_init = true;
static flow_debug_t s_flow_dbg = {0};

// API cho online tuning (pid_tune)
void state_estimator_set_notch(float frot_max_hz, float q, int enable)
{
    if (frot_max_hz > 0.0f)
        s_notch_frot_max = frot_max_hz;
    if (q >= 0.5f)
        s_notch_q = q;
    s_notch_enabled = (enable != 0);
    if (!s_notch_enabled)
        for (int i = 0; i < 3; i++)
            s_notch[i].f0 = 0.0f;
}

void state_estimator_get_notch(float *frot_max_hz, float *q, int *enable)
{
    if (frot_max_hz)
        *frot_max_hz = s_notch_frot_max;
    if (q)
        *q = s_notch_q;
    if (enable)
        *enable = s_notch_enabled ? 1 : 0;
}

// --- API online cho accel bias ---
void state_estimator_set_accel_bias(float ax_bias, float ay_bias, int auto_mode)
{
    if (ax_bias > -2.0f && ax_bias < 2.0f)
        s_acc_bias_x = ax_bias;
    if (ay_bias > -2.0f && ay_bias < 2.0f)
        s_acc_bias_y = ay_bias;
    s_acc_bias_auto = (auto_mode != 0);
    s_acc_bias_init = true; // đánh dấu đã có giá trị, tránh auto ghi đè ngay
}

void state_estimator_get_accel_bias(float *ax_bias, float *ay_bias, int *auto_mode)
{
    if (ax_bias)
        *ax_bias = s_acc_bias_x;
    if (ay_bias)
        *ay_bias = s_acc_bias_y;
    if (auto_mode)
        *auto_mode = s_acc_bias_auto ? 1 : 0;
}

bool state_estimator_get_flow_debug(flow_debug_t *out_dbg)
{
    if (!out_dbg)
        return false;
    *out_dbg = s_flow_dbg;
    return true;
}

// --- BIAS GIA TỐC CỐ ĐỊNH ---
#define ACCEL_BIAS_X (+0.0108f)
#define ACCEL_BIAS_Y (+0.0058f)
#define ACCEL_BIAS_Z (+0.0586f)
// static const float k_bias[3] = {227.500f, -110.000f, 919.500f};
// static const float k_scale[3] = {16351.500f, 16367.000f, 16430.500f};
static const float k_bias[3] = {227.500f / 16384.0f, -110.000f / 16384.0f, 919.500f / 16384.0f};       // {0.01388f, -0.00671f, 0.05612f}
static const float k_scale[3] = {16351.500f / 16384.0f, 16367.000f / 16384.0f, 16430.500f / 16384.0f}; // {0.99801f, 0.99896f, 1.00284f}
// --- BIAS GYRO ĐỘNG ---
static float s_gyro_bias_x = -0.0009f;
static float s_gyro_bias_y = +0.0138f;
static float s_gyro_bias_z = +0.0043f;

// --- BIẾN ĐỒNG BỘ CALIB GYRO ---
static volatile bool s_calib_requested = false;
static volatile bool s_calib_done = false;

// --- PINOUT PHẦN CỨNG ---
#define I2C_SDA_PIN GPIO_NUM_21
#define I2C_SCL_PIN GPIO_NUM_22
#define PMW3901_CS_PIN GPIO_NUM_26
#define VL53L0X_XSHUT_PIN GPIO_NUM_17

// --- BIẾN NỘI BỘ MODULE ---
static uav_state_t s_uav_state = {0};
static uav_raw_t s_raw = {0};
static SemaphoreHandle_t s_state_mutex = NULL;

static i2c_master_bus_handle_t s_i2c_bus_handle = NULL;
static i2c_master_dev_handle_t s_vl53_dev_handle = NULL;
spi_device_handle_t pmw3901_spi_handle = NULL;
static VL53L0xDev s_vl53_dev;

#define VBAT_ADC_CHANNEL ADC_CHANNEL_0 // GPIO 36
#define VBAT_DIVIDER (43.0f / 33.0f)   // Cầu phân áp 10k/33k

static adc_oneshot_unit_handle_t s_adc_handle = NULL;

void battery_adc_init(void)
{
    adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = ADC_UNIT_1,
    };
    adc_oneshot_new_unit(&init_config, &s_adc_handle);

    adc_oneshot_chan_cfg_t config = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .atten = ADC_ATTEN_DB_12,
    };
    adc_oneshot_config_channel(s_adc_handle, VBAT_ADC_CHANNEL, &config);
}

float battery_read_voltage(void)
{
    int raw = 0;
    if (s_adc_handle && adc_oneshot_read(s_adc_handle, VBAT_ADC_CHANNEL, &raw) == ESP_OK)
    {
        float v_adc = ((float)raw / 4095.0f) * 3.3f;
        return v_adc * VBAT_DIVIDER;
    }
    return 0.0f;
}
static void app_spi_init(void)
{
    spi_bus_config_t buscfg_pmw = {
        .miso_io_num = GPIO_NUM_33,
        .mosi_io_num = GPIO_NUM_32,
        .sclk_io_num = GPIO_NUM_25,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 64,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI3_HOST, &buscfg_pmw, SPI_DMA_CH_AUTO));

    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << PMW3901_CS_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&io_conf);
    gpio_set_level(PMW3901_CS_PIN, 1);

    spi_device_interface_config_t devcfg_pmw = {
        .clock_speed_hz = 2 * 1000 * 1000,
        .mode = 3,
        .spics_io_num = -1,
        .queue_size = 7,
    };

    ESP_ERROR_CHECK(spi_bus_add_device(SPI3_HOST, &devcfg_pmw, &pmw3901_spi_handle));
}

static void init_i2c_bus(void)
{
    i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = I2C_SDA_PIN,
        .scl_io_num = I2C_SCL_PIN,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &s_i2c_bus_handle));

    i2c_device_config_t vl53_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = VL53L0X_DEFAULT_ADDRESS,
        .scl_speed_hz = 400000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(s_i2c_bus_handle, &vl53_cfg, &s_vl53_dev_handle));
}

static void vl53l0x_hard_reset(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << VL53L0X_XSHUT_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_conf);
    gpio_set_direction(VL53L0X_XSHUT_PIN, GPIO_MODE_OUTPUT);
    gpio_set_level(VL53L0X_XSHUT_PIN, 0);
    vTaskDelay(pdMS_TO_TICKS(2));
    gpio_set_level(VL53L0X_XSHUT_PIN, 1);
    vTaskDelay(pdMS_TO_TICKS(2));
}

// --- TASK ĐỌC IMU (CORE 1 - NÂNG LÊN 250Hz / MAHONY AHRS + EKF PREDICT) ---
static void mpu6500_read_task(void *pvParameters)
{
    float accel[3], gyro[3];
    uint8_t res = mpu6500_basic_init(MPU6500_INTERFACE_SPI, MPU6500_ADDRESS_AD0_LOW);
    if (res != 0)
    {
        ESP_LOGE(TAG, "MPU6500 SPI init failed!");
        vTaskDelete(NULL);
        return;
    }

    mahony_init();
    TickType_t xLastWakeTime = xTaskGetTickCount();
    int64_t last_time = esp_timer_get_time();

    float accum_gx = 0.0f, accum_gy = 0.0f, accum_gz = 0.0f;
    float accum_gx2 = 0.0f, accum_gy2 = 0.0f, accum_gz2 = 0.0f;
    int calib_count = 0;

    // Biến tích lũy gia tốc để hạ tần số EKF xuống 50Hz (nhẹ CPU)
    static uint8_t ekf_divider = 0;
    static float az_accum = 0.0f, ax_accum = 0.0f, ay_accum = 0.0f;

    while (1)
    {
        if (mpu6500_basic_read(accel, gyro) == 0)
        {
            int64_t now = esp_timer_get_time();
            float dt = (float)(now - last_time) / 1000000.0f;
            last_time = now;
            if (dt <= 0.0f || dt > 0.05f)
                dt = 0.004f; // 250Hz

            // CALIB GYRO ĐỘNG (250 MẪU ~ 1.0 GIÂY) + KIỂM TRA PHƯƠNG SAI
            if (s_calib_requested)
            {
                float gx_s = gyro[0] * DEG_TO_RAD;
                float gy_s = gyro[1] * DEG_TO_RAD;
                float gz_s = gyro[2] * DEG_TO_RAD;
                accum_gx += gx_s;
                accum_gy += gy_s;
                accum_gz += gz_s;
                accum_gx2 += gx_s * gx_s;
                accum_gy2 += gy_s * gy_s;
                accum_gz2 += gz_s * gz_s;
                calib_count++;

                if (calib_count >= 250)
                {
                    float mx = accum_gx / (float)calib_count;
                    float my = accum_gy / (float)calib_count;
                    float mz = accum_gz / (float)calib_count;
                    float varx = accum_gx2 / (float)calib_count - mx * mx;
                    float vary = accum_gy2 / (float)calib_count - my * my;
                    float varz = accum_gz2 / (float)calib_count - mz * mz;

                    // Ngưỡng phương sai (~0.1 rad/s = 5.7°/s). Vượt ngưỡng => drone đang
                    // rung/chuyển động => TỪ CHỐI, không lấy bias sai (giống ESP-Drone).
                    const float VAR_TH = 0.01f;
                    if (varx < VAR_TH && vary < VAR_TH && varz < VAR_TH)
                    {
                        s_gyro_bias_x = mx;
                        s_gyro_bias_y = my;
                        s_gyro_bias_z = mz;

                        mahony_init();
                        altitude_filter_init(0.0f);
                        flow_filter_init();

                        if (xSemaphoreTake(s_state_mutex, pdMS_TO_TICKS(10)) == pdTRUE)
                        {
                            bool init_flag = s_uav_state.is_initialized;
                            memset(&s_uav_state, 0, sizeof(uav_state_t));
                            s_uav_state.is_initialized = init_flag;
                            xSemaphoreGive(s_state_mutex);
                        }

                        s_calib_requested = false;
                        s_calib_done = true;
                    }
                    else
                    {
                        ESP_LOGW(TAG, "Calib REJECTED - drone dang rung/chuyen dong (var %.4f/%.4f/%.4f). Giu yen!",
                                 varx, vary, varz);
                    }

                    // Dù chấp nhận hay từ chối đều reset bộ tích lũy để đo lại
                    accum_gx = accum_gy = accum_gz = 0.0f;
                    accum_gx2 = accum_gy2 = accum_gz2 = 0.0f;
                    calib_count = 0;
                }

                vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(IMU_LOOP_PERIOD_MS));
                continue;
            }

            // BÙ BIAS THÔ VÀ REMAP SANG BODY FRAME
            // float ax_imu_cal = accel[0] - ACCEL_BIAS_X;
            // float ay_imu_cal = accel[1] - ACCEL_BIAS_Y;
            // float az_imu_cal = accel[2] - ACCEL_BIAS_Z;

            // float gx_raw = (gyro[0] * DEG_TO_RAD) - s_gyro_bias_x;
            // float gy_raw = (gyro[1] * DEG_TO_RAD) - s_gyro_bias_y;
            // float gz_raw = (gyro[2] * DEG_TO_RAD) - s_gyro_bias_z;

            // float ax_body = ay_imu_cal;
            // float ay_body = -ax_imu_cal;
            // float az_body = az_imu_cal;

            // float gx_body = gy_raw;
            // float gy_body = -gx_raw;
            // float gz_body = -gz_raw;
            // ============ ACCEL LPF MỚI ============
            // alpha=0.30 @ 250Hz → fc ≈ 14Hz, chặn rung động motor
            static float ax_lpf = 0.0f, ay_lpf = 0.0f, az_lpf = 0.0f;
            static bool acc_lpf_init = false;
            const float ACC_LPF_ALPHA = 0.30f;

            if (!acc_lpf_init)
            {
                ax_lpf = accel[0];
                ay_lpf = accel[1];
                az_lpf = accel[2];
                acc_lpf_init = true;
            }
            else
            {
                ax_lpf += ACC_LPF_ALPHA * (accel[0] - ax_lpf);
                ay_lpf += ACC_LPF_ALPHA * (accel[1] - ay_lpf);
                az_lpf += ACC_LPF_ALPHA * (accel[2] - az_lpf);
                // printf("LPF: %.3fg, %.3fg, %.3fg\n", ax_lpf, ay_lpf, az_lpf);
            }
            // // Sau đó dùng ax_lpf/ay_lpf/az_lpf thay accel[] khi tính bias:
            // float ax_imu_cal = ax_lpf - ACCEL_BIAS_X;
            // float ay_imu_cal = ay_lpf - ACCEL_BIAS_Y;
            // float az_imu_cal = az_lpf - ACCEL_BIAS_Z;
            float ax_imu_cal = (ax_lpf - k_bias[0]) / k_scale[0];
            float ay_imu_cal = (ay_lpf - k_bias[1]) / k_scale[1];
            float az_imu_cal = (az_lpf - k_bias[2]) / k_scale[2];
            // ESP_LOGI("ACCEL:", "%.2f g, %.2f g, %.2f g", ax_imu_cal, ay_imu_cal, az_imu_cal);
            float gx_raw = (gyro[0] * DEG_TO_RAD) - s_gyro_bias_x;
            float gy_raw = (gyro[1] * DEG_TO_RAD) - s_gyro_bias_y;
            float gz_raw = (gyro[2] * DEG_TO_RAD) - s_gyro_bias_z;

            // Lưu mẫu RAW cho log FFT (port 8891) - TRƯỚC LPF/notch
            {
                float mot[4];
                flight_control_get_motors(mot);
                if (xSemaphoreTake(s_state_mutex, pdMS_TO_TICKS(2)) == pdTRUE)
                {
                    s_raw.t_us = (uint32_t)now;
                    s_raw.gx = gyro[0];
                    s_raw.gy = gyro[1];
                    s_raw.gz = gyro[2];
                    s_raw.ax = accel[0];
                    s_raw.ay = accel[1];
                    s_raw.az = accel[2];
                    s_raw.m[0] = mot[0];
                    s_raw.m[1] = mot[1];
                    s_raw.m[2] = mot[2];
                    s_raw.m[3] = mot[3];
                    xSemaphoreGive(s_state_mutex);
                }
            }
#if IMU_MEASURE_MODE
            // Đo nhiễu: chỉ đọc IMU + lưu raw, bỏ Mahony/EKF/state → giữ được 1kHz
            vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(IMU_LOOP_PERIOD_MS));
            continue;
#endif
            static float gx_filt = 0.0f, gy_filt = 0.0f, gz_filt = 0.0f;
            // alpha=0.55 @ 250Hz → fc ≈ 35Hz (đủ chặn nhiễu, không trễ pha)
            // Từ 0.6f giảm xuống 0.4f
            gx_filt += 0.4f * (gx_raw - gx_filt);
            gy_filt += 0.4f * (gy_raw - gy_filt);
            gz_filt += 0.4f * (gz_raw - gz_filt);

            // ===== LỌC NOTCH NHIỄU CÁNH QUẠT / ĐỘNG CƠ =====
            {
                float mot[4];
                flight_control_get_motors(mot);
                float thr = (mot[0] + mot[1] + mot[2] + mot[3]) * 0.25f;
                gyro_notch_update(thr, 1.0f / dt);
                gx_filt = gyro_notch_apply(&s_notch[0], gx_filt);
                gy_filt = gyro_notch_apply(&s_notch[1], gy_filt);
                gz_filt = gyro_notch_apply(&s_notch[2], gz_filt);
            }
            // --- Chuyển sang hệ Body FRD (X: Tiến, Y: Phải, Z: Xuống) ---

            // Gia tốc:
            // --- Chuyển sang hệ Body FRD chuẩn (X: Tiến, Y: Phải, Z: Phản lực trọng lực +1g) ---

            // 1. Gia tốc:
            float ax_body = ay_imu_cal;  // Chúi đầu (ay_imu < 0)  => ax_body < 0 => Mahony tính Pitch = -ax_body > 0 (+)
            float ay_body = -ax_imu_cal; // Nghiêng phải (ax_imu < 0) => ay_body > 0 => Mahony tính Roll = +ay_body > 0 (+)
            float az_body = az_imu_cal;  // Nằm phẳng trên bàn    => az_body = +1.0g

            // 2. Vận tốc góc Gyro (Cùng ma trận xoay với Gia tốc):
            // Tốc độ thay đổi Quaternion: d(q2)/dt ≈ 0.5 * gy_body => gy_body cùng dấu với d(Pitch)/dt
            float gx_body = gy_filt;  // Roll Rate  (Nghiêng sang Phải => gx_body > 0)
            float gy_body = -gx_filt; // Pitch Rate (Chúi đầu xuống    => gy_body > 0)
            // KHÔI PHỤC cấu hình đã bay tốt (log 180622): gz_body=+gz_filt đi cặp với mixer M2/M4.
            // Cặp gz_body=-gz + mixer M1/M3 gây hồi tiếp dương (log 105716: gz -281°/s).
            float gz_body = gz_filt; // Yaw Rate
            // ESP_LOGI("ACC", "(%.2f, %.2f, %.2f)", gx_body, gy_body, gz_body);

            float gx_mahony = (fabsf(gx_body) < GYRO_DEADBAND_RAD) ? 0.0f : gx_body;
            float gy_mahony = (fabsf(gy_body) < GYRO_DEADBAND_RAD) ? 0.0f : gy_body;
            float gz_mahony = (fabsf(gz_body) < GYRO_DEADBAND_RAD) ? 0.0f : gz_body;
            // 1. MAHONY AHRS UPDATE (CHẠY ĐỦ 250Hz ĐỂ ĐỦ GÓC NGHIÊNG MỚI NHẤT CHO PID)
            ahrs_state_t temp_ahrs;

            float motor_targets[4];
            flight_control_get_motors(motor_targets);
            float motor_total = motor_targets[0] + motor_targets[1] + motor_targets[2] + motor_targets[3];

            // Motor tổng < 0.4 (~10% mỗi motor) → coi như chưa bay → tin accel 100%
            // Motor tổng > 2.0 (~50% mỗi motor) → đang hover/bay → chỉ tin accel 30%
            // Ở giữa → nội suy tuyến tính
            float accel_trust;
            if (motor_total < 0.4f)
            {
                accel_trust = 1.0f;
            }
            else if (motor_total > 2.0f)
            {
                accel_trust = 0.3f;
            }
            else
            {
                accel_trust = 1.0f - (motor_total - 0.4f) * (0.7f / 1.6f);
            }
            mahony_set_accel_weight(accel_trust);
            mahony_ahrs_update_6dof(gx_mahony, gy_mahony, gz_mahony,
                                    ax_body, ay_body, az_body,
                                    dt, &temp_ahrs);

            // ACCELERATION TO WORLD FRAME
            float sin_r = sinf(temp_ahrs.roll), cos_r = cosf(temp_ahrs.roll);
            float sin_p = sinf(temp_ahrs.pitch), cos_p = cosf(temp_ahrs.pitch);
            float sin_y = sinf(temp_ahrs.yaw), cos_y = cosf(temp_ahrs.yaw);

            float az_world = temp_ahrs.az_world;
            float ax_w_g = ax_body * cos_p * cos_y +
                           ay_body * (sin_r * sin_p * cos_y - cos_r * sin_y) +
                           az_body * (cos_r * sin_p * cos_y + sin_r * sin_y);

            float ay_w_g = ax_body * cos_p * sin_y +
                           ay_body * (sin_r * sin_p * sin_y + cos_r * cos_y) +
                           az_body * (cos_r * sin_p * sin_y - sin_r * cos_y);

            float ax_world_raw = ax_w_g * GRAVITY_MSS;
            float ay_world_raw = -ay_w_g * GRAVITY_MSS; // FIX: đảo dấu Y (nghiêng phải -> ay_world phải dương)
            float ax_world = ax_world_raw;
            float ay_world = ay_world_raw;

            if (fabsf(ax_world) < 0.15f)
                ax_world = 0.0f;
            if (fabsf(ay_world) < 0.15f)
                ay_world = 0.0f;
            // --- ACCEL BIAS ESTIMATOR (runtime) ---
            // Bias MPU6500/thái độ (~0.12 m/s²) bị flow EKF tích phân thành vận tốc ả
            // -> pos_hold tưởng drone đang trôi. Khi hover gia tốc ngang trung bình ~0
            // nên low-pass chậm của accel world bắt được bias; trừ đi và vẫn giữ accel
            // để phản ứng nhanh (kết hợp flow để chính xác).
            // s_acc_bias_x/y là biến file-scope (online tunable).
            // auto = false → giữ nguyên giá trị manual do người dùng set.
            float est_z_bias = altitude_filter_get_z();
            if (est_z_bias > 0.05f && s_acc_bias_auto)
            {
                // FIX 1: KHÔNG lấy accel tức thời lúc cất cánh làm giá trị khởi tạo.
                // Lúc lift-off accel ngang large (~-0.8 m/s²) → bias bị chốt sai,
                // EKF cộng accel giả → vx trôi. Bắt đầu từ 0 và để low-pass hội tụ.
                if (!s_acc_bias_init)
                {
                    s_acc_bias_x = 0.0f;
                    s_acc_bias_y = 0.0f;
                    s_acc_bias_init = true;
                }

                // FIX 2: chỉ cập nhật khi gần hover (vz nhỏ, ít xoay yaw)
                float est_vz_now = altitude_filter_get_vz();
                if (fabsf(est_vz_now) < 0.05f && fabsf(gz_body) < 0.10f)
                {
                    float bk = dt / 5.0f; // tau 5s
                    if (bk > 1.0f)
                        bk = 1.0f;
                    s_acc_bias_x += (ax_world_raw - s_acc_bias_x) * bk;
                    s_acc_bias_y += (ay_world_raw - s_acc_bias_y) * bk;

                    // FIX 3: clamp ±0.5 m/s²
                    if (s_acc_bias_x > 0.5f)
                        s_acc_bias_x = 0.5f;
                    if (s_acc_bias_x < -0.5f)
                        s_acc_bias_x = -0.5f;
                    if (s_acc_bias_y > 0.5f)
                        s_acc_bias_y = 0.5f;
                    if (s_acc_bias_y < -0.5f)
                        s_acc_bias_y = -0.5f;
                }
            }

            // 2. TÍCH LŨY GIA TỐC VÀ DOWNSAMPLE EKF PREDICT XUỐNG 50Hz (5 VÒNG LẶP = 20ms)
            az_accum += az_world;
            ax_accum += ax_world;
            ay_accum += ay_world;

            if (++ekf_divider >= 5)
            {
                float dt_ekf = dt * 5.0f; // dt 20ms
                // Bỏ input accel az (bị nhiễu/bias khi nghiêng -> làm vz lệch).
                // vz chỉ ước lượng từ ToF (mô hình vận tốc không đổi) — bớt lệch hệ thống.
                altitude_filter_predict(0.0f, dt_ekf);
                // Dung lai accel da tru bias (bias estimator o tren) de EKF phan ung nhanh,
                // flow van la nguon do chinh xac (R thap khi squal cao).
                flow_filter_predict(ax_world_raw - s_acc_bias_x, ay_world_raw - s_acc_bias_y, dt_ekf);

                az_accum = 0.0f;
                ax_accum = 0.0f;
                ay_accum = 0.0f;
                ekf_divider = 0;
            }

            // GHI DỮ LIỆU ĐÃ CẬP NHẬT
            if (xSemaphoreTake(s_state_mutex, pdMS_TO_TICKS(2)) == pdTRUE)
            {
                s_uav_state.roll = temp_ahrs.roll;
                s_uav_state.pitch = temp_ahrs.pitch;
                s_uav_state.yaw = temp_ahrs.yaw;

                s_uav_state.roll_deg = temp_ahrs.roll * RAD_TO_DEG;
                s_uav_state.pitch_deg = temp_ahrs.pitch * RAD_TO_DEG;
                s_uav_state.yaw_deg = temp_ahrs.yaw * RAD_TO_DEG;

                s_uav_state.gyro_x = gx_body;
                s_uav_state.gyro_y = gy_body;
                s_uav_state.gyro_z = gz_body;
                s_uav_state.ax_world = ax_world_raw;
                s_uav_state.ay_world = ay_world_raw;
                xSemaphoreGive(s_state_mutex);
            }
        }
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(IMU_LOOP_PERIOD_MS)); // 250Hz (4ms)
    }
}
// --- TASK MONITOR SENSOR (CORE 0 - 20Hz / OPTICAL FLOW + TOF + EKF UPDATE) ---
static void sensor_monitor_task(void *pvParameters)
{
    motionBurst_t pmw_motion = {0};
    uint16_t distance_mm = 0;

    flow_filter_init();
    vl53l0xStartContinuous(&s_vl53_dev, 0);

    TickType_t xLastWakeTime = xTaskGetTickCount();
    int64_t last_time = esp_timer_get_time();

    while (1)
    {
        int64_t now = esp_timer_get_time();
        float dt_monitor = (float)(now - last_time) / 1000000.0f;
        last_time = now;

        if (dt_monitor <= 0.001f || dt_monitor > 0.2f)
        {
            dt_monitor = 0.05f;
        }

        pmw3901ReadMotion(PMW3901_CS_PIN, &pmw_motion);
        distance_mm = vl53l0xReadRangeContinuousMillimeters(&s_vl53_dev);

        float current_roll = 0.0f, current_pitch = 0.0f, current_yaw = 0.0f;
        float current_gx = 0.0f, current_gy = 0.0f;
        float raw_vx_flow = 0.0f, raw_vy_flow = 0.0f; // diagnostic (pre-EKF flow)
        bool state_valid = false;

        // BỔ SUNG: Đọc thêm current_yaw (đơn vị: Radian)
        if (xSemaphoreTake(s_state_mutex, pdMS_TO_TICKS(5)) == pdTRUE)
        {
            current_roll = s_uav_state.roll;
            current_pitch = s_uav_state.pitch;
            current_yaw = s_uav_state.yaw;   // Radian
            current_gx = s_uav_state.gyro_x; // Radian/s
            current_gy = s_uav_state.gyro_y; // Radian/s
            state_valid = true;
            xSemaphoreGive(s_state_mutex);
        }

        // --- 1. LỌC CAO ĐỘ TOF VÀ BÙ GÓC NGHIÊNG ---
        if (distance_mm > 20 && distance_mm < 2000)
        {
            float z_raw_m = (float)distance_mm / 1000.0f;
            float cos_r = cosf(current_roll);
            float cos_p = cosf(current_pitch);

            if (cos_r < 0.707f)
                cos_r = 0.707f;
            if (cos_p < 0.707f)
                cos_p = 0.707f;

            float z_meas = z_raw_m * cos_r * cos_p;
            altitude_filter_update(z_meas);
        }

        float est_z = altitude_filter_get_z();
        float est_vz = altitude_filter_get_vz();
        float z_for_flow = (est_z < 0.05f) ? 0.05f : est_z;

        // --- DEBUG PMW3901 ---
        s_flow_dbg.dx = pmw_motion.deltaX;
        s_flow_dbg.dy = pmw_motion.deltaY;
        s_flow_dbg.motion = pmw_motion.motionOccured ? 1 : 0;
        s_flow_dbg.squal = pmw_motion.squal;
        s_flow_dbg.dt_mon = dt_monitor;
        s_flow_dbg.z_flow = z_for_flow;

        // --- 2. PHƯƠNG ÁN A: TÍNH VẬN TỐC BODY -> XOAY SANG WORLD FRAME ---
        if (state_valid)
        {
            float vx_flow = 0.0f; // Body Frame
            float vy_flow = 0.0f; // Body Frame

            if (pmw_motion.motionOccured && pmw_motion.squal >= 15)
            {
                if (abs(pmw_motion.deltaX) < 300 && abs(pmw_motion.deltaY) < 300)
                {
                    float flow_rad_x = ((float)pmw_motion.deltaX * 0.0024f) / dt_monitor;
                    float flow_rad_y = ((float)pmw_motion.deltaY * 0.0024f) / dt_monitor;

                    // De-rotation: Bù tốc độ góc Gyro ở Body Frame
                    float flow_trans_x = flow_rad_x + current_gy;
                    float flow_trans_y = flow_rad_y + current_gx;

                    vx_flow = flow_trans_x * z_for_flow;
                    vy_flow = flow_trans_y * z_for_flow;
                }
                else
                {
                    s_flow_dbg.skip++;
                }
            }
            else
            {
                s_flow_dbg.skip++;
            }

            raw_vx_flow = vx_flow;
            raw_vy_flow = vy_flow;

            // CHÈN PHƯƠNG ÁN A Ở ĐÂY: Xoay vận tốc từ Body Frame sang World Frame theo Yaw
            float cos_y = cosf(current_yaw);
            float sin_y = sinf(current_yaw);

            float vx_world_meas = vx_flow * cos_y - vy_flow * sin_y;
            float vy_world_meas = vx_flow * sin_y + vy_flow * cos_y;

            // BẮT BUỘC: Truyền vận tốc đã ở World Frame vào EKF Update
            if (pmw_motion.squal >= 15)
            {
                flow_filter_update(vx_world_meas, vy_world_meas, pmw_motion.squal);
                s_flow_dbg.upd++;
            }
        }

        if (est_z < 0.07f)
        {
            flow_filter_zero_velocity();
        }

        pos2d_estimate_t pos2d = {0};
        flow_filter_get_estimate(&pos2d);

        // --- 3. CẬP NHẬT TELEMETRY STATE (Tọa độ X, Y, Vx, Vy lúc này là World Frame) ---
        if (xSemaphoreTake(s_state_mutex, pdMS_TO_TICKS(5)) == pdTRUE)
        {
            s_uav_state.z = est_z;
            s_uav_state.vz = est_vz;
            s_uav_state.dist_mm = distance_mm;

            s_uav_state.x = pos2d.x;   // Pos X World (m)
            s_uav_state.y = pos2d.y;   // Pos Y World (m)
            s_uav_state.vx = pos2d.vx; // Vel X World (m/s)
            s_uav_state.vy = pos2d.vy; // Vel Y World (m/s)
            s_uav_state.flow_raw_vx = raw_vx_flow;
            s_uav_state.flow_raw_vy = raw_vy_flow;
            s_uav_state.squal = pmw_motion.squal;
            xSemaphoreGive(s_state_mutex);
            ESP_LOGI("CORR", "X = %.2f, Y = %.2f, Z = %.2f", est_z, pos2d.x, pos2d.y);
        }

        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(50));
    }
}
// --- PUBLIC APIs ---

esp_err_t state_estimator_init(void)
{
    battery_adc_init();
    ESP_LOGI(TAG, "Initializing State Estimator Module...");

    s_state_mutex = xSemaphoreCreateMutex();
    if (s_state_mutex == NULL)
    {
        ESP_LOGE(TAG, "Failed to create State Mutex!");
        return ESP_FAIL;
    }

    altitude_filter_init(0.0f);
    app_spi_init();
    vTaskDelay(pdMS_TO_TICKS(50));

    if (!pmw3901Init(PMW3901_CS_PIN))
    {
        ESP_LOGE(TAG, "PMW3901 Init FAIL!");
        return ESP_FAIL;
    }

    vl53l0x_hard_reset();
    init_i2c_bus();
    if (!vl53l0xInit(&s_vl53_dev, s_vl53_dev_handle, true))
    {
        ESP_LOGE(TAG, "VL53L0X Init FAIL!");
        return ESP_FAIL;
    }

    // Pinned IMU Task -> CORE 1 (Priority 6), Flow Task -> CORE 0 (Priority 5)
    xTaskCreatePinnedToCore(mpu6500_read_task, "imu_task", 4096, NULL, 6, NULL, 1);
    xTaskCreatePinnedToCore(sensor_monitor_task, "flow_task", 4096, NULL, 5, NULL, 0);

    s_uav_state.is_initialized = true;
    ESP_LOGI(TAG, "State Estimator Module Ready!");

    state_estimator_calibrate_gyro();

    return ESP_OK;
}

esp_err_t state_estimator_calibrate_gyro(void)
{
    ESP_LOGI(TAG, "Requesting Dynamic Gyro Calibration... Keep UAV stationary!");
    s_calib_done = false;
    s_calib_requested = true;

    int timeout_ms = 2000;
    while (!s_calib_done && timeout_ms > 0)
    {
        vTaskDelay(pdMS_TO_TICKS(20));
        timeout_ms -= 20;
    }

    if (!s_calib_done)
    {
        ESP_LOGE(TAG, "Gyro Calibration Timeout!");
        s_calib_requested = false;
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Gyro Calibration OK! Bias (rad/s) -> X:%.5f, Y:%.5f, Z:%.5f",
             s_gyro_bias_x, s_gyro_bias_y, s_gyro_bias_z);
    return ESP_OK;
}

bool state_estimator_get_state(uav_state_t *out_state)
{
    if (out_state == NULL || !s_uav_state.is_initialized)
        return false;

    if (xSemaphoreTake(s_state_mutex, pdMS_TO_TICKS(2)) == pdTRUE)
    {
        *out_state = s_uav_state;
        xSemaphoreGive(s_state_mutex);
        return true;
    }
    return false;
}

bool state_estimator_get_raw(uav_raw_t *out_raw)
{
    if (out_raw == NULL)
        return false;

    if (xSemaphoreTake(s_state_mutex, pdMS_TO_TICKS(2)) == pdTRUE)
    {
        *out_raw = s_raw;
        xSemaphoreGive(s_state_mutex);
        return true;
    }
    return false;
}

void state_estimator_stream_telemetry(const uav_state_t *state)
{
    if (state == NULL)
        return;
    // printf("/*%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%d*/\n",
    //        state->roll_deg, state->pitch_deg, state->yaw_deg,
    //        state->x, state->y, state->z,
    //        state->vx, state->vy, state->vz,
    //        state->squal);
}