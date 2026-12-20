#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "nvs_flash.h"
#include "lwip/sockets.h"
#include "lwip/netdb.h"

#include "state_estimator.h"
#include "flight_control.h"

static const char *TAG = "MAIN_SYSTEM";

// === LED TRẠNG THÁI (đèn xanh trên board ESP32) ===
// Nếu board của bạn có LED xanh ở GPIO khác, đổi số này.
#define STATUS_LED_GPIO GPIO_NUM_2

static void status_led_init(void)
{
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << STATUS_LED_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
    gpio_set_level(STATUS_LED_GPIO, 0);
}

// Nháy LED 2 phát rồi reset ESP32 (được gọi từ task UDP)
static void system_reset_with_led(void)
{
    // Dừng motor trước khi reset để an toàn
    flight_control_disarm_motors();

    for (int i = 0; i < 2; i++)
    {
        gpio_set_level(STATUS_LED_GPIO, 1);
        vTaskDelay(pdMS_TO_TICKS(150));
        gpio_set_level(STATUS_LED_GPIO, 0);
        vTaskDelay(pdMS_TO_TICKS(150));
    }
    vTaskDelay(pdMS_TO_TICKS(100));
    ESP_LOGW(TAG, "Rebooting ESP32 now...");
    esp_restart();
}

// === BIẾN TRẠNG THÁI TOÀN CỤC ===
static uav_state_t s_uav_state = {0};
static drone_setpoint_t s_drone_setpoint = {
    .vx_target = 0.0f,
    .vy_target = 0.0f,
    .yaw_rate_target = 0.0f,
    .z_target = 0.0f,
    .armed = false,
    .last_packet_ms = 0};

// === BIẾN ĐỊA CHỈ MÁY TÍNH NHẬN TELEMETRY UDP ===
static struct sockaddr_in s_client_telemetry_addr = {
    .sin_family = AF_INET,
    .sin_port = htons(8889),
    .sin_addr.s_addr = 0 // Tự động cập nhật khi nhận gói điều khiển
};
static volatile bool s_client_connected = false;

// === KHỞI TẠO WI-FI STATION (KẾT NỐI ROUTER TRUNG GIAN, IP TĨNH 192.168.0.2) ===
// >>> SỬA 2 dòng dưới cho đúng WiFi router của bạn <<<
// #define WIFI_STA_SSID "TP-Link_318A" // Tên WiFi router trung gian
// #define WIFI_STA_PASS "18596229"     // Mật khẩu WiFi router trung gian
// #define WIFI_STA_SSID "TP-LINK_E2EA8A" // Tên WiFi router trung gian
// #define WIFI_STA_PASS "12345678"       // Mật khẩu WiFi router trung gian
// #define WIFI_STA_SSID "TP-Link_C56C" // Tên WiFi router trung gian
// #define WIFI_STA_PASS "80667018"     // Mật khẩu WiFi router trung gian
#define WIFI_STA_SSID "P 306"      // Tên WiFi router trung gian
#define WIFI_STA_PASS "0963402207" // Mật khẩu WiFi router trung gian

// >>> CHỌN CHẾ ĐỘ WIFI: 0 = STA (kết nối router), 1 = AP (phát WiFi riêng, không cần router) <<<
// Đổi 0 -> 1 rồi build/flash: drone phát SSID "ESP32-DRONE", IP 192.168.4.1
#define WIFI_USE_AP 0

// Địa chỉ broadcast theo mode (dùng khi chưa có client nào gửi lệnh tới)
#if WIFI_USE_AP
#define WIFI_BCAST_IP "192.168.4.255"
#else
#define WIFI_BCAST_IP "192.168.0.255"
#endif

static void wifi_init_sta(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_t *sta_netif = esp_netif_create_default_wifi_sta();

    // IP tĩnh 192.168.0.2 / 255.255.255.0 / gateway 192.168.0.1
    ESP_ERROR_CHECK(esp_netif_dhcpc_stop(sta_netif));
    esp_netif_ip_info_t ip_info = {
        .ip = {.addr = ESP_IP4TOADDR(192, 168, 0, 2)},
        .netmask = {.addr = ESP_IP4TOADDR(255, 255, 255, 0)},
        .gw = {.addr = ESP_IP4TOADDR(192, 168, 0, 1)},
    };
    ESP_ERROR_CHECK(esp_netif_set_ip_info(sta_netif, &ip_info));

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = WIFI_STA_SSID,
            .password = WIFI_STA_PASS,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_connect());

    ESP_LOGI(TAG, "Wi-Fi STA connecting to %s (fixed IP 192.168.0.2)", WIFI_STA_SSID);
}

// === KHỞI TẠO WI-FI ACCESS POINT (PHÁT WIFI RIÊNG - KHÔNG CẦN ROUTER) ===
// Khi WIFI_USE_AP = 1: PC kết nối SSID "ESP32-DRONE" (pass 12345678),
// drone là 192.168.4.1 → các script cần DRONE_IP = "192.168.4.1"
static void wifi_init_ap(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    wifi_config_t wifi_config = {
        .ap = {
            .ssid = "ESP32-DRONE",
            .ssid_len = strlen("ESP32-DRONE"),
            .channel = 1,
            .password = "12345678",
            .max_connection = 2,
            .authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "Wi-Fi AP started: SSID=ESP32-DRONE, PASS=12345678, IP=192.168.4.1");
}

// === CORE 0: UDP COMMAND RECEIVER & FAILSAFE WATCHDOG (50Hz) ===
static void udp_rx_task(void *pvParameters)
{
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (sock < 0)
    {
        ESP_LOGE(TAG, "Unable to create UDP RX socket: errno %d", errno);
        vTaskDelete(NULL);
        return;
    }

    struct timeval timeout = {.tv_sec = 0, .tv_usec = 50000}; // Timeout 50ms
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));

    struct sockaddr_in server_addr = {
        .sin_family = AF_INET,
        .sin_port = htons(8888),
        .sin_addr.s_addr = htonl(INADDR_ANY)};

    if (bind(sock, (struct sockaddr *)&server_addr, sizeof(server_addr)) < 0)
    {
        ESP_LOGE(TAG, "Socket bind failed: errno %d", errno);
        close(sock);
        vTaskDelete(NULL);
        return;
    }

    uint8_t rx_buf[64];
    ESP_LOGI(TAG, "UDP Command Receiver active on Port 8888 (Core 0)");

    while (1)
    {
        struct sockaddr_in source_addr;
        socklen_t socklen = sizeof(source_addr);
        int len = recvfrom(sock, rx_buf, sizeof(rx_buf) - 1, 0, (struct sockaddr *)&source_addr, &socklen);

        uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);

        if (len >= 24)
        {
            float *fp = (float *)rx_buf;
            s_drone_setpoint.vx_target = fp[0];
            s_drone_setpoint.vy_target = fp[1];
            s_drone_setpoint.yaw_rate_target = fp[2];
            s_drone_setpoint.z_target = fp[3];
            s_drone_setpoint.armed = (rx_buf[16] != 0);
            uint8_t calib_req = rx_buf[17];
            s_drone_setpoint.motor_test_thrust = fp[5]; // byte 20-23
            s_drone_setpoint.motor_test_active = (rx_buf[24 - 1] != 0);
            s_drone_setpoint.motor_test_mask = (uint8_t)rx_buf[18]; // bit0..3 = M1..M4 (0 = all)
            s_drone_setpoint.last_packet_ms = now_ms;

            // Tự động lưu IP máy tính đang điều khiển để gửi Telemetry
            s_client_telemetry_addr.sin_addr = source_addr.sin_addr;
            s_client_telemetry_addr.sin_port = htons(8889);
            s_client_connected = true;

            // Xử lý lệnh Calib Gyro khẩn (Chỉ thực hiện khi DISARM)
            if (calib_req == 1 && !s_drone_setpoint.armed)
            {
                ESP_LOGW(TAG, "UDP Command: Triggering Dynamic Gyro Calibration...");
                state_estimator_calibrate_gyro();
            }
            // Lệnh RESET ESP32: nháy LED xanh 2 phát rồi reboot
            else if (calib_req == 2)
            {
                ESP_LOGW(TAG, "UDP Command: RESET requested (LED blink x2 -> reboot)");
                system_reset_with_led();
            }
        }
        // Gói 18-byte: 4 floats (16B) + armed (1B) + calib_req (1B)
        else if (len >= 18)
        {
            float *fp = (float *)rx_buf;
            s_drone_setpoint.vx_target = fp[0];       // m/s
            s_drone_setpoint.vy_target = fp[1];       // m/s
            s_drone_setpoint.yaw_rate_target = fp[2]; // deg/s
            s_drone_setpoint.z_target = fp[3];        // m
            s_drone_setpoint.armed = (rx_buf[16] != 0);
            uint8_t calib_req = rx_buf[17];

            s_drone_setpoint.last_packet_ms = now_ms;

            // Tự động lưu IP máy tính đang điều khiển để gửi Telemetry
            s_client_telemetry_addr.sin_addr = source_addr.sin_addr;
            s_client_telemetry_addr.sin_port = htons(8889);
            s_client_connected = true;

            // Xử lý lệnh Calib Gyro khẩn (Chỉ thực hiện khi DISARM)
            if (calib_req == 1 && !s_drone_setpoint.armed)
            {
                ESP_LOGW(TAG, "UDP Command: Triggering Dynamic Gyro Calibration...");
                state_estimator_calibrate_gyro();
            }
            // Lệnh RESET ESP32: nháy LED xanh 2 phát rồi reboot
            else if (calib_req == 2)
            {
                ESP_LOGW(TAG, "UDP Command: RESET requested (LED blink x2 -> reboot)");
                system_reset_with_led();
            }
        }

        // Failsafe Watchdog: Quá 500ms không nhận dữ liệu -> DISARM
        if (now_ms - s_drone_setpoint.last_packet_ms > FAILSAFE_TIMEOUT_MS)
        {
            if (s_drone_setpoint.armed)
            {
                ESP_LOGW(TAG, "UDP Timeout! Disarming motors for safety.");
            }
            s_drone_setpoint.armed = false;
            s_drone_setpoint.z_target = 0.0f;
        }

        vTaskDelay(pdMS_TO_TICKS(20)); // 50Hz
    }
}
static void udp_state_streamer_task(void *pvParameters)
{
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (sock < 0)
    {
        vTaskDelete(NULL);
        return;
    }

    int broadcast = 1;
    setsockopt(sock, SOL_SOCKET, SO_BROADCAST, &broadcast, sizeof(broadcast));

    TickType_t xLastWakeTime = xTaskGetTickCount();
    ESP_LOGI(TAG, "UDP Binary State @ 250Hz on Port 8890");

    while (1)
    {
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(IMU_LOOP_PERIOD_MS)); // measure: 1kHz / normal: 250Hz

        struct sockaddr_in addr;
        if (s_client_connected)
        {
            addr = s_client_telemetry_addr;
        }
        else
        {
            addr.sin_family = AF_INET;
            addr.sin_addr.s_addr = inet_addr(WIFI_BCAST_IP);
        }

#if !IMU_MEASURE_MODE
        // State 250Hz (bỏ khi ĐO để giảm tải WiFi)
        uav_state_t state;
        if (state_estimator_get_state(&state))
        {
            addr.sin_port = htons(8890);
            sendto(sock, &state, sizeof(state), 0,
                   (struct sockaddr *)&addr, sizeof(addr));
        }
#endif

        // RAW gyro/accel/motor (8891)
        uav_raw_t raw;
        if (state_estimator_get_raw(&raw))
        {
            addr.sin_port = htons(8891);
            sendto(sock, &raw, sizeof(raw), 0,
                   (struct sockaddr *)&addr, sizeof(addr));
        }
    }
}
// === CORE 0: UDP TELEMETRY TRANSMITTER (20Hz) ===
static void udp_tx_telemetry_task(void *pvParameters)
{
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (sock < 0)
    {
        ESP_LOGE(TAG, "Unable to create UDP TX socket: errno %d", errno);
        vTaskDelete(NULL);
        return;
    }

    // BẮT BỘC: Bật SO_BROADCAST để sendto() tới 192.168.0.255 không bị lỗi EACCES (errno 13)
    int broadcast_enable = 1;
    setsockopt(sock, SOL_SOCKET, SO_BROADCAST, &broadcast_enable, sizeof(broadcast_enable));

    // Tăng kích thước buffer lên 256 byte để tránh tràn chuỗi khi thêm thông số motor
    char tx_buf[512];
    TickType_t xLastWakeTime = xTaskGetTickCount();
    ESP_LOGI(TAG, "UDP Telemetry Sender active on Port 8889 (Core 0)");

    while (1)
    {
        // Nhịp gửi 20Hz (50ms)
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(50));

        uav_state_t current_state;
        float motor_targets[4] = {0}; // M1, M2, M3, M4 (0.0f đến 1.0f)
        flight_ctrl_debug_t debug = {0};

        bool state_ok = state_estimator_get_state(&current_state);

        // Lấy công suất 4 động cơ và dữ liệu debug 4 tầng từ flight_control
        flight_control_get_motors(motor_targets);
        flight_control_get_debug(&debug);

        if (state_ok)
        {
            /*
             * ĐỊNH DẠNG CHUỖI DEBUG UDP TELEMETRY (24 tham số):
             * Thái độ gốc (State):     roll, pitch, yaw (deg)
             * Tầng 1 (Z Pos/Vel):      z_target, z_state, u_z
             * Tầng 2 (PosHold Vel):    vx_state, vy_state, target_pitch_deg, target_roll_deg
             * Tầng 3 (Angle):          roll_deg, pitch_deg, target_rate_roll, target_rate_pitch
             * Tầng 4 (Rate & Torque):  gyro_x, gyro_y, gyro_z, u_roll, u_pitch, u_yaw
             * Tầng 5 (Motor PWM %):    m1, m2, m3, m4
             */
            float accel_bias_x = 0.0f, accel_bias_y = 0.0f;
            int accel_bias_auto = 0;
            state_estimator_get_accel_bias(&accel_bias_x, &accel_bias_y, &accel_bias_auto);
            flow_debug_t flow_dbg = {0};
            state_estimator_get_flow_debug(&flow_dbg);

            int len = snprintf(tx_buf, sizeof(tx_buf),
                               "/*%.2f,%.2f,%.2f,"              // State: Roll, Pitch, Yaw
                               "%.2f,%.2f,%.2f,"                // T1: z_tgt, z_st, u_z
                               "%.2f,%.2f,%.1f,%.1f,"           // T2: vx, vy, tgt_pitch, tgt_roll
                               "%.1f,%.1f,%.1f,%.1f,"           // T3: roll, pitch, tgt_r_roll, tgt_r_pitch
                               "%.1f,%.1f,%.1f,%.3f,%.3f,%.3f," // T4: gx, gy, gz, u_roll, u_pitch, u_yaw
                               "%.1f,%.1f,%.1f,%.1f,"           // T5: m1, m2, m3, m4 (%)
                               "%.2f,%.2f,%.2f,%.2f,"           // D: ax_world, ay_world, flow_raw_vx, flow_raw_vy
                               "%u,%u,%.2f,%.2f,%.4f,%.4f,%d,%d,%u,%.4f,%.3f,%u,%u,%.3f,%.3f*/\n", // S: ..., flow_upd, flow_skip, x, y

                               // Thái độ gốc hiện tại
                               current_state.roll_deg, current_state.pitch_deg, current_state.yaw_deg,
                               // Tầng 1
                               debug.z_target, debug.z_state, debug.u_z,
                               // Tầng 2
                               debug.vx_state, debug.vy_state, debug.target_pitch_deg, debug.target_roll_deg,
                               // Tầng 3
                               debug.roll_deg, debug.pitch_deg, debug.target_rate_roll, debug.target_rate_pitch,
                               // Tầng 4
                               debug.gyro_x, debug.gyro_y, debug.gyro_z, debug.u_roll, debug.u_pitch, debug.u_yaw,
                               // Tầng 5 (Quy đổi ra 0% -> 100%)
                               motor_targets[0] * 100.0f, motor_targets[1] * 100.0f,
                               motor_targets[2] * 100.0f, motor_targets[3] * 100.0f,
                               // Diagnostic
                               current_state.ax_world, current_state.ay_world,
                               current_state.flow_raw_vx, current_state.flow_raw_vy,
                               // Sensor
                               current_state.dist_mm, current_state.squal,
                               battery_read_voltage(), current_state.vz,
                               accel_bias_x, accel_bias_y,
                               (int)flow_dbg.dx, (int)flow_dbg.dy,
                               (unsigned)flow_dbg.motion, (double)flow_dbg.dt_mon,
                               (double)flow_dbg.z_flow,
                               (unsigned)flow_dbg.upd, (unsigned)flow_dbg.skip,
                               current_state.x, current_state.y);

            if (len > 0 && len < sizeof(tx_buf))
            {
                if (s_client_connected)
                {
                    // Gửi trực tiếp tới IP máy tính đã kết nối
                    sendto(sock, tx_buf, len, 0,
                           (struct sockaddr *)&s_client_telemetry_addr,
                           sizeof(s_client_telemetry_addr));
                }
                else
                {
                    // Gửi Broadcast (192.168.0.255 STA / 192.168.4.255 AP)
                    struct sockaddr_in bcast_addr = {
                        .sin_family = AF_INET,
                        .sin_port = htons(8889),
                        .sin_addr.s_addr = inet_addr(WIFI_BCAST_IP)};
                    sendto(sock, tx_buf, len, 0,
                           (struct sockaddr *)&bcast_addr,
                           sizeof(bcast_addr));
                }
            }
            // -------------------------------------------------------------
            // CỔNG 2 (PORT 8890): GỬI BINARY RAW STRUCT uav_state_t
            // -------------------------------------------------------------
            if (s_client_connected)
            {
                struct sockaddr_in state_client_addr = s_client_telemetry_addr;
                state_client_addr.sin_port = htons(8890); // Đổi sang Port 8890

                sendto(sock, &current_state, sizeof(uav_state_t), 0,
                       (struct sockaddr *)&state_client_addr,
                       sizeof(state_client_addr));
            }
            else
            {
                struct sockaddr_in state_bcast_addr = {
                    .sin_family = AF_INET,
                    .sin_port = htons(8890), // Port 8890 cho State
                    .sin_addr.s_addr = inet_addr(WIFI_BCAST_IP)};

                sendto(sock, &current_state, sizeof(uav_state_t), 0,
                       (struct sockaddr *)&state_bcast_addr,
                       sizeof(state_bcast_addr));
            }
        }
    }
}

// === CORE 1: HARD REAL-TIME STABILIZER LOOP (500Hz) ===
static void stabilizer_task(void *pvParameters)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(4); // 2ms = 500Hz chuẩn real-time
    flight_control_init();
    // Khởi tạo phần cứng PWM LEDC và tham số Cascaded PID
    ESP_LOGI(TAG, "Stabilizer Task active @ 500Hz on Core 1");

    uint8_t uart_decimation = 0;

    while (1)
    {
        // Bù nhịp chính xác 2ms cho vòng lặp 500Hz
        vTaskDelayUntil(&xLastWakeTime, xFrequency);

        // Lấy trạng thái từ State Estimator (Thread-safe Mutex)
        if (state_estimator_get_state(&s_uav_state))
        {
            // Thực thi PosHold PID (Altitude Vz + Flow 2D + Angle + Rate) & xuất LEDC PWM
            flight_control_step(&s_uav_state, &s_drone_setpoint, 0.004f);

            // In dữ liệu Telemetry ra UART qua hàm state_estimator_stream_telemetry() ở nhịp 20Hz
            if (++uart_decimation >= 25)
            {
                uart_decimation = 0;
                state_estimator_stream_telemetry(&s_uav_state);
            }
        }
    }
}

// === CORE 0: UDP PID PARAM TUNING (port 8887) ===
// Packet: <uint8 param_id, float value> (5 bytes)
static void udp_param_task(void *pvParameters)
{
    (void)pvParameters;
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (sock < 0)
    {
        vTaskDelete(NULL);
        return;
    }
    struct timeval tv = {.tv_sec = 0, .tv_usec = 200000};
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    struct sockaddr_in addr = {
        .sin_family = AF_INET,
        .sin_port = htons(8887),
        .sin_addr.s_addr = htonl(INADDR_ANY)};
    if (bind(sock, (struct sockaddr *)&addr, sizeof(addr)) < 0)
    {
        close(sock);
        vTaskDelete(NULL);
        return;
    }
    uint8_t buf[32];
    ESP_LOGI(TAG, "UDP PID param tuner on port 8887");
    while (1)
    {
        int len = recvfrom(sock, buf, sizeof(buf), 0, NULL, NULL);
        if (len >= 5)
        {
            uint8_t id = buf[0];
            float value;
            memcpy(&value, &buf[1], sizeof(float));
            int rc = flight_control_set_param(id, value);
            ESP_LOGI(TAG, "PARAM id=%u -> %.6f rc=%d", id, value, rc);
        }
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "=== ESP32 UAV FIRMWARE STARTING ===");
    status_led_init();
    // flight_control_init();
    // 1. Khởi tạo Flash NVS (Bắt buộc cho stack Wi-Fi)
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // 2. Bật Wi-Fi: STA (router) hoặc AP (không router) theo WIFI_USE_AP
#if WIFI_USE_AP
    wifi_init_ap();
#else
    wifi_init_sta();
#endif

    // 3. Khởi tạo Mô-đun State Estimator (MPU6500, VL53L0X, PMW3901)
    if (state_estimator_init() != ESP_OK)
    {
        ESP_LOGE(TAG, "State Estimator Init Failed! System Halted.");
        return;
    }

    // 4. Các Task chạy trên CORE 0 (PRO_CPU) - Xử lý mạng UDP
    xTaskCreatePinnedToCore(udp_rx_task, "udp_rx_task", 4096, NULL, 3, NULL, 0);
    xTaskCreatePinnedToCore(udp_param_task, "udp_param_task", 4096, NULL, 3, NULL, 0);
    xTaskCreatePinnedToCore(udp_tx_telemetry_task, "udp_tx_task", 4096, NULL, 4, NULL, 0);
    xTaskCreatePinnedToCore(udp_state_streamer_task, "udp_state_task", 4096, NULL, 4, NULL, 0);

    // 5. Task duy nhất trên CORE 1 (APP_CPU) - Ưu tiên tuyệt đối cho điều khiển real-time
    xTaskCreatePinnedToCore(stabilizer_task, "stabilizer_task", 4096, NULL, 7, NULL, 1);

    ESP_LOGI(TAG, "System initialization complete. Ready for Position Hold flight.");
}
