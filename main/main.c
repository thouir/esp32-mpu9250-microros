#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c.h"
#include "driver/uart.h"
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <sensor_msgs/msg/imu.h>
#include <geometry_msgs/msg/quaternion.h>
#include <std_srvs/srv/trigger.h>
#include <std_msgs/msg/string.h>

// Thresholds for movement detection (in radians)
#define TURN_THRESHOLD 0.3f    // ~17 degrees
#define TILT_THRESHOLD 0.2f    // ~11 degrees

// I2C Configuration
#define I2C_MASTER_SCL_IO    22
#define I2C_MASTER_SDA_IO    21
#define I2C_MASTER_NUM       I2C_NUM_0
#define I2C_MASTER_FREQ_HZ   400000

// UART Configuration for Micro-ROS
#define UART_NUM UART_NUM_0
#define BUF_SIZE (1024)

// MPU9250 Registers
#define MPU9250_ADDR         0x68
#define WHO_AM_I             0x75
#define PWR_MGMT_1           0x6B
#define ACCEL_XOUT_H         0x3B
#define GYRO_XOUT_H          0x43

// Calibration parameters
#define CALIBRATION_SAMPLES 500
float gyro_bias[3] = {0, 0, 0};
float accel_bias[3] = {0, 0, 0};
float accel_scale[3] = {1.0f, 1.0f, 1.0f};
bool calibrated = false;

// Orientation tracking
float roll = 0, pitch = 0, yaw = 0;

// Global variables for Micro-ROS
rcl_publisher_t imu_publisher;
rcl_publisher_t quat_publisher;
rcl_publisher_t direction_publisher;
rcl_service_t calibration_service;
sensor_msgs__msg__Imu imu_msg;
geometry_msgs__msg__Quaternion quat_msg;
std_msgs__msg__String direction_msg;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rclc_executor_t executor;
std_srvs__srv__Trigger_Request calibration_req;
std_srvs__srv__Trigger_Response calibration_res;

// Static buffer for direction message
static char direction_str[20];

// Custom transport functions
static bool esp32_serial_transport_open(struct uxrCustomTransport *transport) {
    (void)transport;
    return true;
}

static bool esp32_serial_transport_close(struct uxrCustomTransport *transport) {
    (void)transport;
    return true;
}

static size_t esp32_serial_transport_write(struct uxrCustomTransport *transport, const uint8_t *buf, size_t len, uint8_t *error) {
    (void)transport;
    (void)error;
    return uart_write_bytes(UART_NUM, (const char*)buf, len);
}

static size_t esp32_serial_transport_read(struct uxrCustomTransport *transport, uint8_t *buf, size_t len, int timeout_ms, uint8_t *error) {
    (void)transport;
    (void)error;
    const TickType_t timeout_ticks = (timeout_ms == 0) ? 0 : pdMS_TO_TICKS(timeout_ms);
    return uart_read_bytes(UART_NUM, buf, len, timeout_ticks);
}

// I2C Initialization
void i2c_master_init() {
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
    };
    i2c_param_config(I2C_MASTER_NUM, &conf);
    i2c_driver_install(I2C_MASTER_NUM, conf.mode, 0, 0, 0);
}

// MPU9250 Functions
uint8_t mpu9250_read_byte(uint8_t reg) {
    uint8_t data;
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU9250_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU9250_ADDR << 1) | I2C_MASTER_READ, true);
    i2c_master_read_byte(cmd, &data, I2C_MASTER_NACK);
    i2c_master_stop(cmd);
    i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, 1000 / portTICK_PERIOD_MS);
    i2c_cmd_link_delete(cmd);
    return data;
}

void mpu9250_write_byte(uint8_t reg, uint8_t data) {
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU9250_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);
    i2c_master_write_byte(cmd, data, true);
    i2c_master_stop(cmd);
    i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, 1000 / portTICK_PERIOD_MS);
    i2c_cmd_link_delete(cmd);
}

void mpu9250_init() {
    mpu9250_write_byte(PWR_MGMT_1, 0x00);
    vTaskDelay(100 / portTICK_PERIOD_MS);
    printf("MPU9250 ID: 0x%02X\n", mpu9250_read_byte(WHO_AM_I));
}

// Sensor Reading Functions
void read_accelerometer(float *accel) {
    uint8_t data[6];
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU9250_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, ACCEL_XOUT_H, true);
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU9250_ADDR << 1) | I2C_MASTER_READ, true);
    i2c_master_read(cmd, data, 6, I2C_MASTER_LAST_NACK);
    i2c_master_stop(cmd);
    i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, 1000 / portTICK_PERIOD_MS);
    i2c_cmd_link_delete(cmd);

    accel[0] = (int16_t)((data[0] << 8) | data[1]) * (2.0f * 9.81f) / 32768.0f;
    accel[1] = (int16_t)((data[2] << 8) | data[3]) * (2.0f * 9.81f) / 32768.0f;
    accel[2] = (int16_t)((data[4] << 8) | data[5]) * (2.0f * 9.81f) / 32768.0f;

    if (calibrated) {
        accel[0] = (accel[0] - accel_bias[0]) * accel_scale[0];
        accel[1] = (accel[1] - accel_bias[1]) * accel_scale[1];
        accel[2] = (accel[2] - accel_bias[2]) * accel_scale[2];
    }
}

void read_gyroscope(float *gyro) {
    uint8_t data[6];
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU9250_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, GYRO_XOUT_H, true);
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU9250_ADDR << 1) | I2C_MASTER_READ, true);
    i2c_master_read(cmd, data, 6, I2C_MASTER_LAST_NACK);
    i2c_master_stop(cmd);
    i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, 1000 / portTICK_PERIOD_MS);
    i2c_cmd_link_delete(cmd);

    gyro[0] = (int16_t)((data[0] << 8) | data[1]) * (250.0f * M_PI / 180.0f) / 32768.0f;
    gyro[1] = (int16_t)((data[2] << 8) | data[3]) * (250.0f * M_PI / 180.0f) / 32768.0f;
    gyro[2] = (int16_t)((data[4] << 8) | data[5]) * (250.0f * M_PI / 180.0f) / 32768.0f;
    
    if (calibrated) {
        gyro[0] -= gyro_bias[0];
        gyro[1] -= gyro_bias[1];
        gyro[2] -= gyro_bias[2];
    }
}

// Orientation Functions
void euler_to_quaternion(float roll, float pitch, float yaw, 
                        double* qx, double* qy, double* qz, double* qw) {
    float cy = cosf(yaw * 0.5f);
    float sy = sinf(yaw * 0.5f);
    float cp = cosf(pitch * 0.5f);
    float sp = sinf(pitch * 0.5f);
    float cr = cosf(roll * 0.5f);
    float sr = sinf(roll * 0.5f);

    *qw = cr * cp * cy + sr * sp * sy;
    *qx = sr * cp * cy - cr * sp * sy;
    *qy = cr * sp * cy + sr * cp * sy;
    *qz = cr * cp * sy - sr * sp * cy;

    // Normalize quaternion
    float norm = sqrtf(*qx * *qx + *qy * *qy + *qz * *qz + *qw * *qw);
    *qx /= norm;
    *qy /= norm;
    *qz /= norm;
    *qw /= norm;
}

void update_orientation(float* roll, float* pitch, float* yaw,
                       float gx, float gy, float gz,
                       float ax, float ay, float az,
                       float dt) {
    // Gyro integration
    *roll += gx * dt;
    *pitch += gy * dt;
    *yaw += gz * dt;

    // Accel correction
    float accel_roll = atan2f(ay, sqrtf(ax*ax + az*az));
    float accel_pitch = atan2f(-ax, sqrtf(ay*ay + az*az));

    // Complementary filter
    *roll = *roll * 0.98 + accel_roll * 0.02;
    *pitch = *pitch * 0.98 + accel_pitch * 0.02;

    // Keep angles in reasonable range
    if (*roll > M_PI) *roll -= 2*M_PI;
    if (*roll < -M_PI) *roll += 2*M_PI;
    if (*pitch > M_PI) *pitch -= 2*M_PI;
    if (*pitch < -M_PI) *pitch += 2*M_PI;
}

// Direction Detection
void determine_direction(float roll, float pitch, std_msgs__msg__String* msg) {
    const char* direction = "stable";
    
    if (fabsf(roll) > TURN_THRESHOLD) {
        direction = (roll > 0) ? "turn_right" : "turn_left";
    } 
    else if (fabsf(pitch) > TILT_THRESHOLD) {
        direction = (pitch > 0) ? "tilt_forward" : "tilt_backward";
    }
    
    strncpy(direction_str, direction, sizeof(direction_str)-1);
    direction_str[sizeof(direction_str)-1] = '\0';
    
    msg->data.data = direction_str;
    msg->data.size = strlen(direction_str);
    msg->data.capacity = sizeof(direction_str);
}

// Calibration Functions
void calibrate_gyroscope() {
    float sum[3] = {0, 0, 0};
    float gyro[3];

    printf("Starting gyroscope calibration...\n");
    for (int i = 0; i < CALIBRATION_SAMPLES; i++) {
        read_gyroscope(gyro);
        sum[0] += gyro[0];
        sum[1] += gyro[1];
        sum[2] += gyro[2];
        vTaskDelay(10 / portTICK_PERIOD_MS);
    }

    gyro_bias[0] = sum[0] / CALIBRATION_SAMPLES;
    gyro_bias[1] = sum[1] / CALIBRATION_SAMPLES;
    gyro_bias[2] = sum[2] / CALIBRATION_SAMPLES;
    printf("Gyro bias: X:%.4f, Y:%.4f, Z:%.4f\n", gyro_bias[0], gyro_bias[1], gyro_bias[2]);
}

void calibrate_accelerometer() {
    float min_val[3] = {0, 0, 0};
    float max_val[3] = {0, 0, 0};
    float accel[3];

    printf("Starting accelerometer calibration...\n");
    read_accelerometer(accel);
    min_val[0] = max_val[0] = accel[0];
    min_val[1] = max_val[1] = accel[1];
    min_val[2] = max_val[2] = accel[2];

    for (int i = 0; i < CALIBRATION_SAMPLES * 4; i++) {
        read_accelerometer(accel);
        for (int j = 0; j < 3; j++) {
            if (accel[j] < min_val[j]) min_val[j] = accel[j];
            if (accel[j] > max_val[j]) max_val[j] = accel[j];
        }
        vTaskDelay(10 / portTICK_PERIOD_MS);
    }

    for (int i = 0; i < 3; i++) {
        accel_bias[i] = (max_val[i] + min_val[i]) / 2.0f;
        accel_scale[i] = 9.80665f / ((max_val[i] - min_val[i]) / 2.0f);
    }
    printf("Accel bias: X:%.4f, Y:%.4f, Z:%.4f\n", accel_bias[0], accel_bias[1], accel_bias[2]);
    printf("Accel scale: X:%.4f, Y:%.4f, Z:%.4f\n", accel_scale[0], accel_scale[1], accel_scale[2]);
}

void calibration_service_callback(const void *req, void *res) {
    (void)req;
    std_srvs__srv__Trigger_Response *res_ = (std_srvs__srv__Trigger_Response *)res;
    
    printf("Starting calibration...\n");
    calibrate_gyroscope();
    calibrate_accelerometer();
    calibrated = true;
    roll = pitch = yaw = 0;
    
    res_->success = true;
    res_->message.data = "Calibration complete";
    res_->message.size = strlen(res_->message.data);
    res_->message.capacity = strlen(res_->message.data) + 1;
}

// Micro-ROS Initialization
void microros_init() {
    uart_config_t uart_config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE
    };
    uart_param_config(UART_NUM, &uart_config);
    uart_driver_install(UART_NUM, BUF_SIZE * 2, 0, 0, NULL, 0);

    rmw_uros_set_custom_transport(
        true,
        NULL,
        esp32_serial_transport_open,
        esp32_serial_transport_close,
        esp32_serial_transport_write,
        esp32_serial_transport_read
    );

    allocator = rcl_get_default_allocator();
    rclc_support_init(&support, 0, NULL, &allocator);
    
    // Create node
    rcl_ret_t ret = rclc_node_init_default(&node, "motion_glove_controller", "", &support);
    if (ret != RCL_RET_OK) {
        printf("Error creating node: %ld\n", ret);
        return;
    }

    // Create publishers with error checking
    ret = rclc_publisher_init_default(&imu_publisher, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), "imu/data_raw");
    if (ret != RCL_RET_OK) {
        printf("Error creating imu publisher: %ld\n", ret);
    }

    ret = rclc_publisher_init_default(&quat_publisher, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Quaternion), "imu/orientation");
    if (ret != RCL_RET_OK) {
        printf("Error creating quaternion publisher: %ld\n", ret);
    }

    ret = rclc_publisher_init_default(&direction_publisher, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "imu/direction");
    if (ret != RCL_RET_OK) {
        printf("Error creating direction publisher: %ld\n", ret);
    }
    
    // Create service
    ret = rclc_service_init_default(&calibration_service, &node,
        ROSIDL_GET_SRV_TYPE_SUPPORT(std_srvs, srv, Trigger), "calibrate_imu");
    if (ret != RCL_RET_OK) {
        printf("Error creating calibration service: %ld\n", ret);
    }
    
    // Initialize messages
    sensor_msgs__msg__Imu__init(&imu_msg);
    geometry_msgs__msg__Quaternion__init(&quat_msg);
    std_msgs__msg__String__init(&direction_msg);
    std_srvs__srv__Trigger_Request__init(&calibration_req);
    std_srvs__srv__Trigger_Response__init(&calibration_res);
    
    // Initialize executor with enough handles
    ret = rclc_executor_init(&executor, &support.context, 4, &allocator);
    if (ret != RCL_RET_OK) {
        printf("Error creating executor: %ld\n", ret);
    }
    
    ret = rclc_executor_add_service(&executor, &calibration_service,
        &calibration_req, &calibration_res, calibration_service_callback);
    if (ret != RCL_RET_OK) {
        printf("Error adding service to executor: %ld\n", ret);
    }
}

// Main Task
void microros_task(void *arg) {
    (void)arg;
    float dt = 0.01f;
    uint32_t last_time = xTaskGetTickCount();
    
    while (1) {
        rcl_ret_t ret = rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
        if (ret != RCL_RET_OK && ret != RCL_RET_TIMEOUT) {
            printf("Executor error: %ld\n", ret);
        }
        
        float accel[3], gyro[3];
        read_accelerometer(accel);
        read_gyroscope(gyro);

        // Update timing
        uint32_t now = xTaskGetTickCount();
        dt = (now - last_time) * portTICK_PERIOD_MS / 1000.0f;
        if (dt <= 0 || dt > 0.1f) dt = 0.01f;
        last_time = now;

        // Update orientation
        update_orientation(&roll, &pitch, &yaw,
                         gyro[0], gyro[1], gyro[2],
                         accel[0], accel[1], accel[2],
                         dt);

        // Convert to quaternion
        euler_to_quaternion(roll, pitch, yaw,
                           &quat_msg.x, &quat_msg.y, &quat_msg.z, &quat_msg.w);

        // Determine direction
        determine_direction(roll, pitch, &direction_msg);

        // Prepare IMU message
        int64_t time_now = rmw_uros_epoch_millis();
        imu_msg.header.stamp.sec = time_now / 1000;
        imu_msg.header.stamp.nanosec = (time_now % 1000) * 1000000;
        
        imu_msg.linear_acceleration.x = accel[0];
        imu_msg.linear_acceleration.y = accel[1];
        imu_msg.linear_acceleration.z = accel[2];
        
        imu_msg.angular_velocity.x = gyro[0];
        imu_msg.angular_velocity.y = gyro[1];
        imu_msg.angular_velocity.z = gyro[2];
        
        // Publish all messages with error checking
        ret = rcl_publish(&imu_publisher, &imu_msg, NULL);
        
        ret = rcl_publish(&quat_publisher, &quat_msg, NULL);
    
        
        ret = rcl_publish(&direction_publisher, &direction_msg, NULL);
        if (ret != RCL_RET_OK) {
            printf("Failed to publish direction: %ld\n", ret);
        }

        vTaskDelay(10 / portTICK_PERIOD_MS);
    }
}

// Entry Point
void app_main() {
    i2c_master_init();
    mpu9250_init();
    
    printf("\nIMU Motion Controller Initialized\n");
    printf("Use 'rosservice call /calibrate_imu' to calibrate\n");
    
    microros_init();
    xTaskCreate(microros_task, "microros_task", 10000, NULL, 5, NULL);
}

/*Test if the MPU9250 sensor is working by reading the WHO_AM_I register*/
/*
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c.h"
#include "driver/uart.h"

// Micro-ROS includes
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <sensor_msgs/msg/imu.h>

// I2C Configuration
#define I2C_MASTER_SCL_IO    22
#define I2C_MASTER_SDA_IO    21
#define I2C_MASTER_NUM       I2C_NUM_0
#define I2C_MASTER_FREQ_HZ   400000

// UART Configuration for Micro-ROS
#define UART_NUM UART_NUM_0
#define BUF_SIZE (1024)

// MPU9250 Registers
#define MPU9250_ADDR         0x68
#define WHO_AM_I             0x75
#define PWR_MGMT_1           0x6B
#define ACCEL_XOUT_H         0x3B
#define GYRO_XOUT_H          0x43

rcl_publisher_t publisher;
sensor_msgs__msg__Imu *imu_msg;  // Changed to pointer
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;

// Custom transport functions
static bool esp32_serial_transport_open(struct uxrCustomTransport *transport) {
    (void)transport;
    return true;
}

static bool esp32_serial_transport_close(struct uxrCustomTransport *transport) {
    (void)transport;
    return true;
}

static size_t esp32_serial_transport_write(struct uxrCustomTransport *transport, const uint8_t *buf, size_t len, uint8_t *error) {
    (void)transport;
    (void)error;
    return uart_write_bytes(UART_NUM, (const char*)buf, len);
}

static size_t esp32_serial_transport_read(struct uxrCustomTransport *transport, uint8_t *buf, size_t len, int timeout_ms, uint8_t *error) {
    (void)transport;
    (void)error;
    const TickType_t timeout_ticks = (timeout_ms == 0) ? 0 : pdMS_TO_TICKS(timeout_ms);
    return uart_read_bytes(UART_NUM, buf, len, timeout_ticks);
}

void i2c_master_init() {
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
    };
    i2c_param_config(I2C_MASTER_NUM, &conf);
    i2c_driver_install(I2C_MASTER_NUM, conf.mode, 0, 0, 0);
}

uint8_t mpu9250_read_byte(uint8_t reg) {
    uint8_t data;
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU9250_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU9250_ADDR << 1) | I2C_MASTER_READ, true);
    i2c_master_read_byte(cmd, &data, I2C_MASTER_NACK);
    i2c_master_stop(cmd);
    i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, 1000 / portTICK_PERIOD_MS);
    i2c_cmd_link_delete(cmd);
    return data;
}

void mpu9250_write_byte(uint8_t reg, uint8_t data) {
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU9250_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);
    i2c_master_write_byte(cmd, data, true);
    i2c_master_stop(cmd);
    i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, 1000 / portTICK_PERIOD_MS);
    i2c_cmd_link_delete(cmd);
}

void mpu9250_init() {
    mpu9250_write_byte(PWR_MGMT_1, 0x00);
    vTaskDelay(100 / portTICK_PERIOD_MS);
    printf("MPU9250 ID: 0x%02X\n", mpu9250_read_byte(WHO_AM_I));
}

void read_accelerometer(float *accel) {
    uint8_t data[6];
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU9250_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, ACCEL_XOUT_H, true);
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU9250_ADDR << 1) | I2C_MASTER_READ, true);
    i2c_master_read(cmd, data, 6, I2C_MASTER_LAST_NACK);
    i2c_master_stop(cmd);
    i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, 1000 / portTICK_PERIOD_MS);
    i2c_cmd_link_delete(cmd);

    accel[0] = (int16_t)((data[0] << 8) | data[1]) * (2.0f * 9.81f) / 32768.0f;
    accel[1] = (int16_t)((data[2] << 8) | data[3]) * (2.0f * 9.81f) / 32768.0f;
    accel[2] = (int16_t)((data[4] << 8) | data[5]) * (2.0f * 9.81f) / 32768.0f;
}

void read_gyroscope(float *gyro) {
    uint8_t data[6];
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU9250_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, GYRO_XOUT_H, true);
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU9250_ADDR << 1) | I2C_MASTER_READ, true);
    i2c_master_read(cmd, data, 6, I2C_MASTER_LAST_NACK);
    i2c_master_stop(cmd);
    i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, 1000 / portTICK_PERIOD_MS);
    i2c_cmd_link_delete(cmd);

    gyro[0] = (int16_t)((data[0] << 8) | data[1]) * (250.0f * 3.14159f / 180.0f) / 32768.0f;
    gyro[1] = (int16_t)((data[2] << 8) | data[3]) * (250.0f * 3.14159f / 180.0f) / 32768.0f;
    gyro[2] = (int16_t)((data[4] << 8) | data[5]) * (250.0f * 3.14159f / 180.0f) / 32768.0f;
}

void microros_init() {
    // Initialize UART
    uart_config_t uart_config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE
    };
    uart_param_config(UART_NUM, &uart_config);
    uart_driver_install(UART_NUM, BUF_SIZE * 2, 0, 0, NULL, 0);

    // Set up Micro-ROS transport
    rmw_uros_set_custom_transport(
        true,
        NULL,
        esp32_serial_transport_open,
        esp32_serial_transport_close,
        esp32_serial_transport_write,
        esp32_serial_transport_read
    );

    allocator = rcl_get_default_allocator();
    rclc_support_init(&support, 0, NULL, &allocator);
    rclc_node_init_default(&node, "mpu9250_node", "", &support);
    
    // Create publisher
    rclc_publisher_init_default(
        &publisher,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
        "imu_data");
    
    // Allocate message memory
    imu_msg = sensor_msgs__msg__Imu__create();
    imu_msg->header.frame_id.data = "imu_link";
    imu_msg->header.frame_id.size = strlen("imu_link");
    imu_msg->header.frame_id.capacity = imu_msg->header.frame_id.size + 1;
}

void microros_task(void *arg) {
    while (1) {
        float accel[3], gyro[3];
        read_accelerometer(accel);
        read_gyroscope(gyro);

        imu_msg->linear_acceleration.x = accel[0];
        imu_msg->linear_acceleration.y = accel[1];
        imu_msg->linear_acceleration.z = accel[2];
        imu_msg->angular_velocity.x = gyro[0];
        imu_msg->angular_velocity.y = gyro[1];
        imu_msg->angular_velocity.z = gyro[2];

        rcl_ret_t ret = rcl_publish(&publisher, imu_msg, NULL);
        if (ret != RCL_RET_OK) {
            printf("Failed to publish: %ld\n", ret);
        }
        
        vTaskDelay(100 / portTICK_PERIOD_MS);
    }
}

void app_main() {
    i2c_master_init();
    mpu9250_init();
    microros_init();
    xTaskCreate(microros_task, "microros_task", 10000, NULL, 5, NULL);
}*/