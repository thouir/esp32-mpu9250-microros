
//gyros+accel are working /////////////////////////////////////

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
#define MAG_XOUT_L           0x03  // Magnetometer registers
#define MAG_YOUT_L           0x05
#define MAG_ZOUT_L           0x07
#define MAG_CNTL             0x0A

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
    
    // Initialize magnetometer (AK8963)
    mpu9250_write_byte(MAG_CNTL, 0x16); // Set magnetometer to continuous measurement mode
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

void read_magnetometer(float *mag) {
    uint8_t data[6];
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU9250_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, MAG_XOUT_L, true);
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MPU9250_ADDR << 1) | I2C_MASTER_READ, true);
    i2c_master_read(cmd, data, 6, I2C_MASTER_LAST_NACK);
    i2c_master_stop(cmd);
    i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, 1000 / portTICK_PERIOD_MS);
    i2c_cmd_link_delete(cmd);

    mag[0] = (int16_t)((data[0] << 8) | data[1]);
    mag[1] = (int16_t)((data[2] << 8) | data[3]);
    mag[2] = (int16_t)((data[4] << 8) | data[5]);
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
        float accel[3], gyro[3], mag[3];
        read_accelerometer(accel);
        read_gyroscope(gyro);
        read_magnetometer(mag);

        imu_msg->linear_acceleration.x = accel[0];
        imu_msg->linear_acceleration.y = accel[1];
        imu_msg->linear_acceleration.z = accel[2];
        imu_msg->angular_velocity.x = gyro[0];
        imu_msg->angular_velocity.y = gyro[1];
        imu_msg->angular_velocity.z = gyro[2];
        
        // If you want to include the magnetometer data as well, you can add this to your msg
        // However, the sensor_msgs/Imu message doesn't support magnetometer data natively,
        // so you can choose to use other message types or publish the values separately.
        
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
