#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/uart.h"
#include "driver/i2c.h"

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <sensor_msgs/msg/imu.h>
#include <sensor_msgs/msg/magnetic_field.h>
#include <rosidl_runtime_c/string_functions.h>

#include <rmw_microxrcedds_c/config.h>
#include <rmw_microros/rmw_microros.h>
#include "esp32_serial_transport.h"
#include "mpu9250.h"

// Define TAG for logging
static const char *TAG = "mpu9250_micro_ros";

// Define UART port
static size_t uart_port = UART_NUM_0;

// Error handling macros
#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){printf("Failed status on line %d: %d. Aborting.\n",__LINE__,(int)temp_rc);vTaskDelete(NULL);}}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){printf("Failed status on line %d: %d. Continuing.\n",__LINE__,(int)temp_rc);}}

// Global variables
rcl_publisher_t imu_publisher;
rcl_publisher_t mag_publisher;
sensor_msgs__msg__Imu *imu_msg;
sensor_msgs__msg__MagneticField *mag_msg;
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rcl_timer_t timer;

// IMU calibration data
calibration_t cal = {
    // Magnetometer calibration
    .mag_offset = {0, 0, 0},
    .mag_scale = {1, 1, 1},
    // Gyroscope bias offset
    .gyro_bias_offset = {0, 0, 0},
    // Accelerometer calibration
    .accel_offset = {0, 0, 0},
    .accel_scale_lo = {-1, -1, -1},
    .accel_scale_hi = {1, 1, 1}
};

void timer_callback(rcl_timer_t *timer, int64_t last_call_time) {
    RCLC_UNUSED(last_call_time);
    if (timer != NULL) {
        vector_t accel, gyro, mag;
        
        // Read sensor data
        esp_err_t ret = get_accel_gyro_mag(&accel, &gyro, &mag);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Failed to read IMU data");
            return;
        }
        
        // Fill IMU message
        imu_msg->header.stamp.sec = 0;  // Will be filled by Micro-ROS
        imu_msg->header.stamp.nanosec = 0;
        rosidl_runtime_c__String__assign(&imu_msg->header.frame_id, "imu_link");
        
        // Accelerometer (m/s²)
        imu_msg->linear_acceleration.x = accel.x * 9.80665;
        imu_msg->linear_acceleration.y = accel.y * 9.80665;
        imu_msg->linear_acceleration.z = accel.z * 9.80665;
        
        // Gyroscope (rad/s)
        imu_msg->angular_velocity.x = gyro.x * (M_PI / 180.0);
        imu_msg->angular_velocity.y = gyro.y * (M_PI / 180.0);
        imu_msg->angular_velocity.z = gyro.z * (M_PI / 180.0);
        
        // Magnetometer (Tesla)
        mag_msg->header.stamp.sec = 0;
        mag_msg->header.stamp.nanosec = 0;
        rosidl_runtime_c__String__assign(&mag_msg->header.frame_id, "imu_link");
        mag_msg->magnetic_field.x = mag.x * 1e-6;
        mag_msg->magnetic_field.y = mag.y * 1e-6;
        mag_msg->magnetic_field.z = mag.z * 1e-6;
        
        // Publish messages
        RCSOFTCHECK(rcl_publish(&imu_publisher, imu_msg, NULL));
        RCSOFTCHECK(rcl_publish(&mag_publisher, mag_msg, NULL));
    }
}

void micro_ros_task(void *arg) {
    // Initialize Micro-ROS
    allocator = rcl_get_default_allocator();
    RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
    
    // Create node
    RCCHECK(rclc_node_init_default(&node, "esp32_imu_node", "", &support));
    
    // Create publishers
    RCCHECK(rclc_publisher_init_default(
        &imu_publisher,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
        "imu/data_raw"));
        
    RCCHECK(rclc_publisher_init_default(
        &mag_publisher,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, MagneticField),
        "imu/mag"));
    
    // Create timer (20ms = 50Hz)
    const unsigned int timer_timeout = 20;
    RCCHECK(rclc_timer_init_default(
        &timer,
        &support,
        RCL_MS_TO_NS(timer_timeout),
        timer_callback));
    
    // Create executor
    RCCHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
    RCCHECK(rclc_executor_add_timer(&executor, &timer));
    
    // Initialize IMU
    esp_err_t ret = i2c_mpu9250_init(&cal);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize MPU9250");
        vTaskDelete(NULL);
    }
    
    // Initialize messages
    imu_msg = sensor_msgs__msg__Imu__create();
    mag_msg = sensor_msgs__msg__MagneticField__create();
    
    // Initialize covariance matrices
    for (int i = 0; i < 9; i++) {
        imu_msg->linear_acceleration_covariance[i] = 0;
        imu_msg->angular_velocity_covariance[i] = 0;
        mag_msg->magnetic_field_covariance[i] = 0;
    }
    
    // Set diagonal elements (variances)
    imu_msg->linear_acceleration_covariance[0] = 0.01;  // X
    imu_msg->linear_acceleration_covariance[4] = 0.01;  // Y
    imu_msg->linear_acceleration_covariance[8] = 0.01;  // Z
    
    imu_msg->angular_velocity_covariance[0] = 0.01;  // X
    imu_msg->angular_velocity_covariance[4] = 0.01;  // Y
    imu_msg->angular_velocity_covariance[8] = 0.01;  // Z
    
    mag_msg->magnetic_field_covariance[0] = 0.01;  // X
    mag_msg->magnetic_field_covariance[4] = 0.01;  // Y
    mag_msg->magnetic_field_covariance[8] = 0.01;  // Z
    
    ESP_LOGI(TAG, "MPU9250 Micro-ROS node started");
    
    // Main loop
    while (1) {
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100));
        usleep(10000);
    }
    
    // Cleanup (not normally reached)
    sensor_msgs__msg__Imu__destroy(imu_msg);
    sensor_msgs__msg__MagneticField__destroy(mag_msg);
    RCCHECK(rcl_publisher_fini(&imu_publisher, &node));
    RCCHECK(rcl_publisher_fini(&mag_publisher, &node));
    RCCHECK(rcl_node_fini(&node));
    vTaskDelete(NULL);
}

void app_main(void) {
#if defined(RMW_UXRCE_TRANSPORT_CUSTOM)
    rmw_uros_set_custom_transport(
        true,
        (void *) &uart_port,
        esp32_serial_open,
        esp32_serial_close,
        esp32_serial_write,
        esp32_serial_read
    );
#else
#error micro-ROS transports misconfigured
#endif

    // Start Micro-ROS task
    xTaskCreate(micro_ros_task,
        "uros_task",
        16384,  // Need sufficient stack space
        NULL,
        5,      // Priority
        NULL);
}
