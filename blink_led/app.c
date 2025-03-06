#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <std_msgs/msg/bool.h>
#include <stdio.h>
#include <unistd.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"

#define LED_PIN GPIO_NUM_2  // Onboard LED for ESP32-WROOM

#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if ((temp_rc != RCL_RET_OK)) { printf("Erreur ligne %d: %d\n", __LINE__, (int)temp_rc); return; }}

rcl_publisher_t led_publisher;
std_msgs__msg__Bool led_msg;

void timer_callback(rcl_timer_t *timer, int64_t last_call_time) {
    static bool led_state = false;    
    if (timer != NULL) {
        // Toggle LED state
        led_state = !led_state;
        gpio_set_level(LED_PIN, led_state);        

        // Publish LED state
        led_msg.data = led_state;
        rcl_publish(&led_publisher, &led_msg, NULL);        
        printf("LED %s\n", led_state ? "ON" : "OFF");
    }
}

void appMain(void *arg) {
    rcl_allocator_t allocator = rcl_get_default_allocator();
    rclc_support_t support;    

    // Initialize micro-ROS
    RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));    

    // Create ROS 2 node
    rcl_node_t node;
    RCCHECK(rclc_node_init_default(&node, "esp32_led_node", "", &support));    

    // Create publisher for LED state
    RCCHECK(rclc_publisher_init_default(
        &led_publisher, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), "/led_state"));    

    // Create timer (trigger every 1000 ms)
    rcl_timer_t timer;
    RCCHECK(rclc_timer_init_default(&timer, &support, RCL_MS_TO_NS(1000), timer_callback));    

    // Create executor
    rclc_executor_t executor;
    RCCHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
    RCCHECK(rclc_executor_add_timer(&executor, &timer));    

    // Configure GPIO for LED
    gpio_reset_pin(LED_PIN);
    gpio_set_direction(LED_PIN, GPIO_MODE_OUTPUT);    

    // Main loop
    while (1) {
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));  // Execute callbacks every 10 ms
        usleep(10000);  // Sleep for 10 ms
    }    

    // Clean up resources after exiting the loop
    rcl_publisher_fini(&led_publisher, &node);
    rcl_node_fini(&node);
}
