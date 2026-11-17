#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include <uros_network_interfaces.h>
#include <rcl/rcl.h>
#include <rmw_microros/rmw_microros.h>
#include <rclc/rclc.h>
#include <std_msgs/msg/int32.h>

#include <rclc/executor.h>


static const char *TAG = "rover";
static rcl_publisher_t publisher;
static std_msgs__msg__Int32 counter_msgs;
#define CHECK(fn) { rcl_ret_t rc = fn; if (rc != RCL_RET_OK) { \
    ESP_LOGE(TAG, "%s failed rc=%d", #fn, (int)rc); vTaskDelete(NULL); } }

static void micro_ros_task(void *arg);

static void timer_cb(rcl_timer_t *timer, int64_t last_call_time, uintptr_t arg);

void app_main(void) {
    ESP_ERROR_CHECK(uros_network_interface_initialize());
    xTaskCreate(micro_ros_task, "uros_task", 16000,NULL, 5,NULL);
}

static void micro_ros_task(void *arg) {
    rcl_allocator_t allocator = rcl_get_default_allocator();

    rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
    CHECK(rcl_init_options_init(&init_options, allocator));

    rmw_init_options_t *rmw_options = rcl_init_options_get_rmw_init_options(&init_options);
    CHECK(rmw_uros_options_set_udp_address(CONFIG_MICRO_ROS_AGENT_IP,CONFIG_MICRO_ROS_AGENT_PORT, rmw_options));
    while (rmw_uros_ping_agent_options(1000, 1, rmw_options) != RMW_RET_OK) {
        ESP_LOGW(TAG, "Agent not reachable,retrying...");
    }
    ESP_LOGI(TAG, "Agent reachable.");

    rclc_support_t suppot;
    CHECK(rclc_support_init_with_options(&suppot,0,NULL,&init_options,&allocator));
    rcl_node_t node;
    CHECK(rclc_node_init_default(&node,"rover_node","",&suppot));
    ESP_LOGI(TAG, "Node created");

    CHECK(rclc_publisher_init_default(&publisher,&node,ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg,Int32),"esp32_counter"
    ));
    rcl_timer_t timer;
    CHECK(rclc_timer_init_default2(&timer,&suppot,RCL_MS_TO_NS(1000),timer_cb,true));
    rclc_executor_t executor = rclc_executor_get_zero_initialized_executor();
    CHECK(rclc_executor_init(&executor,&suppot.context,1,&allocator));
    CHECK(rclc_executor_add_timer(&executor,&timer));

    while (1) {
        rclc_executor_spin_some(&executor,RCL_MS_TO_NS(100));
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

static void timer_cb(rcl_timer_t *timer, int64_t last_call_time, uintptr_t arg) {
    if (timer == NULL) return;
    rcl_ret_t rc = rcl_publish(&publisher, &counter_msgs,NULL);
    if (rc != RCL_RET_OK)
        ESP_LOGW(TAG, "published failed rc=%d", (int)rc);
    counter_msgs.data++;
}
