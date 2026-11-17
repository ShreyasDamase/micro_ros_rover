#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include <uros_network_interfaces.h>
#include <rcl/rcl.h>
#include <rmw_microros/rmw_microros.h>
#include <rclc/rclc.h>
#include <std_msgs/msg/int32.h>
static const char *TAG = "rover";
#define CHECK(fn) { rcl_ret_t rc = fn; if (rc != RCL_RET_OK) { \
    ESP_LOGE(TAG, "%s failed rc=%d", #fn, (int)rc); vTaskDelete(NULL); } }

static void micro_ros_task(void *arg);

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

    rcl_publisher_t publisher;
    CHECK(rclc_publisher_init_default(&publisher,&node,ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg,Int32),"esp32_counter"
    ));
    std_msgs__msg__Int32 msg;
    msg.data = 0;
    TickType_t last_wake = xTaskGetTickCount();
    while (1) {
        rcl_ret_t rc = rcl_publish(&publisher, &msg,NULL);
        if (rc != RCL_RET_OK)
            ESP_LOGW(TAG, "publish faild rc=%d", (int)rc);
        msg.data++;
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(1000));
    }
}
