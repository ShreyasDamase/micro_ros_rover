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
#include <geometry_msgs/msg/twist.h>
#include "motors.h"
#include <math.h>

#define TRACK_L 0.165f
#define V_MAX 0.75f
#define D_MIN 0.36f

#define CMD_TIMEOUT_MS 500
#define CHECK(fn) { rcl_ret_t rc = fn; if (rc != RCL_RET_OK) { \
    ESP_LOGE(TAG, "%s failed rc=%d", #fn, (int)rc); vTaskDelete(NULL); } }
static const char *TAG = "rover";
static rcl_publisher_t publisher;
static std_msgs__msg__Int32 counter_msgs;
static geometry_msgs__msg__Twist cmd_msg;
static volatile float g_v = 0.0f, g_w = 0.0f;
static volatile TickType_t g_last_cmd = 0;

static float deadband(float u);

static void control_task(void *arg);

static void cmd_vel_cb(const void *msgin);


static void micro_ros_task(void *arg);

static void timer_cb(rcl_timer_t *timer, int64_t last_call_time, uintptr_t arg);

/*==========APP MAIN==============*/
void app_main(void) {
    motors_init();
    ESP_ERROR_CHECK(uros_network_interface_initialize());
    xTaskCreate(micro_ros_task, "uros_task", 16000,NULL, 5,NULL);

    xTaskCreate(control_task, "control", 4096,NULL, 6,NULL);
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
    rcl_subscription_t cmd_sub;
    CHECK(rclc_subscription_init_default(&cmd_sub,&node,ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs,msg,Twist),"cmd_vel"))
    rclc_executor_t executor = rclc_executor_get_zero_initialized_executor();


    CHECK(rclc_executor_init(&executor,&suppot.context,2,&allocator));
    CHECK(rclc_executor_add_timer(&executor,&timer));
    CHECK(rclc_executor_add_subscription(&executor,&cmd_sub,&cmd_msg,&cmd_vel_cb,ON_NEW_DATA));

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


static void cmd_vel_cb(const void *msgin) {
    const geometry_msgs__msg__Twist *m = (const geometry_msgs__msg__Twist *) msgin;
    g_v = m->linear.x;
    g_w = m->angular.z;
    g_last_cmd = xTaskGetTickCount();

    ESP_LOGI(TAG, "cmd_vel:linear.x=%.2f angular.z=%.2f", m->linear.x, m->angular.z);
}


static void control_task(void *arg) {
    while (1) {
        if (xTaskGetTickCount() - g_last_cmd > pdMS_TO_TICKS(CMD_TIMEOUT_MS)) {
            motors_stop();
        } else {
            float vl = g_v - g_w * TRACK_L / 2.0f;
            float vr = g_v + g_w * TRACK_L / 2.0f;
            float s = fmaxf(fabsf(vl), fabsf(vr)) / V_MAX;
            if (s > 1.0f) {
                vl /= s;
                vr /= s;
            }
            motors_set(deadband(vl / V_MAX), deadband(vr / V_MAX));
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}


static float deadband(float u) {
    if (fabsf(u) < 0.01f) return 0.0f;
    float m = D_MIN + fabsf(u) * (1.0f - D_MIN);
    return (u > 0) ? m : -m;
}
