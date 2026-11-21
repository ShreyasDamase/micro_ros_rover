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
#include "oled.h"
#include "esp_netif.h"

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

/* status for the OLED screen (written by other tasks, only read by display_task) */
static volatile int g_agent = 0;              // 0 = searching, 1 = connected, 2 = lost
static volatile float g_duty_l = 0.0f, g_duty_r = 0.0f;
static volatile bool g_running = false;       // false = failsafe stopped the motors
static void display_task(void *arg);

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

    xTaskCreate(display_task, "display", 4096, NULL, 2, NULL);   // lowest: only for humans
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
    g_agent = 1;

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

    int loops = 0;
    while (1) {
        rclc_executor_spin_some(&executor,RCL_MS_TO_NS(100));
        vTaskDelay(pdMS_TO_TICKS(10));
        if (++loops >= 20) {                   // ~every 2 s: is the Agent still there?
            loops = 0;
            g_agent = (rmw_uros_ping_agent(50, 1) == RMW_RET_OK) ? 1 : 2;
        }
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
            g_running = false;
            g_duty_l = g_duty_r = 0.0f;
        } else {
            float vl = g_v - g_w * TRACK_L / 2.0f;
            float vr = g_v + g_w * TRACK_L / 2.0f;
            float s = fmaxf(fabsf(vl), fabsf(vr)) / V_MAX;
            if (s > 1.0f) {
                vl /= s;
                vr /= s;
            }
            float dl = deadband(vl / V_MAX), dr = deadband(vr / V_MAX);
            motors_set(dl, dr);
            g_duty_l = dl;
            g_duty_r = dr;
            g_running = true;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}


static float deadband(float u) {
    if (fabsf(u) < 0.01f) return 0.0f;
    float m = D_MIN + fabsf(u) * (1.0f - D_MIN);    
    return (u > 0) ? m : -m;
}


/*==========OLED STATUS SCREEN: 3 pages, 2 buttons==============*/
#include "driver/gpio.h"
#define BTN_LEFT  18      // button to GND, internal pull-up -> pressed = 0
#define BTN_RIGHT 19
#define N_PAGES   3

static void draw_page(int page) {
    char s[48];      // oled_text cuts at 21 chars
    const char *agent[] = { "searching", "CONNECTED", "LOST" };
    const char *name[]  = { "STATUS", "DRIVE", "ROS" };
    TickType_t now = xTaskGetTickCount();
    uint32_t up = now / configTICK_RATE_HZ;
    uint32_t age = (now - g_last_cmd) * portTICK_PERIOD_MS;

    oled_clear();
    snprintf(s, sizeof s, "<%-6s %d/%d >  %s", name[page], page + 1, N_PAGES, g_running ? " RUN" : "STOP");
    oled_text(0, s);
    oled_text(1, "---------------------");

    if (page == 0) {                                   /* STATUS */
        esp_netif_ip_info_t ip = {0};
        esp_netif_t *n = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
        if (n) esp_netif_get_ip_info(n, &ip);
        snprintf(s, sizeof s, "IP    " IPSTR, IP2STR(&ip.ip));      oled_text(2, s);
        snprintf(s, sizeof s, "Agent %s", agent[g_agent]);         oled_text(3, s);
        snprintf(s, sizeof s, "Motor %s", g_running ? "driving" : "STOP failsafe");
        oled_text(4, s);
        snprintf(s, sizeof s, "Up    %02lu:%02lu:%02lu", (unsigned long)(up / 3600),
                 (unsigned long)(up / 60 % 60), (unsigned long)(up % 60));
        oled_text(6, s);
    } else if (page == 1) {                            /* DRIVE */
        snprintf(s, sizeof s, "v  %+5.2f m/s", g_v);                 oled_text(2, s);
        snprintf(s, sizeof s, "w  %+5.2f rad/s", g_w);               oled_text(3, s);
        snprintf(s, sizeof s, "Left  power %+4d%%", (int)(g_duty_l * 100)); oled_text(5, s);
        snprintf(s, sizeof s, "Right power %+4d%%", (int)(g_duty_r * 100)); oled_text(6, s);
        if (g_last_cmd == 0)  snprintf(s, sizeof s, "cmd_vel none yet");
        else if (age > 9999)  snprintf(s, sizeof s, "cmd_vel >10 s ago");
        else                  snprintf(s, sizeof s, "cmd_vel %4lu ms ago", (unsigned long)age);
        oled_text(7, s);
    } else {                                           /* ROS */
        oled_text(2, "node  rover_node");
        oled_text(3, "sub   /cmd_vel");
        oled_text(4, "pub   /esp32_counter");
        snprintf(s, sizeof s, "count %ld", (long)counter_msgs.data);  oled_text(5, s);
        snprintf(s, sizeof s, "Agent %s", agent[g_agent]);           oled_text(7, s);
    }
    oled_flush();
}

static void display_task(void *arg) {
    if (!oled_init()) { vTaskDelete(NULL); }   // no screen -> robot still works

    gpio_config_t io = {
        .pin_bit_mask = (1ULL << BTN_LEFT) | (1ULL << BTN_RIGHT),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&io);

    int page = 0, last_l = 1, last_r = 1, tick = 0;
    while (1) {
        int l = gpio_get_level(BTN_LEFT), r = gpio_get_level(BTN_RIGHT);
        bool changed = false;
        if (last_l == 1 && l == 0) { page = (page + N_PAGES - 1) % N_PAGES; changed = true; }  // press edge
        if (last_r == 1 && r == 0) { page = (page + 1) % N_PAGES; changed = true; }
        last_l = l; last_r = r;

        if (changed || ++tick >= 10) {          // redraw on press, else every 200 ms
            tick = 0;
            draw_page(page);
        }
        vTaskDelay(pdMS_TO_TICKS(20));          // 20 ms poll = also debounces the button
    }
}
