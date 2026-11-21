idf_component_register(SRCS "esp32_firmware.c" "motors.c" "oled.c"
        INCLUDE_DIRS "."
        REQUIRES micro_ros_espidf_component
        esp_driver_gpio
        esp_driver_ledc
        esp_driver_i2c
        esp_netif)
