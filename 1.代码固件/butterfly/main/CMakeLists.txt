set(butterfly_sources
                    "butterfly.c" "board.c" "battery_monitor.c" "battery_guard.c" "status_led.c"
                    "imu_mpu6050.c" "imu_calibration.c" "imu_attitude.c"
                    "flight_control.c" "flight_runtime.c" "flight_mixer.c" "flight_pid.c"
                    "flight_stabilizer.c" "wing_motion.c"
                    "servo_pwm.c"
                    "wifi_ap.c" "web_server.c" "remote_state.c")

set(butterfly_include_dirs ".")

# 台架模块仅在启用 BOOT 台架时编译，正式网页固件不链接死代码。
if(CONFIG_BUTTERFLY_ENABLE_SERVO_BENCH)
    list(APPEND butterfly_sources "servo_motion.c" "servo_bench.c")
endif()

# 串口模块暂存于可选目录；关闭时不加入源文件和头文件路径。
if(CONFIG_BUTTERFLY_ENABLE_MOTION_CONSOLE)
    list(APPEND butterfly_sources "../optional/vofa/motion_console.c" "../optional/vofa/vofa_telemetry.c")
    list(APPEND butterfly_include_dirs "../optional/vofa")
endif()

idf_component_register(SRCS ${butterfly_sources}
                    INCLUDE_DIRS ${butterfly_include_dirs}
                    EMBED_TXTFILES "web/index.html"
                    PRIV_REQUIRES esp_driver_gpio esp_driver_i2c esp_driver_ledc esp_adc esp_timer freertos esp_wifi esp_netif esp_event esp_http_server nvs_flash json)
