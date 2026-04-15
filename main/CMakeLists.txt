set(srcs
    "sd_card_example_main.c"
    "led_strip_encoder.c"
    "stroke_capture.c"
    "stroke_led.c"
    "stroke_mpu6050.c")

idf_component_register(SRCS ${srcs}
                       INCLUDE_DIRS "."
                       REQUIRES fatfs sd_card esp_driver_i2c esp_driver_rmt
                       WHOLE_ARCHIVE)

if(NOT CONFIG_SOC_SDMMC_HOST_SUPPORTED)
    fail_at_build_time(sdmmc ""
                             "Only ESP32 and ESP32-S3 targets are supported."
                             "Please refer README.md for more details")
endif()
