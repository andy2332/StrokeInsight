#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include "driver/i2c_master.h"
#include "esp_err.h"

typedef struct {
    int16_t accel_x;
    int16_t accel_y;
    int16_t accel_z;
    int16_t temp;
    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;
} mpu60x0_raw_data_t;

typedef struct {
    int32_t gyro_x;
    int32_t gyro_y;
    int32_t gyro_z;
    bool valid;
} mpu60x0_gyro_bias_t;

esp_err_t stroke_mpu60x0_init(i2c_master_bus_handle_t *bus_handle, i2c_master_dev_handle_t *dev_handle);
esp_err_t stroke_mpu60x0_calibrate_gyro(i2c_master_dev_handle_t dev_handle, size_t sample_count, uint32_t sample_interval_ms,
                                        mpu60x0_gyro_bias_t *bias);
esp_err_t stroke_mpu60x0_read_sample(i2c_master_dev_handle_t dev_handle, mpu60x0_raw_data_t *sample);
void stroke_mpu60x0_print_vofa_frame(const mpu60x0_raw_data_t *sample);
esp_err_t stroke_mpu60x0_write_csv_frame(FILE *record_file, const mpu60x0_raw_data_t *sample);
