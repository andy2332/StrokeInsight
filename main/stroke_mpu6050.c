#include "stroke_mpu6050.h"

#include <inttypes.h>
#include <stdbool.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_check.h"
#include "esp_log.h"

#define EXAMPLE_MPU_I2C_TIMEOUT_MS 1000
#define EXAMPLE_MPU60X0_WHO_AM_I_REG     0x75
#define EXAMPLE_MPU60X0_PWR_MGMT_1_REG   0x6B
#define EXAMPLE_MPU60X0_ACCEL_CONFIG_REG 0x1C
#define EXAMPLE_MPU60X0_ACCEL_XOUT_H_REG 0x3B
#define EXAMPLE_MPU60X0_ACCEL_SCALE_LSB_PER_G 4096.0f
#define EXAMPLE_MPU60X0_GYRO_SCALE_LSB_PER_DPS 131.0f

static const char *TAG = "stroke_mpu6050";
static mpu60x0_gyro_bias_t s_gyro_bias = {0};

static esp_err_t s_mpu60x0_read_reg(i2c_master_dev_handle_t dev_handle, uint8_t reg_addr, uint8_t *data, size_t len)
{
    return i2c_master_transmit_receive(dev_handle, &reg_addr, 1, data, len, EXAMPLE_MPU_I2C_TIMEOUT_MS);
}

static esp_err_t s_mpu60x0_write_reg(i2c_master_dev_handle_t dev_handle, uint8_t reg_addr, uint8_t data)
{
    uint8_t write_buf[] = {reg_addr, data};
    return i2c_master_transmit(dev_handle, write_buf, sizeof(write_buf), EXAMPLE_MPU_I2C_TIMEOUT_MS);
}

static int16_t s_clamp_i32_to_i16(int32_t value)
{
    if (value > INT16_MAX) {
        return INT16_MAX;
    }
    if (value < INT16_MIN) {
        return INT16_MIN;
    }
    return (int16_t)value;
}

static esp_err_t s_mpu60x0_read_sample_raw(i2c_master_dev_handle_t dev_handle, mpu60x0_raw_data_t *sample)
{
    uint8_t raw_data[14];
    ESP_RETURN_ON_ERROR(s_mpu60x0_read_reg(dev_handle, EXAMPLE_MPU60X0_ACCEL_XOUT_H_REG, raw_data, sizeof(raw_data)),
                        TAG, "Failed to read MPU60x0 sample");

    sample->accel_x = (int16_t)((raw_data[0] << 8) | raw_data[1]);
    sample->accel_y = (int16_t)((raw_data[2] << 8) | raw_data[3]);
    sample->accel_z = (int16_t)((raw_data[4] << 8) | raw_data[5]);
    sample->temp = (int16_t)((raw_data[6] << 8) | raw_data[7]);
    sample->gyro_x = (int16_t)((raw_data[8] << 8) | raw_data[9]);
    sample->gyro_y = (int16_t)((raw_data[10] << 8) | raw_data[11]);
    sample->gyro_z = (int16_t)((raw_data[12] << 8) | raw_data[13]);
    return ESP_OK;
}

esp_err_t stroke_mpu60x0_init(i2c_master_bus_handle_t *bus_handle, i2c_master_dev_handle_t *dev_handle)
{
    esp_err_t ret;
    i2c_master_bus_config_t bus_config = {
        .i2c_port = CONFIG_EXAMPLE_MPU60X0_I2C_PORT,
        .sda_io_num = CONFIG_EXAMPLE_MPU60X0_PIN_SDA,
        .scl_io_num = CONFIG_EXAMPLE_MPU60X0_PIN_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ret = i2c_new_master_bus(&bus_config, bus_handle);
    ESP_RETURN_ON_ERROR(ret, TAG, "Failed to create I2C bus");

    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = CONFIG_EXAMPLE_MPU60X0_I2C_ADDR,
        .scl_speed_hz = CONFIG_EXAMPLE_MPU60X0_I2C_FREQ_HZ,
    };
    ret = i2c_master_bus_add_device(*bus_handle, &dev_config, dev_handle);
    if (ret != ESP_OK) {
        goto err;
    }

    uint8_t who_am_i = 0;
    ret = s_mpu60x0_read_reg(*dev_handle, EXAMPLE_MPU60X0_WHO_AM_I_REG, &who_am_i, 1);
    if (ret != ESP_OK) {
        goto err;
    }
    ESP_LOGI(TAG, "MPU60x0 WHO_AM_I: 0x%02x", who_am_i);

    ret = s_mpu60x0_write_reg(*dev_handle, EXAMPLE_MPU60X0_PWR_MGMT_1_REG, 0x00);
    if (ret != ESP_OK) {
        goto err;
    }

    ret = s_mpu60x0_write_reg(*dev_handle, EXAMPLE_MPU60X0_ACCEL_CONFIG_REG, 0x10);
    if (ret != ESP_OK) {
        goto err;
    }

    vTaskDelay(pdMS_TO_TICKS(100));
    return ESP_OK;

err:
    if (*dev_handle != NULL) {
        i2c_master_bus_rm_device(*dev_handle);
        *dev_handle = NULL;
    }
    if (*bus_handle != NULL) {
        i2c_del_master_bus(*bus_handle);
        *bus_handle = NULL;
    }
    ESP_LOGE(TAG, "Failed to initialize MPU60x0 (%s)", esp_err_to_name(ret));
    return ret;
}

esp_err_t stroke_mpu60x0_calibrate_gyro(i2c_master_dev_handle_t dev_handle, size_t sample_count, uint32_t sample_interval_ms,
                                        mpu60x0_gyro_bias_t *bias)
{
    if (sample_count == 0 || bias == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    int64_t sum_x = 0;
    int64_t sum_y = 0;
    int64_t sum_z = 0;
    mpu60x0_raw_data_t sample = {0};

    for (size_t i = 0; i < sample_count; ++i) {
        esp_err_t ret = s_mpu60x0_read_sample_raw(dev_handle, &sample);
        if (ret != ESP_OK) {
            return ret;
        }
        sum_x += sample.gyro_x;
        sum_y += sample.gyro_y;
        sum_z += sample.gyro_z;
        vTaskDelay(pdMS_TO_TICKS(sample_interval_ms));
    }

    bias->gyro_x = (int32_t)(sum_x / (int64_t)sample_count);
    bias->gyro_y = (int32_t)(sum_y / (int64_t)sample_count);
    bias->gyro_z = (int32_t)(sum_z / (int64_t)sample_count);
    bias->valid = true;
    s_gyro_bias = *bias;

    ESP_LOGW(TAG, "Gyro bias calibrated: x=%" PRId32 " y=%" PRId32 " z=%" PRId32,
             bias->gyro_x, bias->gyro_y, bias->gyro_z);
    return ESP_OK;
}

esp_err_t stroke_mpu60x0_read_sample(i2c_master_dev_handle_t dev_handle, mpu60x0_raw_data_t *sample)
{
    ESP_RETURN_ON_ERROR(s_mpu60x0_read_sample_raw(dev_handle, sample), TAG, "Failed to read MPU60x0 sample");
    if (s_gyro_bias.valid) {
        sample->gyro_x = s_clamp_i32_to_i16((int32_t)sample->gyro_x - s_gyro_bias.gyro_x);
        sample->gyro_y = s_clamp_i32_to_i16((int32_t)sample->gyro_y - s_gyro_bias.gyro_y);
        sample->gyro_z = s_clamp_i32_to_i16((int32_t)sample->gyro_z - s_gyro_bias.gyro_z);
    }
    return ESP_OK;
}

void stroke_mpu60x0_print_vofa_frame(const mpu60x0_raw_data_t *sample)
{
    float ax = (float)sample->accel_x / EXAMPLE_MPU60X0_ACCEL_SCALE_LSB_PER_G;
    float ay = (float)sample->accel_y / EXAMPLE_MPU60X0_ACCEL_SCALE_LSB_PER_G;
    float az = (float)sample->accel_z / EXAMPLE_MPU60X0_ACCEL_SCALE_LSB_PER_G;
    float gx = (float)sample->gyro_x / EXAMPLE_MPU60X0_GYRO_SCALE_LSB_PER_DPS;
    float gy = (float)sample->gyro_y / EXAMPLE_MPU60X0_GYRO_SCALE_LSB_PER_DPS;
    float gz = (float)sample->gyro_z / EXAMPLE_MPU60X0_GYRO_SCALE_LSB_PER_DPS;

    printf("d:%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n", ax, ay, az, gx, gy, gz);
}

esp_err_t stroke_mpu60x0_write_csv_frame(FILE *record_file, const mpu60x0_raw_data_t *sample)
{
    float ax = (float)sample->accel_x / EXAMPLE_MPU60X0_ACCEL_SCALE_LSB_PER_G;
    float ay = (float)sample->accel_y / EXAMPLE_MPU60X0_ACCEL_SCALE_LSB_PER_G;
    float az = (float)sample->accel_z / EXAMPLE_MPU60X0_ACCEL_SCALE_LSB_PER_G;
    float gx = (float)sample->gyro_x / EXAMPLE_MPU60X0_GYRO_SCALE_LSB_PER_DPS;
    float gy = (float)sample->gyro_y / EXAMPLE_MPU60X0_GYRO_SCALE_LSB_PER_DPS;
    float gz = (float)sample->gyro_z / EXAMPLE_MPU60X0_GYRO_SCALE_LSB_PER_DPS;

    if (fprintf(record_file, "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n", ax, ay, az, gx, gy, gz) < 0) {
        return ESP_FAIL;
    }
    return ESP_OK;
}
