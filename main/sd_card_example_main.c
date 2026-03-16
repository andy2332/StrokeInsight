/* SD card and FAT filesystem example.
   This example code is in the Public Domain (or CC0 licensed, at your option.)

   Unless required by applicable law or agreed to in writing, this
   software is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
   CONDITIONS OF ANY KIND, either express or implied.
*/

// This example uses SDMMC peripheral to communicate with SD card.

#include <dirent.h>
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "driver/sdmmc_host.h"
#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "driver/rmt_tx.h"
#include "led_strip_encoder.h"
#include "sd_test_io.h"
#if SOC_SDMMC_IO_POWER_EXTERNAL
#include "sd_pwr_ctrl_by_on_chip_ldo.h"
#endif

#define EXAMPLE_MPU_I2C_TIMEOUT_MS 1000
#define EXAMPLE_MPU_SAMPLE_INTERVAL_MS 20
#define EXAMPLE_BUTTON_GPIO GPIO_NUM_20
#define EXAMPLE_BUTTON_POLL_INTERVAL_MS 10
#define EXAMPLE_BUTTON_DEBOUNCE_MS 30
#define EXAMPLE_BUTTON_DOUBLE_CLICK_MS 300
#define EXAMPLE_RECORD_FILE_FMT MOUNT_POINT"/%04d.csv"
#define EXAMPLE_RECORD_PATH_LEN 32
#define EXAMPLE_RANGE_PATH_LEN 40
#define EXAMPLE_SWING_START_GYRO_DPS 80.0f
#define EXAMPLE_SWING_END_GYRO_DPS 40.0f
#define EXAMPLE_SWING_START_CONSECUTIVE 3
#define EXAMPLE_SWING_END_CONSECUTIVE 5
#define EXAMPLE_WS2812_RESOLUTION_HZ 10000000
#define EXAMPLE_RECORD_LED_BRIGHTNESS 255
#define EXAMPLE_RECORD_LED_SELF_TEST_MS 300

#ifndef CONFIG_EXAMPLE_RECORD_LED_GPIO
#define CONFIG_EXAMPLE_RECORD_LED_GPIO 48
#endif

#ifndef CONFIG_EXAMPLE_RECORD_LED_ACTIVE_LEVEL
#define CONFIG_EXAMPLE_RECORD_LED_ACTIVE_LEVEL 1
#endif

#if CONFIG_EXAMPLE_ENABLE_MPU60X0
#define EXAMPLE_MPU60X0_WHO_AM_I_REG     0x75
#define EXAMPLE_MPU60X0_PWR_MGMT_1_REG   0x6B
#define EXAMPLE_MPU60X0_ACCEL_XOUT_H_REG 0x3B
#endif

static const char *TAG = "example";

#define MOUNT_POINT "/sdcard"
#define EXAMPLE_IS_UHS1    (CONFIG_EXAMPLE_SDMMC_SPEED_UHS_I_SDR50 || CONFIG_EXAMPLE_SDMMC_SPEED_UHS_I_DDR50 || CONFIG_EXAMPLE_SDMMC_SPEED_UHS_I_SDR104)

#ifdef CONFIG_EXAMPLE_DEBUG_PIN_CONNECTIONS
const char* names[] = {"CLK", "CMD", "D0", "D1", "D2", "D3"};
const int pins[] = {CONFIG_EXAMPLE_PIN_CLK,
                    CONFIG_EXAMPLE_PIN_CMD,
                    CONFIG_EXAMPLE_PIN_D0
                    #ifdef CONFIG_EXAMPLE_SDMMC_BUS_WIDTH_4
                    ,CONFIG_EXAMPLE_PIN_D1,
                    CONFIG_EXAMPLE_PIN_D2,
                    CONFIG_EXAMPLE_PIN_D3
                    #endif
                    };

const int pin_count = sizeof(pins)/sizeof(pins[0]);

#if CONFIG_EXAMPLE_ENABLE_ADC_FEATURE
const int adc_channels[] = {CONFIG_EXAMPLE_ADC_PIN_CLK,
                            CONFIG_EXAMPLE_ADC_PIN_CMD,
                            CONFIG_EXAMPLE_ADC_PIN_D0
                            #ifdef CONFIG_EXAMPLE_SDMMC_BUS_WIDTH_4
                            ,CONFIG_EXAMPLE_ADC_PIN_D1,
                            CONFIG_EXAMPLE_ADC_PIN_D2,
                            CONFIG_EXAMPLE_ADC_PIN_D3
                            #endif
                            };
#endif //CONFIG_EXAMPLE_ENABLE_ADC_FEATURE

pin_configuration_t config = {
    .names = names,
    .pins = pins,
#if CONFIG_EXAMPLE_ENABLE_ADC_FEATURE
    .adc_channels = adc_channels,
#endif
};
#endif //CONFIG_EXAMPLE_DEBUG_PIN_CONNECTIONS

#if CONFIG_EXAMPLE_ENABLE_MPU60X0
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
    bool in_range;
    bool range_found;
    uint32_t sample_index;
    uint32_t start_index;
    uint32_t end_index;
    uint32_t peak_index;
    float peak_gyro_mag;
    uint32_t above_threshold_count;
    uint32_t below_threshold_count;
} swing_range_detector_t;

static esp_err_t s_mpu60x0_read_reg(i2c_master_dev_handle_t dev_handle, uint8_t reg_addr, uint8_t *data, size_t len)
{
    return i2c_master_transmit_receive(dev_handle, &reg_addr, 1, data, len, EXAMPLE_MPU_I2C_TIMEOUT_MS);
}

static esp_err_t s_mpu60x0_write_reg(i2c_master_dev_handle_t dev_handle, uint8_t reg_addr, uint8_t data)
{
    uint8_t write_buf[] = {reg_addr, data};
    return i2c_master_transmit(dev_handle, write_buf, sizeof(write_buf), EXAMPLE_MPU_I2C_TIMEOUT_MS);
}

static esp_err_t s_mpu60x0_init(i2c_master_bus_handle_t *bus_handle, i2c_master_dev_handle_t *dev_handle)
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

static esp_err_t s_mpu60x0_read_sample(i2c_master_dev_handle_t dev_handle, mpu60x0_raw_data_t *sample)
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

static void s_mpu60x0_print_vofa_frame(const mpu60x0_raw_data_t *sample)
{
    float ax = (float)sample->accel_x / 16384.0f;
    float ay = (float)sample->accel_y / 16384.0f;
    float az = (float)sample->accel_z / 16384.0f;
    float gx = (float)sample->gyro_x / 131.0f;
    float gy = (float)sample->gyro_y / 131.0f;
    float gz = (float)sample->gyro_z / 131.0f;

    // FireWater protocol: one CSV frame per line for VOFA+
    printf("d:%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n", ax, ay, az, gx, gy, gz);
}

static int s_find_max_record_index(const char *mount_point)
{
    DIR *dir = opendir(mount_point);
    if (dir == NULL) {
        return 0;
    }

    int max_index = 0;
    struct dirent *entry = NULL;
    while ((entry = readdir(dir)) != NULL) {
        int index = 0;
        if (sscanf(entry->d_name, "%4d.csv", &index) == 1 && index > max_index) {
            max_index = index;
        }
    }

    closedir(dir);
    return max_index;
}

static esp_err_t s_create_placeholder_file(int placeholder_index)
{
    char placeholder_path[EXAMPLE_RECORD_PATH_LEN];
    snprintf(placeholder_path, sizeof(placeholder_path), EXAMPLE_RECORD_FILE_FMT, placeholder_index);

    FILE *placeholder_file = fopen(placeholder_path, "w");
    if (placeholder_file == NULL) {
        return ESP_FAIL;
    }

    fprintf(placeholder_file, "placeholder\n");
    fclose(placeholder_file);
    return ESP_OK;
}

static esp_err_t s_mpu60x0_write_csv_frame(FILE *record_file, const mpu60x0_raw_data_t *sample)
{
    float ax = (float)sample->accel_x / 16384.0f;
    float ay = (float)sample->accel_y / 16384.0f;
    float az = (float)sample->accel_z / 16384.0f;
    float gx = (float)sample->gyro_x / 131.0f;
    float gy = (float)sample->gyro_y / 131.0f;
    float gz = (float)sample->gyro_z / 131.0f;

    if (fprintf(record_file, "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n", ax, ay, az, gx, gy, gz) < 0) {
        return ESP_FAIL;
    }
    return ESP_OK;
}

static void s_swing_range_detector_reset(swing_range_detector_t *detector)
{
    detector->in_range = false;
    detector->range_found = false;
    detector->sample_index = 0;
    detector->start_index = 0;
    detector->end_index = 0;
    detector->peak_index = 0;
    detector->peak_gyro_mag = 0;
    detector->above_threshold_count = 0;
    detector->below_threshold_count = 0;
}

static void s_swing_range_detector_update(swing_range_detector_t *detector, const mpu60x0_raw_data_t *sample)
{
    float gx = (float)sample->gyro_x / 131.0f;
    float gy = (float)sample->gyro_y / 131.0f;
    float gz = (float)sample->gyro_z / 131.0f;
    float gyro_mag = sqrtf((gx * gx) + (gy * gy) + (gz * gz));

    detector->sample_index++;

    if (!detector->in_range) {
        if (gyro_mag >= EXAMPLE_SWING_START_GYRO_DPS) {
            detector->above_threshold_count++;
            if (detector->above_threshold_count >= EXAMPLE_SWING_START_CONSECUTIVE) {
                detector->in_range = true;
                detector->range_found = true;
                detector->start_index = detector->sample_index - EXAMPLE_SWING_START_CONSECUTIVE + 1;
                detector->peak_index = detector->sample_index;
                detector->peak_gyro_mag = gyro_mag;
                detector->below_threshold_count = 0;
            }
        } else {
            detector->above_threshold_count = 0;
        }
        return;
    }

    if (gyro_mag > detector->peak_gyro_mag) {
        detector->peak_gyro_mag = gyro_mag;
        detector->peak_index = detector->sample_index;
    }

    if (gyro_mag <= EXAMPLE_SWING_END_GYRO_DPS) {
        detector->below_threshold_count++;
        if (detector->below_threshold_count >= EXAMPLE_SWING_END_CONSECUTIVE) {
            detector->end_index = detector->sample_index - EXAMPLE_SWING_END_CONSECUTIVE + 1;
            detector->in_range = false;
            detector->above_threshold_count = 0;
        }
    } else {
        detector->below_threshold_count = 0;
    }
}

static esp_err_t s_write_swing_range_file(const char *record_path, const swing_range_detector_t *detector)
{
    char range_path[EXAMPLE_RANGE_PATH_LEN];
    if (snprintf(range_path, sizeof(range_path), "%s.range.txt", record_path) >= (int)sizeof(range_path)) {
        return ESP_ERR_INVALID_SIZE;
    }

    FILE *range_file = fopen(range_path, "w");
    if (range_file == NULL) {
        return ESP_FAIL;
    }

    if (!detector->range_found) {
        fprintf(range_file, "range_found=0\n");
    } else {
        uint32_t end_index = detector->end_index;
        if (end_index == 0) {
            end_index = detector->sample_index;
        }
        fprintf(range_file,
                "range_found=1\nstart_sample=%" PRIu32 "\nend_sample=%" PRIu32 "\npeak_sample=%" PRIu32 "\npeak_gyro_mag_dps=%.3f\n",
                detector->start_index, end_index, detector->peak_index, detector->peak_gyro_mag);
    }

    fclose(range_file);
    return ESP_OK;
}

static esp_err_t s_button_init(void)
{
    const gpio_config_t io_conf = {
        .pin_bit_mask = 1ULL << EXAMPLE_BUTTON_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    return gpio_config(&io_conf);
}

static esp_err_t s_record_led_init(rmt_channel_handle_t *led_chan, rmt_encoder_handle_t *led_encoder)
{
    rmt_tx_channel_config_t tx_chan_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .gpio_num = CONFIG_EXAMPLE_RECORD_LED_GPIO,
        .mem_block_symbols = 64,
        .resolution_hz = EXAMPLE_WS2812_RESOLUTION_HZ,
        .trans_queue_depth = 4,
    };
    ESP_RETURN_ON_ERROR(rmt_new_tx_channel(&tx_chan_config, led_chan), TAG, "create WS2812 TX channel failed");

    const led_strip_encoder_config_t encoder_config = {
        .resolution = EXAMPLE_WS2812_RESOLUTION_HZ,
    };
    esp_err_t ret = rmt_new_led_strip_encoder(&encoder_config, led_encoder);
    if (ret != ESP_OK) {
        return ret;
    }
    ESP_RETURN_ON_ERROR(rmt_enable(*led_chan), TAG, "enable WS2812 TX channel failed");
    return ESP_OK;
}

static void s_record_led_set(rmt_channel_handle_t led_chan, rmt_encoder_handle_t led_encoder, bool enabled)
{
    if (led_chan == NULL || led_encoder == NULL) {
        return;
    }
    uint8_t pixel_data[3] = {0, 0, 0};
    rmt_transmit_config_t tx_config = {
        .loop_count = 0,
    };
    if (enabled) {
        pixel_data[2] = EXAMPLE_RECORD_LED_BRIGHTNESS;
    }
    rmt_transmit(led_chan, led_encoder, pixel_data, sizeof(pixel_data), &tx_config);
    rmt_tx_wait_all_done(led_chan, portMAX_DELAY);
}

static void s_record_led_show_color(rmt_channel_handle_t led_chan, rmt_encoder_handle_t led_encoder, uint8_t red, uint8_t green, uint8_t blue)
{
    if (led_chan == NULL || led_encoder == NULL) {
        return;
    }
    uint8_t pixel_data[3] = {green, blue, red};
    rmt_transmit_config_t tx_config = {
        .loop_count = 0,
    };
    rmt_transmit(led_chan, led_encoder, pixel_data, sizeof(pixel_data), &tx_config);
    rmt_tx_wait_all_done(led_chan, portMAX_DELAY);
}

static void s_record_led_self_test(rmt_channel_handle_t led_chan, rmt_encoder_handle_t led_encoder)
{
    s_record_led_show_color(led_chan, led_encoder, EXAMPLE_RECORD_LED_BRIGHTNESS, 0, 0);
    vTaskDelay(pdMS_TO_TICKS(EXAMPLE_RECORD_LED_SELF_TEST_MS));
    s_record_led_show_color(led_chan, led_encoder, 0, EXAMPLE_RECORD_LED_BRIGHTNESS, 0);
    vTaskDelay(pdMS_TO_TICKS(EXAMPLE_RECORD_LED_SELF_TEST_MS));
    s_record_led_show_color(led_chan, led_encoder, 0, 0, EXAMPLE_RECORD_LED_BRIGHTNESS);
    vTaskDelay(pdMS_TO_TICKS(EXAMPLE_RECORD_LED_SELF_TEST_MS));
    s_record_led_set(led_chan, led_encoder, false);
}
#endif

#if CONFIG_EXAMPLE_PIN_CARD_POWER_RESET
static esp_err_t s_example_reset_card_power(void)
{
    esp_err_t ret = ESP_FAIL;
    gpio_config_t io_conf = {
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = (1ULL<<CONFIG_EXAMPLE_PIN_CARD_POWER_RESET),
    };
    ret = gpio_config(&io_conf);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to config GPIO");
        return ret;
    }

    ret = gpio_set_level(CONFIG_EXAMPLE_PIN_CARD_POWER_RESET, 1);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set GPIO level");
        return ret;
    }

    vTaskDelay(100 / portTICK_PERIOD_MS);

    ret = gpio_set_level(CONFIG_EXAMPLE_PIN_CARD_POWER_RESET, 0);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set GPIO level");
        return ret;
    }

    return ESP_OK;
}
#endif // CONFIG_EXAMPLE_PIN_CARD_POWER_RESET

void app_main(void)
{
    esp_err_t ret;
#if CONFIG_EXAMPLE_ENABLE_MPU60X0
    i2c_master_bus_handle_t i2c_bus_handle = NULL;
    i2c_master_dev_handle_t mpu_dev_handle = NULL;
    rmt_channel_handle_t record_led_chan = NULL;
    rmt_encoder_handle_t record_led_encoder = NULL;
    FILE *record_file = NULL;
    char current_record_path[EXAMPLE_RECORD_PATH_LEN] = {0};
    int record_index = 0;
    swing_range_detector_t swing_detector = {0};
#endif
    esp_log_level_set("*", ESP_LOG_WARN);
    esp_log_level_set(TAG, ESP_LOG_ERROR);

#if CONFIG_EXAMPLE_ENABLE_MPU60X0
    ret = s_record_led_init(&record_led_chan, &record_led_encoder);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Record LED init failed (%s)", esp_err_to_name(ret));
        return;
    }
    s_record_led_self_test(record_led_chan, record_led_encoder);
#endif

    // Options for mounting the filesystem.
    // If format_if_mount_failed is set to true, SD card will be partitioned and
    // formatted in case when mounting fails.
    esp_vfs_fat_sdmmc_mount_config_t mount_config = {
#ifdef CONFIG_EXAMPLE_FORMAT_IF_MOUNT_FAILED
        .format_if_mount_failed = true,
#else
        .format_if_mount_failed = false,
#endif // EXAMPLE_FORMAT_IF_MOUNT_FAILED
        .max_files = 5,
        .allocation_unit_size = 16 * 1024
    };
    sdmmc_card_t *card;
    const char mount_point[] = MOUNT_POINT;

    // Use settings defined above to initialize SD card and mount FAT filesystem.
    // Note: esp_vfs_fat_sdmmc/sdspi_mount is all-in-one convenience functions.
    // Please check its source code and implement error recovery when developing
    // production applications.

    // By default, SD card frequency is initialized to SDMMC_FREQ_DEFAULT (20MHz)
    // For setting a specific frequency, use host.max_freq_khz (range 400kHz - 40MHz for SDMMC)
    // Example: for fixed frequency of 10MHz, use host.max_freq_khz = 10000;
    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
#if CONFIG_EXAMPLE_SDMMC_SPEED_HS
    host.max_freq_khz = SDMMC_FREQ_HIGHSPEED;
#elif CONFIG_EXAMPLE_SDMMC_SPEED_UHS_I_SDR50
    host.slot = SDMMC_HOST_SLOT_0;
    host.max_freq_khz = SDMMC_FREQ_SDR50;
    host.flags &= ~SDMMC_HOST_FLAG_DDR;
#elif CONFIG_EXAMPLE_SDMMC_SPEED_UHS_I_DDR50
    host.slot = SDMMC_HOST_SLOT_0;
    host.max_freq_khz = SDMMC_FREQ_DDR50;
#elif CONFIG_EXAMPLE_SDMMC_SPEED_UHS_I_SDR104
    host.slot = SDMMC_HOST_SLOT_0;
    host.max_freq_khz = SDMMC_FREQ_SDR104;
    host.flags &= ~SDMMC_HOST_FLAG_DDR;
#endif

    // For SoCs where the SD power can be supplied both via an internal or external (e.g. on-board LDO) power supply.
    // When using specific IO pins (which can be used for ultra high-speed SDMMC) to connect to the SD card
    // and the internal LDO power supply, we need to initialize the power supply first.
#if CONFIG_EXAMPLE_SD_PWR_CTRL_LDO_INTERNAL_IO
    sd_pwr_ctrl_ldo_config_t ldo_config = {
        .ldo_chan_id = CONFIG_EXAMPLE_SD_PWR_CTRL_LDO_IO_ID,
    };
    sd_pwr_ctrl_handle_t pwr_ctrl_handle = NULL;

    ret = sd_pwr_ctrl_new_on_chip_ldo(&ldo_config, &pwr_ctrl_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create a new on-chip LDO power control driver");
        return;
    }
    host.pwr_ctrl_handle = pwr_ctrl_handle;
#endif

#if CONFIG_EXAMPLE_PIN_CARD_POWER_RESET
    ESP_ERROR_CHECK(s_example_reset_card_power());
#endif

    // This initializes the slot without card detect (CD) and write protect (WP) signals.
    // Modify slot_config.gpio_cd and slot_config.gpio_wp if your board has these signals.
    sdmmc_slot_config_t slot_config = SDMMC_SLOT_CONFIG_DEFAULT();
#if EXAMPLE_IS_UHS1
    slot_config.flags |= SDMMC_SLOT_FLAG_UHS1;
#endif

    // Set bus width to use:
#ifdef CONFIG_EXAMPLE_SDMMC_BUS_WIDTH_4
    slot_config.width = 4;
#else
    slot_config.width = 1;
#endif

    // On chips where the GPIOs used for SD card can be configured, set them in
    // the slot_config structure:
#ifdef CONFIG_SOC_SDMMC_USE_GPIO_MATRIX
    slot_config.clk = CONFIG_EXAMPLE_PIN_CLK;
    slot_config.cmd = CONFIG_EXAMPLE_PIN_CMD;
    slot_config.d0 = CONFIG_EXAMPLE_PIN_D0;
#ifdef CONFIG_EXAMPLE_SDMMC_BUS_WIDTH_4
    slot_config.d1 = CONFIG_EXAMPLE_PIN_D1;
    slot_config.d2 = CONFIG_EXAMPLE_PIN_D2;
    slot_config.d3 = CONFIG_EXAMPLE_PIN_D3;
#endif  // CONFIG_EXAMPLE_SDMMC_BUS_WIDTH_4
#endif  // CONFIG_SOC_SDMMC_USE_GPIO_MATRIX

    // Enable internal pullups on enabled pins. The internal pullups
    // are insufficient however, please make sure 10k external pullups are
    // connected on the bus. This is for debug / example purpose only.
    slot_config.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;

    ret = esp_vfs_fat_sdmmc_mount(mount_point, &host, &slot_config, &mount_config, &card);

    if (ret != ESP_OK) {
        if (ret == ESP_FAIL) {
            ESP_LOGE(TAG, "Failed to mount filesystem. "
                     "If you want the card to be formatted, set the EXAMPLE_FORMAT_IF_MOUNT_FAILED menuconfig option.");
        } else {
            ESP_LOGE(TAG, "Failed to initialize the card (%s). "
                     "Make sure SD card lines have pull-up resistors in place.", esp_err_to_name(ret));
#ifdef CONFIG_EXAMPLE_DEBUG_PIN_CONNECTIONS
            check_sd_card_pins(&config, pin_count);
#endif
        }
        return;
    }
#if CONFIG_EXAMPLE_ENABLE_MPU60X0
    ret = s_mpu60x0_init(&i2c_bus_handle, &mpu_dev_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "MPU60x0 init failed (%s)", esp_err_to_name(ret));
    } else {
        record_index = s_find_max_record_index(mount_point);
        record_index++;
        ret = s_create_placeholder_file(record_index);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Failed to create placeholder file");
            return;
        }

        ret = s_button_init();
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Button init failed (%s)", esp_err_to_name(ret));
            return;
        }
        bool sampling_enabled = false;
        int click_count = 0;
        int last_raw_level = gpio_get_level(EXAMPLE_BUTTON_GPIO);
        int stable_level = last_raw_level;
        TickType_t last_debounce_tick = xTaskGetTickCount();
        TickType_t click_deadline_tick = 0;
        TickType_t last_sample_tick = xTaskGetTickCount();

        while (1) {
            TickType_t now = xTaskGetTickCount();
            int raw_level = gpio_get_level(EXAMPLE_BUTTON_GPIO);

            if (raw_level != last_raw_level) {
                last_debounce_tick = now;
                last_raw_level = raw_level;
            }

            if ((now - last_debounce_tick) >= pdMS_TO_TICKS(EXAMPLE_BUTTON_DEBOUNCE_MS) && stable_level != raw_level) {
                stable_level = raw_level;
                if (stable_level == 1) {
                    click_count++;
                    click_deadline_tick = now + pdMS_TO_TICKS(EXAMPLE_BUTTON_DOUBLE_CLICK_MS);
                }
            }

            if (click_count > 0 && now >= click_deadline_tick) {
                if (click_count == 1 && !sampling_enabled) {
                    record_index++;
                    snprintf(current_record_path, sizeof(current_record_path), EXAMPLE_RECORD_FILE_FMT, record_index);
                    record_file = fopen(current_record_path, "w");
                    if (record_file == NULL) {
                        ESP_LOGE(TAG, "Failed to open %s", current_record_path);
                        record_index--;
                        click_count = 0;
                        continue;
                    }
                    fprintf(record_file, "ax,ay,az,gx,gy,gz\n");
                    s_swing_range_detector_reset(&swing_detector);
                    sampling_enabled = true;
                    s_record_led_set(record_led_chan, record_led_encoder, true);
                    last_sample_tick = now;
                } else if (click_count >= 2 && sampling_enabled) {
                    sampling_enabled = false;
                    if (record_file != NULL) {
                        fclose(record_file);
                        record_file = NULL;
                    }
                    ret = s_write_swing_range_file(current_record_path, &swing_detector);
                    if (ret != ESP_OK) {
                        ESP_LOGE(TAG, "Failed to write swing range file");
                    }
                    current_record_path[0] = '\0';
                    s_record_led_set(record_led_chan, record_led_encoder, false);
                }
                click_count = 0;
            }

            if (sampling_enabled && (now - last_sample_tick) >= pdMS_TO_TICKS(EXAMPLE_MPU_SAMPLE_INTERVAL_MS)) {
                mpu60x0_raw_data_t sample = {0};
                ret = s_mpu60x0_read_sample(mpu_dev_handle, &sample);
                if (ret != ESP_OK) {
                    ESP_LOGE(TAG, "MPU60x0 read failed (%s)", esp_err_to_name(ret));
                    vTaskDelay(pdMS_TO_TICKS(100));
                    last_sample_tick = xTaskGetTickCount();
                    continue;
                }
                s_mpu60x0_print_vofa_frame(&sample);
                s_swing_range_detector_update(&swing_detector, &sample);
                if (record_file != NULL) {
                    ret = s_mpu60x0_write_csv_frame(record_file, &sample);
                    if (ret != ESP_OK) {
                        ESP_LOGE(TAG, "Failed to write record file");
                        fclose(record_file);
                        record_file = NULL;
                        sampling_enabled = false;
                        if (current_record_path[0] != '\0') {
                            s_write_swing_range_file(current_record_path, &swing_detector);
                            current_record_path[0] = '\0';
                        }
                        s_record_led_set(record_led_chan, record_led_encoder, false);
                    } else {
                        fflush(record_file);
                    }
                }
                last_sample_tick = now;
            }

            vTaskDelay(pdMS_TO_TICKS(EXAMPLE_BUTTON_POLL_INTERVAL_MS));
        }
    }
#endif
}
