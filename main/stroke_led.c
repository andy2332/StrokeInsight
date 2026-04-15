#include "stroke_led.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_check.h"
#include "led_strip_encoder.h"

#define EXAMPLE_WS2812_RESOLUTION_HZ 10000000
#define EXAMPLE_RECORD_LED_BRIGHTNESS 255
#define EXAMPLE_RECORD_LED_SELF_TEST_MS 300

#ifndef CONFIG_EXAMPLE_RECORD_LED_GPIO
#define CONFIG_EXAMPLE_RECORD_LED_GPIO 48
#endif

esp_err_t stroke_record_led_init(rmt_channel_handle_t *led_chan, rmt_encoder_handle_t *led_encoder)
{
    rmt_tx_channel_config_t tx_chan_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .gpio_num = CONFIG_EXAMPLE_RECORD_LED_GPIO,
        .mem_block_symbols = 64,
        .resolution_hz = EXAMPLE_WS2812_RESOLUTION_HZ,
        .trans_queue_depth = 4,
    };
    ESP_RETURN_ON_ERROR(rmt_new_tx_channel(&tx_chan_config, led_chan), "stroke_led", "create WS2812 TX channel failed");

    const led_strip_encoder_config_t encoder_config = {
        .resolution = EXAMPLE_WS2812_RESOLUTION_HZ,
    };
    esp_err_t ret = rmt_new_led_strip_encoder(&encoder_config, led_encoder);
    if (ret != ESP_OK) {
        return ret;
    }
    ESP_RETURN_ON_ERROR(rmt_enable(*led_chan), "stroke_led", "enable WS2812 TX channel failed");
    return ESP_OK;
}

void stroke_record_led_set_recording(rmt_channel_handle_t led_chan, rmt_encoder_handle_t led_encoder, bool enabled)
{
    if (led_chan == NULL || led_encoder == NULL) {
        return;
    }

    uint8_t pixel_data[3] = {0, 0, 0};
    rmt_transmit_config_t tx_config = {
        .loop_count = 0,
    };
    if (enabled) {
        pixel_data[1] = EXAMPLE_RECORD_LED_BRIGHTNESS;
    }
    rmt_transmit(led_chan, led_encoder, pixel_data, sizeof(pixel_data), &tx_config);
    rmt_tx_wait_all_done(led_chan, portMAX_DELAY);
}

void stroke_record_led_show_color(rmt_channel_handle_t led_chan, rmt_encoder_handle_t led_encoder,
                                  uint8_t red, uint8_t green, uint8_t blue)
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

void stroke_record_led_self_test(rmt_channel_handle_t led_chan, rmt_encoder_handle_t led_encoder)
{
    stroke_record_led_show_color(led_chan, led_encoder, EXAMPLE_RECORD_LED_BRIGHTNESS, 0, 0);
    vTaskDelay(pdMS_TO_TICKS(EXAMPLE_RECORD_LED_SELF_TEST_MS));
    stroke_record_led_show_color(led_chan, led_encoder, 0, EXAMPLE_RECORD_LED_BRIGHTNESS, 0);
    vTaskDelay(pdMS_TO_TICKS(EXAMPLE_RECORD_LED_SELF_TEST_MS));
    stroke_record_led_show_color(led_chan, led_encoder, 0, 0, EXAMPLE_RECORD_LED_BRIGHTNESS);
    vTaskDelay(pdMS_TO_TICKS(EXAMPLE_RECORD_LED_SELF_TEST_MS));
    stroke_record_led_set_recording(led_chan, led_encoder, false);
}
