#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "driver/rmt_tx.h"
#include "esp_err.h"

esp_err_t stroke_record_led_init(rmt_channel_handle_t *led_chan, rmt_encoder_handle_t *led_encoder);
void stroke_record_led_set_recording(rmt_channel_handle_t led_chan, rmt_encoder_handle_t led_encoder, bool enabled);
void stroke_record_led_show_color(rmt_channel_handle_t led_chan, rmt_encoder_handle_t led_encoder,
                                  uint8_t red, uint8_t green, uint8_t blue);
void stroke_record_led_self_test(rmt_channel_handle_t led_chan, rmt_encoder_handle_t led_encoder);
