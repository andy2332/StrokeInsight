#pragma once

#include <stdbool.h>
#include <stdio.h>
#include "esp_err.h"
#include "stroke_mpu6050.h"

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

typedef struct {
    mpu60x0_raw_data_t samples[25];
    size_t head;
    size_t count;
} sample_ring_buffer_t;

typedef struct {
    FILE *record_file;
    char mount_point[16];
    char current_record_path[32];
    int record_index;
    bool capture_active;
    bool pending_close_after_post;
    uint32_t post_samples_remaining;
    uint32_t record_base_sample_index;
    sample_ring_buffer_t pre_trigger_buffer;
    swing_range_detector_t swing_detector;
} stroke_capture_state_t;

void stroke_capture_init(stroke_capture_state_t *state, const char *mount_point);
void stroke_capture_record_failure_cleanup(stroke_capture_state_t *state);
esp_err_t stroke_capture_process_sample(stroke_capture_state_t *state, const mpu60x0_raw_data_t *sample);
