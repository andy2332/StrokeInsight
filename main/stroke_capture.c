#include "stroke_capture.h"

#include <dirent.h>
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define EXAMPLE_RECORD_FILE_FMT "/%04d.csv"
#define EXAMPLE_RANGE_FILE_SUFFIX ".range.txt"
#define EXAMPLE_RANGE_PATH_LEN 40
#define EXAMPLE_SWING_START_GYRO_DPS 80.0f
#define EXAMPLE_SWING_END_GYRO_DPS 40.0f
#define EXAMPLE_SWING_START_CONSECUTIVE 3
#define EXAMPLE_SWING_END_CONSECUTIVE 5
#define EXAMPLE_PRE_TRIGGER_SAMPLES 25
#define EXAMPLE_POST_TRIGGER_SAMPLES 25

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

static void s_sample_ring_buffer_reset(sample_ring_buffer_t *buffer)
{
    buffer->head = 0;
    buffer->count = 0;
}

static void s_sample_ring_buffer_push(sample_ring_buffer_t *buffer, const mpu60x0_raw_data_t *sample)
{
    buffer->samples[buffer->head] = *sample;
    buffer->head = (buffer->head + 1) % EXAMPLE_PRE_TRIGGER_SAMPLES;
    if (buffer->count < EXAMPLE_PRE_TRIGGER_SAMPLES) {
        buffer->count++;
    }
}

static esp_err_t s_sample_ring_buffer_dump(FILE *record_file, const sample_ring_buffer_t *buffer)
{
    if (buffer->count == 0) {
        return ESP_OK;
    }

    size_t start = (buffer->head + EXAMPLE_PRE_TRIGGER_SAMPLES - buffer->count) % EXAMPLE_PRE_TRIGGER_SAMPLES;
    for (size_t i = 0; i < buffer->count; ++i) {
        size_t index = (start + i) % EXAMPLE_PRE_TRIGGER_SAMPLES;
        esp_err_t ret = stroke_mpu60x0_write_csv_frame(record_file, &buffer->samples[index]);
        if (ret != ESP_OK) {
            return ret;
        }
    }
    return ESP_OK;
}

static void s_swing_range_detector_reset(swing_range_detector_t *detector)
{
    detector->sample_index = 0;
    detector->in_range = false;
    detector->range_found = false;
    detector->start_index = 0;
    detector->end_index = 0;
    detector->peak_index = 0;
    detector->peak_gyro_mag = 0;
    detector->above_threshold_count = 0;
    detector->below_threshold_count = 0;
}

static void s_swing_range_detector_prepare_next(swing_range_detector_t *detector)
{
    detector->in_range = false;
    detector->range_found = false;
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

static esp_err_t s_write_swing_range_file(const char *record_path, const swing_range_detector_t *detector, uint32_t record_base_sample_index)
{
    char range_path[EXAMPLE_RANGE_PATH_LEN];
    if (snprintf(range_path, sizeof(range_path), "%s%s", record_path, EXAMPLE_RANGE_FILE_SUFFIX) >= (int)sizeof(range_path)) {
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
        uint32_t start_in_record = detector->start_index - record_base_sample_index + 1;
        uint32_t end_in_record = end_index - record_base_sample_index + 1;
        uint32_t peak_in_record = detector->peak_index - record_base_sample_index + 1;
        fprintf(range_file,
                "range_found=1\nstart_sample=%" PRIu32 "\nend_sample=%" PRIu32 "\npeak_sample=%" PRIu32 "\npeak_gyro_mag_dps=%.3f\n",
                start_in_record, end_in_record, peak_in_record, detector->peak_gyro_mag);
    }

    fclose(range_file);
    return ESP_OK;
}

void stroke_capture_init(stroke_capture_state_t *state, const char *mount_point)
{
    memset(state, 0, sizeof(*state));
    snprintf(state->mount_point, sizeof(state->mount_point), "%s", mount_point);
    state->record_index = s_find_max_record_index(mount_point);
    s_sample_ring_buffer_reset(&state->pre_trigger_buffer);
    s_swing_range_detector_reset(&state->swing_detector);
}

void stroke_capture_record_failure_cleanup(stroke_capture_state_t *state)
{
    if (state->record_file != NULL) {
        fclose(state->record_file);
        state->record_file = NULL;
    }
    if (state->current_record_path[0] != '\0') {
        s_write_swing_range_file(state->current_record_path, &state->swing_detector, state->record_base_sample_index);
        state->current_record_path[0] = '\0';
    }
    state->capture_active = false;
    state->pending_close_after_post = false;
    state->post_samples_remaining = 0;
    state->record_base_sample_index = 0;
    s_swing_range_detector_prepare_next(&state->swing_detector);
}

esp_err_t stroke_capture_process_sample(stroke_capture_state_t *state, const mpu60x0_raw_data_t *sample)
{
    bool wrote_current_sample = false;
    bool was_in_range = state->swing_detector.in_range;

    s_sample_ring_buffer_push(&state->pre_trigger_buffer, sample);
    s_swing_range_detector_update(&state->swing_detector, sample);

    if (!state->capture_active && !was_in_range && state->swing_detector.in_range) {
        state->record_index++;
        if (snprintf(state->current_record_path, sizeof(state->current_record_path), "%s" EXAMPLE_RECORD_FILE_FMT,
                     state->mount_point, state->record_index) >= (int)sizeof(state->current_record_path)) {
            state->record_index--;
            state->current_record_path[0] = '\0';
            return ESP_ERR_INVALID_SIZE;
        }

        state->record_file = fopen(state->current_record_path, "w");
        if (state->record_file == NULL) {
            state->record_index--;
            state->current_record_path[0] = '\0';
            return ESP_FAIL;
        }

        fprintf(state->record_file, "ax,ay,az,gx,gy,gz\n");
        esp_err_t ret = s_sample_ring_buffer_dump(state->record_file, &state->pre_trigger_buffer);
        if (ret != ESP_OK) {
            fclose(state->record_file);
            state->record_file = NULL;
            state->record_index--;
            state->current_record_path[0] = '\0';
            return ret;
        }

        fflush(state->record_file);
        state->capture_active = true;
        state->pending_close_after_post = false;
        state->post_samples_remaining = 0;
        state->record_base_sample_index = state->swing_detector.sample_index - state->pre_trigger_buffer.count + 1;
        wrote_current_sample = true;
    }

    if (state->capture_active && state->record_file != NULL && !wrote_current_sample) {
        esp_err_t ret = stroke_mpu60x0_write_csv_frame(state->record_file, sample);
        if (ret != ESP_OK) {
            return ret;
        }
        fflush(state->record_file);
    }

    if (state->capture_active && was_in_range && !state->swing_detector.in_range && state->swing_detector.end_index != 0) {
        state->pending_close_after_post = true;
        state->post_samples_remaining = EXAMPLE_POST_TRIGGER_SAMPLES;
    }

    if (state->capture_active && state->pending_close_after_post && state->record_file != NULL) {
        if (state->post_samples_remaining > 0) {
            state->post_samples_remaining--;
        }
        if (state->post_samples_remaining == 0) {
            fclose(state->record_file);
            state->record_file = NULL;
            esp_err_t ret = s_write_swing_range_file(state->current_record_path, &state->swing_detector, state->record_base_sample_index);
            state->current_record_path[0] = '\0';
            state->capture_active = false;
            state->pending_close_after_post = false;
            state->record_base_sample_index = 0;
            s_swing_range_detector_prepare_next(&state->swing_detector);
            return ret;
        }
    }

    return ESP_OK;
}
