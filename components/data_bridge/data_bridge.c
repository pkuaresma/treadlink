#include "data_bridge.h"
#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "data_bridge";

static float s_cadence_factor = 1.4f;
static float s_cadence_offset = 120.0f;
static bool s_speed_is_mph = false;

// Fallback distance tracking when treadmill doesn't report odometer
static uint32_t s_fallback_distance_dm;
static int64_t s_last_update_us;

// Estimate speed from the treadmill odometer when FTMS reports zero speed.
static bool s_has_distance_sample;
static uint32_t s_speed_window_distance_m;
static int64_t s_speed_window_start_us;
static float s_distance_speed_kmh;
static bool s_distance_speed_fallback_logged;

// Last converted speed for UI
static float s_display_speed_kmh;

#define RUNNING_THRESHOLD_KMH 6.0f
#define MPH_TO_KMH 1.60934f
#define SPEED_ESTIMATE_WINDOW_US 2000000
#define SPEED_ESTIMATE_STALE_US 10000000

static void update_distance_speed_estimate(const ftms_treadmill_data_t *ftms,
                                           int64_t now_us)
{
    if (!ftms->has_distance) {
        return;
    }

    if (!s_has_distance_sample ||
        ftms->total_distance_m < s_speed_window_distance_m) {
        s_has_distance_sample = true;
        s_speed_window_distance_m = ftms->total_distance_m;
        s_speed_window_start_us = now_us;
        s_distance_speed_kmh = 0.0f;
        return;
    }

    int64_t elapsed_us = now_us - s_speed_window_start_us;
    if (elapsed_us <= 0) {
        return;
    }

    uint32_t delta_m = ftms->total_distance_m - s_speed_window_distance_m;
    if (delta_m > 0 && elapsed_us >= SPEED_ESTIMATE_WINDOW_US) {
        if (elapsed_us <= SPEED_ESTIMATE_STALE_US) {
            float measured_kmh = delta_m * 3600000.0f / (float)elapsed_us;
            s_distance_speed_kmh = s_distance_speed_kmh > 0.0f
                ? (s_distance_speed_kmh + measured_kmh) * 0.5f
                : measured_kmh;
        } else {
            // Do not average a stop/start interval into the new speed.
            s_distance_speed_kmh = 0.0f;
        }
        s_speed_window_distance_m = ftms->total_distance_m;
        s_speed_window_start_us = now_us;
    } else if (delta_m == 0 && elapsed_us >= SPEED_ESTIMATE_STALE_US) {
        s_distance_speed_kmh = 0.0f;
        s_speed_window_start_us = now_us;
    }
}

void data_bridge_init(const treadlink_config_t *config)
{
    s_cadence_factor = config->cadence_factor;
    s_cadence_offset = config->cadence_offset;
    s_speed_is_mph = config->speed_is_mph;
    s_fallback_distance_dm = 0;
    s_last_update_us = 0;
    s_has_distance_sample = false;
    s_speed_window_distance_m = 0;
    s_speed_window_start_us = 0;
    s_distance_speed_kmh = 0.0f;
    s_distance_speed_fallback_logged = false;
    s_display_speed_kmh = 0.0f;
    ESP_LOGI(TAG, "Data bridge: factor=%.2f offset=%.1f mph=%d",
             s_cadence_factor, s_cadence_offset, s_speed_is_mph);
}

void data_bridge_update_config(const treadlink_config_t *config)
{
    s_cadence_factor = config->cadence_factor;
    s_cadence_offset = config->cadence_offset;
    s_speed_is_mph = config->speed_is_mph;
    ESP_LOGI(TAG, "Config updated: factor=%.2f offset=%.1f mph=%d",
             s_cadence_factor, s_cadence_offset, s_speed_is_mph);
}

rsc_data_t data_bridge_convert(const ftms_treadmill_data_t *ftms)
{
    rsc_data_t rsc = {0};

    int64_t now_us = esp_timer_get_time();
    update_distance_speed_estimate(ftms, now_us);

    // Convert speed — apply mph correction if needed
    float speed_kmh = s_display_speed_kmh;
    if (ftms->has_speed) {
        speed_kmh = ftms->speed_001kmh / 100.0f;
        if (s_speed_is_mph) {
            speed_kmh *= MPH_TO_KMH;
        }
    }
    if (ftms->has_speed && speed_kmh <= 0.1f && ftms->has_distance &&
        s_distance_speed_kmh > 0.0f) {
        speed_kmh = s_distance_speed_kmh;
        if (!s_distance_speed_fallback_logged) {
            ESP_LOGW(TAG, "FTMS speed is zero; estimating speed from distance");
            s_distance_speed_fallback_logged = true;
        }
    }
    s_display_speed_kmh = speed_kmh;

    float speed_mps = speed_kmh / 3.6f;
    rsc.speed_256ths_mps = (uint16_t)(speed_mps * 256.0f);

    // Walking vs running (use corrected speed)
    rsc.is_running = (speed_kmh > RUNNING_THRESHOLD_KMH);

    // Cadence estimation from corrected speed
    if (speed_kmh > 0.1f) {
        float cadence = speed_kmh * s_cadence_factor + s_cadence_offset;
        if (cadence < 0) cadence = 0;
        if (cadence > 254) cadence = 254;
        rsc.cadence_spm = (uint8_t)cadence;
    } else {
        rsc.cadence_spm = 0;
    }

    // Stride length from speed and cadence
    if (rsc.cadence_spm > 0) {
        float stride_m = speed_mps / ((float)rsc.cadence_spm / 60.0f);
        rsc.stride_length_cm = (uint16_t)(stride_m * 100.0f);
    }

    // Distance: prefer treadmill odometer, fall back to speed integration
    if (ftms->has_distance && ftms->total_distance_m > 0) {
        rsc.total_distance_dm = ftms->total_distance_m * 10;
        // Keep fallback in sync so handoff is smooth
        s_fallback_distance_dm = rsc.total_distance_dm;
        s_last_update_us = 0;
    } else {
        // Integrate speed over time
        if (speed_mps > 0.01f) {
            if (s_last_update_us > 0) {
                float dt_s = (now_us - s_last_update_us) / 1000000.0f;
                if (dt_s > 0.0f && dt_s < 5.0f) {
                    s_fallback_distance_dm += (uint32_t)(speed_mps * dt_s * 10.0f);
                }
            }
            s_last_update_us = now_us;
        } else {
            s_last_update_us = 0; // reset timer when stopped
        }
        rsc.total_distance_dm = s_fallback_distance_dm;
    }

    return rsc;
}

float data_bridge_get_display_speed_kmh(void)
{
    return s_display_speed_kmh;
}

bool data_bridge_is_mph_mode(void)
{
    return s_speed_is_mph;
}
