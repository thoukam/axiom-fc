#include <math.h>
#include "axm_estimator.h"

void axm_estimator_init(axm_estimator_t *estimator) {
    *estimator = (axm_estimator_t){ 0 };
}

bool axm_estimator_update(
    axm_estimator_t *estimator,
    const axm_sensors_t *sensors,
    axm_tick_ms_t sample_time_ms,
    axm_state_t *out_state) {
    if (estimator == 0 || sensors == 0 || out_state == 0 ||
        (sensors->status_flags & AXM_SENSOR_STATUS_ALTITUDE_OK) == 0U ||
        !isfinite(sensors->altitude_m)) {
        return false;
    }

    float vertical_speed_ms = 0.0f;
    if (estimator->initialized) {
        axm_tick_ms_t elapsed_ms = sample_time_ms - estimator->previous_sample_time_ms;
        if (elapsed_ms == 0U) {
            return false;
        }

        float elapsed_sec = (float)elapsed_ms / 1000.0f;
        vertical_speed_ms =
            (sensors->altitude_m - estimator->previous_altitude_m) / elapsed_sec;
        if (!isfinite(vertical_speed_ms)) {
            return false;
        }
    }

    out_state->altitude_m = sensors->altitude_m;
    out_state->vz_ms = vertical_speed_ms;
    estimator->previous_altitude_m = sensors->altitude_m;
    estimator->previous_sample_time_ms = sample_time_ms;
    estimator->initialized = true;
    return true;
}
