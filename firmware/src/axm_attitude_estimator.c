#include <math.h>
#include "axm_attitude_estimator.h"

#define AXM_PI_F 3.14159265358979323846f
#define AXM_ATTITUDE_FILTER_TAU_SEC 0.5f
#define AXM_ACCEL_GRAVITY_TOLERANCE 0.2f
#define AXM_MIN_COS_PITCH 0.1f

static float wrap_pi(float angle_rad) {
    const float two_pi = 2.0f * AXM_PI_F;
    float wrapped = fmodf(angle_rad + AXM_PI_F, two_pi);
    if (wrapped < 0.0f) {
        wrapped += two_pi;
    }
    return wrapped - AXM_PI_F;
}

static bool accel_to_tilt(const axm_vec3f_t *accel, float *roll_rad, float *pitch_rad) {
    if (!isfinite(accel->x) || !isfinite(accel->y) || !isfinite(accel->z)) {
        return false;
    }

    float horizontal_norm = sqrtf(accel->y * accel->y + accel->z * accel->z);
    float magnitude = sqrtf(accel->x * accel->x + horizontal_norm * horizontal_norm);
    float gravity_tolerance = AXM_GRAVITY * AXM_ACCEL_GRAVITY_TOLERANCE;
    if (!isfinite(magnitude) || fabsf(magnitude - AXM_GRAVITY) > gravity_tolerance) {
        return false;
    }

    float roll = atan2f(accel->y, accel->z);
    float pitch = atan2f(-accel->x, horizontal_norm);
    if (!isfinite(roll) || !isfinite(pitch) ||
        fabsf(cosf(pitch)) < AXM_MIN_COS_PITCH) {
        return false;
    }

    *roll_rad = roll;
    *pitch_rad = pitch;
    return true;
}

void axm_attitude_estimator_init(axm_attitude_estimator_t *estimator) {
    *estimator = (axm_attitude_estimator_t){ 0 };
}

bool axm_attitude_estimator_update(
    axm_attitude_estimator_t *estimator,
    const axm_sensors_t *sensors,
    axm_tick_ms_t sample_time_ms,
    axm_state_t *out_state) {
    if (estimator == 0 || sensors == 0 || out_state == 0 ||
        (sensors->status_flags & AXM_SENSOR_STATUS_IMU_OK) == 0U ||
        !isfinite(sensors->gyro_rads.x) ||
        !isfinite(sensors->gyro_rads.y) ||
        !isfinite(sensors->gyro_rads.z)) {
        return false;
    }

    float roll = estimator->roll_rad;
    float pitch = estimator->pitch_rad;
    float yaw = estimator->yaw_rad;
    float accel_roll;
    float accel_pitch;
    bool tilt_valid = accel_to_tilt(&sensors->accel_mps2, &accel_roll, &accel_pitch);

    if (!estimator->initialized) {
        if (tilt_valid) {
            roll = accel_roll;
            pitch = accel_pitch;
        } else {
            roll = 0.0f;
            pitch = 0.0f;
        }
        yaw = 0.0f;
    } else {
        axm_tick_ms_t elapsed_ms = sample_time_ms - estimator->previous_sample_time_ms;
        if (elapsed_ms == 0U) {
            return false;
        }

        float elapsed_sec = (float)elapsed_ms / 1000.0f;
        float sin_roll = sinf(roll);
        float cos_roll = cosf(roll);
        float sin_pitch = sinf(pitch);
        float cos_pitch = cosf(pitch);
        if (fabsf(cos_pitch) < AXM_MIN_COS_PITCH) {
            return false;
        }

        float gyro_x = sensors->gyro_rads.x;
        float gyro_y = sensors->gyro_rads.y;
        float gyro_z = sensors->gyro_rads.z;
        float roll_rate = gyro_x + (gyro_y * sin_roll + gyro_z * cos_roll) *
                                      (sin_pitch / cos_pitch);
        float pitch_rate = gyro_y * cos_roll - gyro_z * sin_roll;
        float yaw_rate = (gyro_y * sin_roll + gyro_z * cos_roll) / cos_pitch;

        float predicted_roll = wrap_pi(roll + roll_rate * elapsed_sec);
        float predicted_pitch = wrap_pi(pitch + pitch_rate * elapsed_sec);
        yaw = wrap_pi(yaw + yaw_rate * elapsed_sec);
        if (!isfinite(predicted_roll) || !isfinite(predicted_pitch) || !isfinite(yaw) ||
            fabsf(cosf(predicted_pitch)) < AXM_MIN_COS_PITCH) {
            return false;
        }

        roll = predicted_roll;
        pitch = predicted_pitch;
        if (tilt_valid) {
            float alpha = AXM_ATTITUDE_FILTER_TAU_SEC /
                          (AXM_ATTITUDE_FILTER_TAU_SEC + elapsed_sec);
            roll = wrap_pi(roll + (1.0f - alpha) * wrap_pi(accel_roll - roll));
            pitch = wrap_pi(pitch + (1.0f - alpha) * wrap_pi(accel_pitch - pitch));
        }
    }

    out_state->roll_rad = roll;
    out_state->pitch_rad = pitch;
    out_state->yaw_rad = yaw;
    estimator->roll_rad = roll;
    estimator->pitch_rad = pitch;
    estimator->yaw_rad = yaw;
    estimator->previous_sample_time_ms = sample_time_ms;
    estimator->initialized = true;
    return true;
}
