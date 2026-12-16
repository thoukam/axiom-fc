#include <math.h>
#include <stdio.h>
#include "axm_attitude_estimator.h"

#define CHECK_ATTITUDE(condition) \
    do { \
        if (!(condition)) { \
            fprintf(stderr, "Echec attitude ligne %d: %s\n", __LINE__, #condition); \
            return false; \
        } \
    } while (0)

static bool near(float actual, float expected) {
    float difference = actual - expected;
    return difference > -0.001f && difference < 0.001f;
}

static void set_imu_sample(
    axm_sensors_t *sensors,
    float gyro_x,
    float gyro_y,
    float gyro_z,
    float accel_x,
    float accel_y,
    float accel_z) {
    *sensors = (axm_sensors_t){ 0 };
    sensors->gyro_rads = (axm_vec3f_t){ gyro_x, gyro_y, gyro_z };
    sensors->accel_mps2 = (axm_vec3f_t){ accel_x, accel_y, accel_z };
    sensors->status_flags = AXM_SENSOR_STATUS_IMU_OK;
}

static bool test_accelerometer_initializes_tilt(void) {
    axm_attitude_estimator_t estimator;
    axm_state_t state = { .altitude_m = 4.0f };
    axm_sensors_t sensors;
    axm_attitude_estimator_init(&estimator);
    set_imu_sample(
        &sensors,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        AXM_GRAVITY * sinf(0.2f),
        AXM_GRAVITY * cosf(0.2f));

    CHECK_ATTITUDE(axm_attitude_estimator_update(&estimator, &sensors, 100U, &state));
    CHECK_ATTITUDE(near(state.roll_rad, 0.2f));
    CHECK_ATTITUDE(near(state.pitch_rad, 0.0f));
    CHECK_ATTITUDE(state.yaw_rad == 0.0f);
    CHECK_ATTITUDE(state.altitude_m == 4.0f);
    return true;
}

static bool test_gyro_integration_uses_body_rates(void) {
    axm_attitude_estimator_t estimator;
    axm_state_t state = { 0 };
    axm_sensors_t sensors;
    axm_attitude_estimator_init(&estimator);
    set_imu_sample(&sensors, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    CHECK_ATTITUDE(axm_attitude_estimator_update(&estimator, &sensors, 1000U, &state));

    set_imu_sample(&sensors, 1.0f, 0.5f, -0.25f, 0.0f, 0.0f, 0.0f);
    CHECK_ATTITUDE(axm_attitude_estimator_update(&estimator, &sensors, 1010U, &state));
    CHECK_ATTITUDE(near(state.roll_rad, 0.01f));
    CHECK_ATTITUDE(near(state.pitch_rad, 0.005f));
    CHECK_ATTITUDE(near(state.yaw_rad, -0.0025f));
    return true;
}

static bool test_accelerometer_corrects_gyro_drift(void) {
    axm_attitude_estimator_t estimator;
    axm_state_t state = { 0 };
    axm_sensors_t sensors;
    axm_attitude_estimator_init(&estimator);
    set_imu_sample(&sensors, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, AXM_GRAVITY);
    CHECK_ATTITUDE(axm_attitude_estimator_update(&estimator, &sensors, 100U, &state));

    set_imu_sample(&sensors, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, AXM_GRAVITY);
    CHECK_ATTITUDE(axm_attitude_estimator_update(&estimator, &sensors, 110U, &state));
    CHECK_ATTITUDE(state.roll_rad > 0.009f && state.roll_rad < 0.01f);
    return true;
}

static bool test_body_rates_map_to_euler_rates(void) {
    axm_attitude_estimator_t estimator;
    axm_state_t state = { 0 };
    axm_sensors_t sensors;
    const float roll = 0.2f;
    const float pitch = 0.3f;
    axm_attitude_estimator_init(&estimator);
    set_imu_sample(
        &sensors,
        0.0f,
        0.0f,
        0.0f,
        -AXM_GRAVITY * sinf(pitch),
        AXM_GRAVITY * sinf(roll) * cosf(pitch),
        AXM_GRAVITY * cosf(roll) * cosf(pitch));
    CHECK_ATTITUDE(axm_attitude_estimator_update(&estimator, &sensors, 100U, &state));

    set_imu_sample(
        &sensors,
        0.1f,
        0.2f,
        0.3f,
        -AXM_GRAVITY * sinf(pitch),
        AXM_GRAVITY * sinf(roll) * cosf(pitch),
        AXM_GRAVITY * cosf(roll) * cosf(pitch));
    CHECK_ATTITUDE(axm_attitude_estimator_update(&estimator, &sensors, 110U, &state));
    CHECK_ATTITUDE(near(state.roll_rad, 0.20199f));
    CHECK_ATTITUDE(near(state.pitch_rad, 0.30134f));
    CHECK_ATTITUDE(near(state.yaw_rad, 0.00349f));
    return true;
}

static bool test_accelerometer_correction_is_gated_during_acceleration(void) {
    axm_attitude_estimator_t estimator;
    axm_state_t state = { 0 };
    axm_sensors_t sensors;
    axm_attitude_estimator_init(&estimator);
    set_imu_sample(&sensors, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, AXM_GRAVITY);
    CHECK_ATTITUDE(axm_attitude_estimator_update(&estimator, &sensors, 100U, &state));

    set_imu_sample(&sensors, 0.0f, 0.0f, 0.0f, 8.0f, 0.0f, AXM_GRAVITY);
    CHECK_ATTITUDE(axm_attitude_estimator_update(&estimator, &sensors, 110U, &state));
    CHECK_ATTITUDE(near(state.roll_rad, 0.0f));
    CHECK_ATTITUDE(near(state.pitch_rad, 0.0f));
    return true;
}

static bool test_yaw_is_wrapped_and_invalid_samples_rejected(void) {
    axm_attitude_estimator_t estimator;
    axm_state_t state = { 0 };
    axm_sensors_t sensors;
    axm_attitude_estimator_init(&estimator);
    set_imu_sample(&sensors, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    CHECK_ATTITUDE(axm_attitude_estimator_update(&estimator, &sensors, 1000U, &state));

    set_imu_sample(&sensors, 0.0f, 0.0f, 3.14f, 0.0f, 0.0f, 0.0f);
    CHECK_ATTITUDE(axm_attitude_estimator_update(&estimator, &sensors, 2000U, &state));
    set_imu_sample(&sensors, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f);
    CHECK_ATTITUDE(axm_attitude_estimator_update(&estimator, &sensors, 3000U, &state));
    CHECK_ATTITUDE(state.yaw_rad < 0.0f);

    float previous_yaw = state.yaw_rad;
    sensors.status_flags = 0U;
    CHECK_ATTITUDE(!axm_attitude_estimator_update(&estimator, &sensors, 3010U, &state));
    CHECK_ATTITUDE(state.yaw_rad == previous_yaw);

    set_imu_sample(&sensors, NAN, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    CHECK_ATTITUDE(!axm_attitude_estimator_update(&estimator, &sensors, 3010U, &state));
    CHECK_ATTITUDE(state.yaw_rad == previous_yaw);
    return true;
}

static bool test_euler_pitch_singularity_is_rejected(void) {
    axm_attitude_estimator_t estimator;
    axm_state_t state = { 0 };
    axm_sensors_t sensors;
    axm_attitude_estimator_init(&estimator);
    set_imu_sample(&sensors, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    CHECK_ATTITUDE(axm_attitude_estimator_update(&estimator, &sensors, 100U, &state));

    set_imu_sample(&sensors, 0.0f, 1.5f, 0.0f, 0.0f, 0.0f, 0.0f);
    CHECK_ATTITUDE(!axm_attitude_estimator_update(&estimator, &sensors, 1100U, &state));
    CHECK_ATTITUDE(near(state.pitch_rad, 0.0f));
    return true;
}

bool run_attitude_estimator_tests(void) {
    if (!test_accelerometer_initializes_tilt()) {
        return false;
    }
    printf("OK : initialisation du roulis par accelerometre\n");

    if (!test_gyro_integration_uses_body_rates()) {
        return false;
    }
    printf("OK : integration des vitesses angulaires\n");

    if (!test_accelerometer_corrects_gyro_drift()) {
        return false;
    }
    printf("OK : correction complementaire du roulis\n");

    if (!test_body_rates_map_to_euler_rates()) {
        return false;
    }
    printf("OK : conversion des taux corps en taux Euler\n");

    if (!test_accelerometer_correction_is_gated_during_acceleration()) {
        return false;
    }
    printf("OK : rejet de correction sous acceleration\n");

    if (!test_yaw_is_wrapped_and_invalid_samples_rejected()) {
        return false;
    }
    printf("OK : lacet borne et mesures invalides rejetees\n");

    if (!test_euler_pitch_singularity_is_rejected()) {
        return false;
    }
    printf("OK : singularite Euler detectee\n");
    return true;
}
