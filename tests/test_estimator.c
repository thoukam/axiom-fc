#include <math.h>
#include <stdio.h>
#include "axm_estimator.h"

#define CHECK_ESTIMATOR(condition) \
    do { \
        if (!(condition)) { \
            fprintf(stderr, "Echec estimateur ligne %d: %s\n", __LINE__, #condition); \
            return false; \
        } \
    } while (0)

static bool near(float actual, float expected) {
    float difference = actual - expected;
    return difference > -0.001f && difference < 0.001f;
}

static void valid_altitude_sample(axm_sensors_t *sensors, float altitude_m) {
    *sensors = (axm_sensors_t){ 0 };
    sensors->altitude_m = altitude_m;
    sensors->status_flags = AXM_SENSOR_STATUS_ALTITUDE_OK;
}

static bool test_first_sample_initializes_vertical_state(void) {
    axm_estimator_t estimator;
    axm_state_t state = { .roll_rad = 0.5f };
    axm_sensors_t sensors;
    axm_estimator_init(&estimator);
    valid_altitude_sample(&sensors, 3.0f);

    CHECK_ESTIMATOR(axm_estimator_update(&estimator, &sensors, 100U, &state));
    CHECK_ESTIMATOR(state.altitude_m == 3.0f);
    CHECK_ESTIMATOR(state.vz_ms == 0.0f);
    CHECK_ESTIMATOR(state.roll_rad == 0.5f);
    return true;
}

static bool test_velocity_uses_elapsed_sensor_time(void) {
    axm_estimator_t estimator;
    axm_state_t state = { 0 };
    axm_sensors_t sensors;
    axm_estimator_init(&estimator);
    valid_altitude_sample(&sensors, 1.0f);

    CHECK_ESTIMATOR(axm_estimator_update(&estimator, &sensors, 100U, &state));
    valid_altitude_sample(&sensors, 1.02f);
    CHECK_ESTIMATOR(axm_estimator_update(&estimator, &sensors, 120U, &state));
    CHECK_ESTIMATOR(near(state.vz_ms, 1.0f));
    return true;
}

static bool test_invalid_samples_do_not_advance_baseline(void) {
    axm_estimator_t estimator;
    axm_state_t state = { 0 };
    axm_sensors_t sensors;
    axm_estimator_init(&estimator);
    valid_altitude_sample(&sensors, 1.0f);

    CHECK_ESTIMATOR(axm_estimator_update(&estimator, &sensors, 100U, &state));
    state.altitude_m = 77.0f;
    state.vz_ms = 88.0f;

    valid_altitude_sample(&sensors, 1.002f);
    sensors.status_flags = AXM_SENSOR_STATUS_IMU_OK;
    CHECK_ESTIMATOR(!axm_estimator_update(&estimator, &sensors, 102U, &state));
    CHECK_ESTIMATOR(state.altitude_m == 77.0f && state.vz_ms == 88.0f);

    valid_altitude_sample(&sensors, NAN);
    CHECK_ESTIMATOR(!axm_estimator_update(&estimator, &sensors, 102U, &state));

    valid_altitude_sample(&sensors, 1.004f);
    CHECK_ESTIMATOR(axm_estimator_update(&estimator, &sensors, 104U, &state));
    CHECK_ESTIMATOR(near(state.vz_ms, 1.0f));
    return true;
}

static bool test_duplicate_timestamp_is_rejected(void) {
    axm_estimator_t estimator;
    axm_state_t state = { 0 };
    axm_sensors_t sensors;
    axm_estimator_init(&estimator);
    valid_altitude_sample(&sensors, 1.0f);

    CHECK_ESTIMATOR(axm_estimator_update(&estimator, &sensors, 100U, &state));
    valid_altitude_sample(&sensors, 5.0f);
    CHECK_ESTIMATOR(!axm_estimator_update(&estimator, &sensors, 100U, &state));

    valid_altitude_sample(&sensors, 1.002f);
    CHECK_ESTIMATOR(axm_estimator_update(&estimator, &sensors, 102U, &state));
    CHECK_ESTIMATOR(near(state.vz_ms, 1.0f));
    return true;
}

static bool test_timestamp_wraparound(void) {
    axm_estimator_t estimator;
    axm_state_t state = { 0 };
    axm_sensors_t sensors;
    axm_estimator_init(&estimator);
    valid_altitude_sample(&sensors, 2.0f);

    CHECK_ESTIMATOR(axm_estimator_update(
        &estimator, &sensors, UINT32_MAX - 1U, &state));
    valid_altitude_sample(&sensors, 2.002f);
    CHECK_ESTIMATOR(axm_estimator_update(&estimator, &sensors, 0U, &state));
    CHECK_ESTIMATOR(near(state.vz_ms, 1.0f));
    return true;
}

bool run_estimator_tests(void) {
    if (!test_first_sample_initializes_vertical_state()) {
        return false;
    }
    printf("OK : initialisation de l'estimateur\n");

    if (!test_velocity_uses_elapsed_sensor_time()) {
        return false;
    }
    printf("OK : estimation avec temps ecoule\n");

    if (!test_invalid_samples_do_not_advance_baseline()) {
        return false;
    }
    printf("OK : rejet des mesures invalides\n");

    if (!test_duplicate_timestamp_is_rejected()) {
        return false;
    }
    printf("OK : rejet des horodatages dupliques\n");

    if (!test_timestamp_wraparound()) {
        return false;
    }
    printf("OK : debordement de l'horloge\n");
    return true;
}
