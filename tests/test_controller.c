#include <stdio.h>
#include "axm_controller.h"
#include "axm_hal_sim.h"

bool run_estimator_tests(void);
bool run_attitude_estimator_tests(void);
bool run_mixer_tests(void);

#define CHECK(condition) \
    do { \
        if (!(condition)) { \
            fprintf(stderr, "Echec ligne %d: %s\n", __LINE__, #condition); \
            return false; \
        } \
    } while (0)

static bool near(float actual, float expected) {
    float difference = actual - expected;
    return difference > -0.0001f && difference < 0.0001f;
}

static bool test_timing_and_output_limits(void) {
    float dt_error = AXM_DT_SEC - 0.002f;

    CHECK(AXM_LOOP_HZ == 500);
    CHECK(dt_error > -0.000001f && dt_error < 0.000001f);
    CHECK(AXM_THRUST_MIN == 0.0f);
    CHECK(AXM_THRUST_MAX == 1.0f);
    CHECK(AXM_MAX_THRUST_ACCEL_MPS2 > AXM_GRAVITY);
    return true;
}

static bool test_hover_thrust(void) {
    axm_state_t state = { .altitude_m = 10.0f, .vz_ms = 0.0f };
    axm_setpoint_t setpoint = { .target_altitude_m = 10.0f };
    axm_control_output_t output = { 0 };

    axm_controller_update(&state, &setpoint, &output);
    CHECK(near(output.thrust_accel_mps2, AXM_GRAVITY));
    return true;
}

static bool test_altitude_and_velocity_correction(void) {
    axm_setpoint_t setpoint = { .target_altitude_m = 10.0f };
    axm_control_output_t output = { 0 };
    axm_state_t state = { .altitude_m = 8.0f, .vz_ms = 0.0f };

    axm_controller_update(&state, &setpoint, &output);
    CHECK(output.thrust_accel_mps2 > AXM_GRAVITY);

    state.altitude_m = 12.0f;
    axm_controller_update(&state, &setpoint, &output);
    CHECK(output.thrust_accel_mps2 < AXM_GRAVITY);

    state.altitude_m = 10.0f;
    state.vz_ms = 1.0f;
    axm_controller_update(&state, &setpoint, &output);
    CHECK(output.thrust_accel_mps2 < AXM_GRAVITY);

    state.vz_ms = -1.0f;
    axm_controller_update(&state, &setpoint, &output);
    CHECK(output.thrust_accel_mps2 > AXM_GRAVITY);
    return true;
}

static bool test_controller_saturation(void) {
    axm_state_t state = { .altitude_m = 0.0f, .vz_ms = 0.0f };
    axm_setpoint_t setpoint = { .target_altitude_m = 100.0f };
    axm_control_output_t output = { 0 };

    axm_controller_update(&state, &setpoint, &output);
    CHECK(output.thrust_accel_mps2 == AXM_MAX_THRUST_ACCEL_MPS2);

    state.altitude_m = 1000.0f;
    setpoint.target_altitude_m = 0.0f;
    axm_controller_update(&state, &setpoint, &output);
    CHECK(output.thrust_accel_mps2 == 0.0f);
    return true;
}

static bool test_sim_mixer_limits(void) {
    axm_control_output_t control = { .thrust_accel_mps2 = 10.0f };
    axm_motors_t motors = { 0 };

    CHECK(axm_sim_mix_vertical_thrust(&control, &motors));
    for (unsigned int i = 0; i < AXM_MOTOR_COUNT; i++) {
        CHECK(near(motors.thrust[i], 0.5f));
        CHECK(motors.thrust[i] >= AXM_THRUST_MIN);
        CHECK(motors.thrust[i] <= AXM_THRUST_MAX);
    }

    control.thrust_accel_mps2 = AXM_MAX_THRUST_ACCEL_MPS2;
    CHECK(axm_sim_mix_vertical_thrust(&control, &motors));
    for (unsigned int i = 0; i < AXM_MOTOR_COUNT; i++) {
        CHECK(motors.thrust[i] == AXM_THRUST_MAX);
    }

    control.thrust_accel_mps2 = 0.0f;
    CHECK(axm_sim_mix_vertical_thrust(&control, &motors));
    for (unsigned int i = 0; i < AXM_MOTOR_COUNT; i++) {
        CHECK(motors.thrust[i] == AXM_THRUST_MIN);
    }

    CHECK(!axm_sim_mix_vertical_thrust(0, &motors));
    CHECK(!axm_sim_mix_vertical_thrust(&control, 0));
    return true;
}

static bool run_test(const char *name, bool (*test)(void)) {
    if (!test()) {
        fprintf(stderr, "Test en echec : %s\n", name);
        return false;
    }

    printf("OK : %s\n", name);
    return true;
}

int main(void) {
    if (!run_test("cadence et limites", test_timing_and_output_limits) ||
        !run_test("poussee en stationnaire", test_hover_thrust) ||
        !run_test("correction altitude et vitesse", test_altitude_and_velocity_correction) ||
        !run_test("saturation du controleur", test_controller_saturation) ||
        !run_test("bornes du melangeur de simulation", test_sim_mixer_limits)) {
        return 1;
    }

    return run_estimator_tests() &&
           run_attitude_estimator_tests() &&
           run_mixer_tests() ? 0 : 1;
}
