#include "axm_hal.h"
#include "axm_hal_sim.h"

typedef struct {
    float altitude_m;
    float vz_ms;
    axm_motors_t motors;
    axm_tick_ms_t time_ms;
} axm_hal_sim_state_t;

static axm_hal_sim_state_t sim;

void axm_hal_sim_init(void) {
    sim = (axm_hal_sim_state_t){ 0 };
}

bool axm_hal_read_sensors(axm_sensors_t *out_sensors) {
    if (out_sensors == 0) {
        return false;
    }

    *out_sensors = (axm_sensors_t){ 0 };
    out_sensors->accel_mps2.z =
        (sim.motors.thrust[0] + sim.motors.thrust[1] +
         sim.motors.thrust[2] + sim.motors.thrust[3]) *
        (AXM_MAX_THRUST_ACCEL_MPS2 / AXM_MOTOR_COUNT);
    out_sensors->altitude_m = sim.altitude_m;
    out_sensors->status_flags =
        AXM_SENSOR_STATUS_IMU_OK | AXM_SENSOR_STATUS_ALTITUDE_OK;
    return true;
}

void axm_hal_write_motors(const axm_motors_t *motors) {
    sim.motors = *motors;
}

axm_tick_ms_t axm_hal_get_time_ms(void) {
    return sim.time_ms;
}

void axm_hal_sim_step(void) {
    float total_thrust_accel = 0.0f;
    for (unsigned int i = 0; i < AXM_MOTOR_COUNT; i++) {
        total_thrust_accel += sim.motors.thrust[i];
    }
    total_thrust_accel *= AXM_MAX_THRUST_ACCEL_MPS2 / AXM_MOTOR_COUNT;

    float accel_z = total_thrust_accel - AXM_GRAVITY;
    sim.vz_ms += accel_z * AXM_DT_SEC;
    sim.altitude_m += sim.vz_ms * AXM_DT_SEC;

    if (sim.altitude_m < 0.0f) {
        sim.altitude_m = 0.0f;
        sim.vz_ms = 0.0f;
    }

    sim.time_ms += (axm_tick_ms_t)(1000U / AXM_LOOP_HZ);
}

bool axm_sim_mix_vertical_thrust(
    const axm_control_output_t *control,
    axm_motors_t *motors) {
    if (control == 0 || motors == 0) {
        return false;
    }

    float thrust = control->thrust_accel_mps2 / AXM_MAX_THRUST_ACCEL_MPS2;
    if (thrust < AXM_THRUST_MIN) {
        thrust = AXM_THRUST_MIN;
    } else if (thrust > AXM_THRUST_MAX) {
        thrust = AXM_THRUST_MAX;
    }

    for (unsigned int i = 0; i < AXM_MOTOR_COUNT; i++) {
        motors->thrust[i] = thrust;
    }
    return true;
}
