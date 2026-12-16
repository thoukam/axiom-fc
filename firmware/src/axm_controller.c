#include "axm_controller.h"

void axm_controller_update(
    const axm_state_t *state,
    const axm_setpoint_t *setpoint,
    axm_control_output_t *output) {
    float kp = 4.0f;
    float kd = 3.0f;

    float error = setpoint->target_altitude_m - state->altitude_m;
    output->thrust_accel_mps2 = AXM_GRAVITY + (kp * error) - (kd * state->vz_ms);

    if (output->thrust_accel_mps2 < 0.0f)  output->thrust_accel_mps2 = 0.0f;
    if (output->thrust_accel_mps2 > AXM_MAX_THRUST_ACCEL_MPS2) {
        output->thrust_accel_mps2 = AXM_MAX_THRUST_ACCEL_MPS2;
    }
}