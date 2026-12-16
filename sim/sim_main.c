#include <stdio.h>
#include "axm_hal.h"
#include "axm_hal_sim.h"
#include "axm_controller.h"
#include "axm_estimator.h"
#include "axm_attitude_estimator.h"

int main(void) {
    axm_hal_sim_init();

    axm_estimator_t estimator;
    axm_estimator_init(&estimator);
    axm_attitude_estimator_t attitude_estimator;
    axm_attitude_estimator_init(&attitude_estimator);

    axm_state_t state = { 0 };
    axm_setpoint_t setpoint = { .target_altitude_m = 10.0f };
    axm_control_output_t output = { 0 };
    axm_motors_t motors = { 0 };
    axm_sensors_t sensors;

    for (int step = 0; step <= 2500; step++) {
        axm_tick_ms_t sample_time_ms = axm_hal_get_time_ms();
        if (!axm_hal_read_sensors(&sensors) ||
            !axm_estimator_update(&estimator, &sensors, sample_time_ms, &state) ||
            !axm_attitude_estimator_update(
                &attitude_estimator, &sensors, sample_time_ms, &state)) {
            fprintf(stderr, "Erreur: mesures capteurs invalides ou horodatage incorrect.\n");
            return 1;
        }

        axm_controller_update(&state, &setpoint, &output);
        if (!axm_sim_mix_vertical_thrust(&output, &motors)) {
            fprintf(stderr, "Erreur: allocation des commandes moteurs impossible.\n");
            return 1;
        }
        axm_hal_write_motors(&motors);

        if (step % 250 == 0) {
            printf("t = %4.2f s | Alt = %5.2f m | Vz = %+5.2f m/s | Thrust = %5.2f\n",
                   axm_hal_get_time_ms() / 1000.0f,
                   state.altitude_m,
                   state.vz_ms,
                   output.thrust_accel_mps2);
        }

        if (step < 2500) {
            axm_hal_sim_step();
        }
    }
    return 0;
}