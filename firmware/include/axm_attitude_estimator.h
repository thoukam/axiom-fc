#ifndef AXM_ATTITUDE_ESTIMATOR_H
#define AXM_ATTITUDE_ESTIMATOR_H

#include "axm_types.h"

typedef struct {
    axm_tick_ms_t previous_sample_time_ms;
    float roll_rad;
    float pitch_rad;
    float yaw_rad;
    bool initialized;
} axm_attitude_estimator_t;

void axm_attitude_estimator_init(axm_attitude_estimator_t *estimator);

/* Met a jour l'attitude si l'IMU et l'horodatage sont valides. */
bool axm_attitude_estimator_update(
    axm_attitude_estimator_t *estimator,
    const axm_sensors_t *sensors,
    axm_tick_ms_t sample_time_ms,
    axm_state_t *out_state);

#endif /* AXM_ATTITUDE_ESTIMATOR_H */
