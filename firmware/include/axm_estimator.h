#ifndef AXM_ESTIMATOR_H
#define AXM_ESTIMATOR_H

#include "axm_types.h"

typedef struct {
    axm_tick_ms_t previous_sample_time_ms;
    float previous_altitude_m;
    bool initialized;
} axm_estimator_t;

void axm_estimator_init(axm_estimator_t *estimator);

/* Renvoie false si les arguments, l'altitude ou l'horodatage sont invalides. */
bool axm_estimator_update(
    axm_estimator_t *estimator,
    const axm_sensors_t *sensors,
    axm_tick_ms_t sample_time_ms,
    axm_state_t *out_state);

#endif /* AXM_ESTIMATOR_H */
