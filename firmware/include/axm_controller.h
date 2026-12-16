#ifndef AXM_CONTROLLER_H
#define AXM_CONTROLLER_H

#include "axm_types.h"

void axm_controller_update(
    const axm_state_t *state,
    const axm_setpoint_t *setpoint,
    axm_control_output_t *output);

#endif /* AXM_CONTROLLER_H */