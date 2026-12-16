#ifndef AXM_HAL_SIM_H
#define AXM_HAL_SIM_H

#include "axm_types.h"

void axm_hal_sim_init(void);
void axm_hal_sim_step(void);
bool axm_sim_mix_vertical_thrust(
    const axm_control_output_t *control,
    axm_motors_t *motors);

#endif /* AXM_HAL_SIM_H */
