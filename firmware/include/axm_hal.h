#ifndef AXM_HAL_H
#define AXM_HAL_H

#include "axm_types.h"

/* Fonctions HAL (Hardware Abstraction Layer) */

/* Lit les capteurs (IMU + altimètre) et remplit la structure out_sensors.
 * Retourne true si les données sont valides, false en cas d'erreur. */
bool axm_hal_read_sensors(axm_sensors_t *out_sensors);

/* Applique les commandes de poussée (0.0 à 1.0) aux 4 moteurs. */
void axm_hal_write_motors(const axm_motors_t *motors);

/* Retourne le temps écoulé depuis le démarrage en millisecondes. */
axm_tick_ms_t axm_hal_get_time_ms(void);

#endif /* AXM_HAL_H */