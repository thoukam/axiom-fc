#include "axm_mixer.h"

#include <math.h>
#include <stddef.h>

/*
 * FONCTION DE SÉCURITÉ : Vérifie que tous les paramètres sont valides.
 * Empêche les divisions par zéro, les pointeurs nuls (NULL) et les valeurs infinies/NaN.
 */
static bool is_valid(
    const axm_mixer_config_t *config,
    const axm_wrench_t *wrench) {
    return config != NULL &&
           wrench != NULL &&
           isfinite(config->arm_length_m) &&
           config->arm_length_m > 0.0f &&               /* Longueur de bras strictement > 0 */
           isfinite(config->thrust_coefficient) &&
           config->thrust_coefficient > 0.0f &&         /* k_f strictement > 0 */
           isfinite(config->moment_constant) &&
           config->moment_constant > 0.0f &&            /* k_m strictement > 0 */
           isfinite(config->min_motor_speed_rad_s) &&
           config->min_motor_speed_rad_s >= 0.0f &&     /* Vitesse min >= 0 */
           isfinite(config->max_motor_speed_rad_s) &&
           config->max_motor_speed_rad_s > config->min_motor_speed_rad_s && /* max > min */
           isfinite(wrench->collective_thrust_n) &&
           isfinite(wrench->roll_torque_nm) &&
           isfinite(wrench->pitch_torque_nm) &&
           isfinite(wrench->yaw_torque_nm);
}

/*
 * FONCTION PRINCIPALE : Convertit (T, τx, τy, τz) en 4 vitesses moteurs (rad/s).
 */
bool axm_mixer_allocate(
    const axm_mixer_config_t *config,
    const axm_wrench_t *wrench,
    axm_motor_command_t *command) {

    /* Étape 0 : On s'arrête tout de suite si une entrée est invalide */
    if (!is_valid(config, wrench) || command == NULL) {
        return false;
    }

    /*
     * Étape 1 : On calcule en `double` (pour plus de précision numérique)
     * les constantes physiques du drone.
     */
    const double kf = config->thrust_coefficient;        /* Coefficient de poussée k_f */
    const double km = kf * config->moment_constant;      /* Coefficient de traînée k_m = k_f * c_m */
    const double arm = config->arm_length_m;             /* Distance d du bras projetée */

    /*
     * On convertit chaque ordre physique (en Newtons ou N·m)
     * en son équivalent en "vitesse au carré" (rad²/s²).
     */
    const double thrust = wrench->collective_thrust_n / kf;
    const double roll   = wrench->roll_torque_nm      / (arm * kf);
    const double pitch  = wrench->pitch_torque_nm     / (arm * kf);
    const double yaw    = wrench->yaw_torque_nm       / km;

    /*
     * Étape 2 : La matrice inverse du quadricoptère en X (convention FLU).
     * On répartit les 4 composantes sur les 4 moteurs (d'où le "* 0.25", c'est-à-dire "/ 4").
     */
    const double squared_speed[AXM_MOTOR_COUNT] = {
        (thrust - roll - pitch - yaw) * 0.25, /* M0 : Avant-droit   (CCW) */
        (thrust + roll + pitch - yaw) * 0.25, /* M1 : Arrière-gauche (CCW) */
        (thrust + roll - pitch + yaw) * 0.25, /* M2 : Avant-gauche   (CW)  */
        (thrust - roll + pitch + yaw) * 0.25, /* M3 : Arrière-droit  (CW)  */
    };

    /* On pré-calcule les bornes min et max au carré pour comparer directement */
    const double min_squared_speed =
        (double)config->min_motor_speed_rad_s * config->min_motor_speed_rad_s;
    const double max_squared_speed =
        (double)config->max_motor_speed_rad_s * config->max_motor_speed_rad_s;

    axm_motor_command_t result = { 0 };

    /*
     * Étape 3 : Pour chacun des 4 moteurs, on applique la saturation puis la racine carrée.
     */
    for (unsigned int i = 0; i < AXM_MOTOR_COUNT; ++i) {
        double bounded_speed = squared_speed[i];

        if (!isfinite(bounded_speed)) {
            return false;
        }

        /* Saturation basse : empêche une valeur négative (qui ferait planter sqrt) */
        if (bounded_speed < min_squared_speed) {
            bounded_speed = min_squared_speed;
            result.saturated = true;
        }
        /* Saturation haute : empêche de dépasser la vitesse max du moteur */
        else if (bounded_speed > max_squared_speed) {
            bounded_speed = max_squared_speed;
            result.saturated = true;
        }

        /* On repasse de ω² à ω (rad/s) avec la racine carrée */
        result.speed_rad_s[i] = (float)sqrt(bounded_speed);
    }

    /* On écrit le résultat final dans la structure de sortie et on valide */
    *command = result;
    return true;
}