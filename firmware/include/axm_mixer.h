#ifndef AXM_MIXER_H
#define AXM_MIXER_H

#include <stdbool.h>

#include "axm_types.h"

/*
 * ENTREE 1 : Le "torseur" (wrench) demandé par le contrôleur de vol.
 * Ce sont les 4 désirs physiques du drone : monter, pencher, tourner.
 */
typedef struct {
    float collective_thrust_n; /* Poussée totale vers le haut (T), en Newtons (N) */
    float roll_torque_nm;      /* Couple de roulis (τx) pour pencher à droite/gauche, en N·m */
    float pitch_torque_nm;     /* Couple de tangage (τy) pour piquer/cabrer, en N·m */
    float yaw_torque_nm;       /* Couple de lacet (τz) pour pivoter à gauche/droite, en N·m */
} axm_wrench_t;

/*
 * ENTREE 2 : La configuration physique du drone (valeurs issues du .sdf ou du réel).
 * Sert à remplir la matrice d'allocation avec les vraies dimensions du châssis.
 */
typedef struct {
    float arm_length_m;          /* Longueur d'un bras (centre du drone -> moteur), en mètres */
    float thrust_coefficient;    /* Coefficient de poussée (k_f / motorConstant) */
    float moment_constant;       /* Constante de couple de traînée (k_m / momentConstant) */
    float min_motor_speed_rad_s; /* Vitesse minimale autorisée par moteur, en rad/s */
    float max_motor_speed_rad_s; /* Vitesse maximale autorisée par moteur, en rad/s */
} axm_mixer_config_t;

/*
 * SORTIE : La commande calculée pour les moteurs.
 */
typedef struct {
    float speed_rad_s[AXM_MOTOR_COUNT]; /* Tableau des 4 vitesses moteurs calculées, en rad/s */
    bool saturated; /* Vrai (true) si au moins un moteur a atteint son min ou son max */
} axm_motor_command_t;

/*
 * FONCTION PRINCIPALE : Le Mixer (allocateur de commandes).
 *
 * Prend la config et le torseur demandé, calcule la matrice inverse du quadricoptère
 * et remplit les vitesses des 4 moteurs dans `command`.
 *
 * Ordre des moteurs dans le tableau `speed_rad_s` :
 *   [0] Avant-droit   (CCW : sens anti-horaire)
 *   [1] Arrière-gauche (CCW : sens anti-horaire)
 *   [2] Avant-gauche   (CW  : sens horaire)
 *   [3] Arrière-droit  (CW  : sens horaire)
 *
 * Retourne `true` si le calcul a réussi (paramètres valides), `false` en cas d'erreur.
 */
bool axm_mixer_allocate(
    const axm_mixer_config_t *config,
    const axm_wrench_t *wrench,
    axm_motor_command_t *command);

#endif /* AXM_MIXER_H */