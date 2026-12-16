#ifndef AXM_TYPES_H
#define AXM_TYPES_H

#include <stdint.h>
#include <stdbool.h>

/* Constantes systéme */
#define AXM_MOTOR_COUNT 4
#define AXM_LOOP_HZ 500
#define AXM_DT_SEC (1.0f / (float)AXM_LOOP_HZ)

/* physique */
#define AXM_GRAVITY 9.81f
/* Limite provisoire du modèle de poussée vertical, à calibrer pour le matériel réel. */
#define AXM_MAX_THRUST_ACCEL_MPS2 20.0f

/* Bornes des commandes moteurs (normalisées de 0.0 à 1.0) */
#define AXM_THRUST_MIN 0.0f
#define AXM_THRUST_MAX 1.0f

/* Monde ENU: +X est, +Y nord, +Z haut.
 * Corps FLU: +X avant, +Y gauche, +Z haut.
 * Les angles et vitesses angulaires positifs suivent la regle de la main droite.
 */
#define AXM_SENSOR_STATUS_IMU_OK (1U << 0)
#define AXM_SENSOR_STATUS_ALTITUDE_OK (1U << 1)

/* Types portables */
typedef uint32_t axm_tick_ms_t;

/* Vecteur 3D exprimé dans le repère précisé par le champ qui l'utilise. */
typedef struct {
    float x;
    float y;
    float z;
} axm_vec3f_t;

/* Mesures brutes : gyroscope et force spécifique dans le repère corps FLU.
 * L'altitude est exprimée dans le repère monde ENU, avec +Z vers le haut.
 */
typedef struct {
    axm_vec3f_t gyro_rads;     /* Vitesse angulaire corps FLU, rad/s. */
    axm_vec3f_t accel_mps2;    /* Force spécifique corps FLU, m/s². */
    float       altitude_m;    /* Altitude monde ENU, mètres, positive vers le haut. */
    uint8_t     status_flags;  /* Bits AXM_SENSOR_STATUS_*. */
} axm_sensors_t;

/* Etat estime : angles d'Euler ZYX (yaw, pitch, roll), radians.
 * altitude_m et vz_ms suivent l'axe +Z du repere monde ENU.
 */
typedef struct {
    float roll_rad;
    float pitch_rad;
    float yaw_rad;
    float altitude_m;
    float vz_ms;           /* Vitesse verticale (m/s) */   
} axm_state_t;

/* Consigne de vol demandée au contrôleur */
typedef struct {
    float target_roll_rad;
    float target_pitch_rad;
    float target_yaw_rad;
    float target_altitude_m;
} axm_setpoint_t;

/* Sortie de contrôle avant allocation aux moteurs. */
typedef struct {
    float thrust_accel_mps2; /* Accélération de poussée vers +Z monde, m/s². */
} axm_control_output_t;

/* Sortie finale envoyée au 4 rotors (M1: avant-droit, M2: arrière-droit, M3: arrière-gauche, M4: avant-gauche)*/
typedef struct {
    float thrust[AXM_MOTOR_COUNT];
} axm_motors_t;

#endif /* AXM_TYPES_H */