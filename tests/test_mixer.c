#include <math.h>
#include <stdio.h>

#include "axm_mixer.h"

#define CHECK(condition) \
    do { \
        if (!(condition)) { \
            fprintf(stderr, "Echec ligne %d: %s\n", __LINE__, #condition); \
            return false; \
        } \
    } while (0)

static const axm_mixer_config_t mixer_config = {
    .arm_length_m = 0.174f,
    .thrust_coefficient = 8.54858e-6f,
    .moment_constant = 0.016f,
    .min_motor_speed_rad_s = 0.0f,
    .max_motor_speed_rad_s = 1000.0f,
};

static axm_wrench_t hover_wrench(void) {
    return (axm_wrench_t) {
        .collective_thrust_n = 2.0f * AXM_GRAVITY,
    };
}

static bool test_hover_is_balanced(void) {
    const axm_wrench_t wrench = hover_wrench();
    axm_motor_command_t command = { 0 };

    CHECK(axm_mixer_allocate(&mixer_config, &wrench, &command));
    CHECK(!command.saturated);
    for (unsigned int i = 1; i < AXM_MOTOR_COUNT; ++i) {
        CHECK(fabsf(command.speed_rad_s[i] - command.speed_rad_s[0]) < 0.01f);
    }
    CHECK(fabsf(command.speed_rad_s[0] - 757.5f) < 1.0f);
    return true;
}

static bool test_positive_roll_sign(void) {
    axm_wrench_t wrench = hover_wrench();
    axm_motor_command_t command = { 0 };
    wrench.roll_torque_nm = 0.01f;

    CHECK(axm_mixer_allocate(&mixer_config, &wrench, &command));
    CHECK(command.speed_rad_s[1] > command.speed_rad_s[0]);
    CHECK(command.speed_rad_s[2] > command.speed_rad_s[3]);
    return true;
}

static bool test_positive_pitch_sign(void) {
    axm_wrench_t wrench = hover_wrench();
    axm_motor_command_t command = { 0 };
    wrench.pitch_torque_nm = 0.01f;

    CHECK(axm_mixer_allocate(&mixer_config, &wrench, &command));
    CHECK(command.speed_rad_s[1] > command.speed_rad_s[2]);
    CHECK(command.speed_rad_s[3] > command.speed_rad_s[0]);
    return true;
}

static bool test_positive_yaw_sign(void) {
    axm_wrench_t wrench = hover_wrench();
    axm_motor_command_t command = { 0 };
    wrench.yaw_torque_nm = 0.01f;

    CHECK(axm_mixer_allocate(&mixer_config, &wrench, &command));
    CHECK(command.speed_rad_s[2] > command.speed_rad_s[0]);
    CHECK(command.speed_rad_s[3] > command.speed_rad_s[1]);
    return true;
}

static bool test_speed_saturation(void) {
    axm_mixer_config_t config = mixer_config;
    axm_wrench_t wrench = hover_wrench();
    axm_motor_command_t command = { 0 };
    config.max_motor_speed_rad_s = 700.0f;
    wrench.roll_torque_nm = 1.0f;

    CHECK(axm_mixer_allocate(&config, &wrench, &command));
    CHECK(command.saturated);
    for (unsigned int i = 0; i < AXM_MOTOR_COUNT; ++i) {
        CHECK(command.speed_rad_s[i] <= config.max_motor_speed_rad_s);
        CHECK(command.speed_rad_s[i] >= config.min_motor_speed_rad_s);
    }
    return true;
}

static bool test_invalid_input_is_rejected(void) {
    axm_wrench_t wrench = hover_wrench();
    axm_motor_command_t command = { .speed_rad_s = { 123.0f } };
    const axm_mixer_config_t invalid_config = { 0 };

    CHECK(!axm_mixer_allocate(&invalid_config, &wrench, &command));
    CHECK(command.speed_rad_s[0] == 123.0f);
    CHECK(!axm_mixer_allocate(&mixer_config, NULL, &command));
    CHECK(!axm_mixer_allocate(&mixer_config, &wrench, NULL));
    return true;
}

bool run_mixer_tests(void) {
    const struct {
        const char *name;
        bool (*test)(void);
    } tests[] = {
        { "mixer stationnaire", test_hover_is_balanced },
        { "signe du couple roll positif", test_positive_roll_sign },
        { "signe du couple pitch positif", test_positive_pitch_sign },
        { "signe du couple yaw positif", test_positive_yaw_sign },
        { "saturation des vitesses moteur", test_speed_saturation },
        { "rejet des entrees invalides du mixer", test_invalid_input_is_rejected },
    };

    for (unsigned int i = 0; i < sizeof(tests) / sizeof(tests[0]); ++i) {
        if (!tests[i].test()) {
            fprintf(stderr, "Test en echec : %s\n", tests[i].name);
            return false;
        }
        printf("OK : %s\n", tests[i].name);
    }
    return true;
}
