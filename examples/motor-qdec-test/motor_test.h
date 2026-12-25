#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "motor_driver.h"

/* Per-motor result kept for the end-of-run report and the config generator. */
typedef struct
{
    const char* label; /* role label ("left"/"right") */
    bool moved;        /* enough movement to judge */
    char side;         /* physical wheel: 'l' or 'r' */
    bool dir_ok;       /* forward command really drove forward */
    bool dir_bad;      /* forward/reverse answers inconsistent (motor won't reverse) */
    int correction;    /* QDEC A/B correction: +1, -1, or 0 if inconclusive */
    bool left_enc;     /* coupled encoder: true = L (TIM4), false = R (TIM3) */
    bool enc_mismatch; /* driven motor id != encoder that responded */
    int32_t fwd;       /* coupled encoder pulses on the forward run */
    int32_t rev;       /* coupled encoder pulses on the reverse run */
} motor_result_t;

/* One single-motor driver per motor id, so the PWMs may sit on different timers. */
typedef struct
{
    motor_driver_t md[2];
} bench_motors_t;

/* cogip-board-h5 motion motors (mirrors motion_motors_params). */
extern const motor_driver_params_t motors_params[2];

int bench_init(bench_motors_t* m, const motor_driver_params_t* params);
void bench_set(bench_motors_t* m, uint8_t id, int32_t duty);
void bench_brake(bench_motors_t* m, uint8_t id);

char identify(bench_motors_t* md);
void test_motor(bench_motors_t* md, uint8_t id, const char* label, char side, motor_result_t* res);
void report(const motor_result_t* r, unsigned n);
bool print_conf(const motor_result_t* r, unsigned n);
void validate(const motor_result_t* r);
