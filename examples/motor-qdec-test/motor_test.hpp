#pragma once

#include <cstdint>

#include "motor/MotorDriverRIOT.hpp"
#include "motor/MotorDriverSplit.hpp"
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

/* Motion motors driver parameters of the bench, one per motor id. */
extern const motor_driver_params_t motors_params[2];

/* One single-motor driver per motor id, so the PWMs may sit on different timers. */
class BenchMotors
{
  public:
    explicit BenchMotors(const motor_driver_params_t* params)
        : left_(params[0]), right_(params[1]), driver_(drivers_)
    {
    }

    /// @brief Init both drivers, enable both motors stopped
    /// @return 0 on success, negative on error
    int init();

    cogip::motor::MotorDriverInterface& driver()
    {
        return driver_;
    }

  private:
    cogip::motor::MotorDriverRIOT left_;
    cogip::motor::MotorDriverRIOT right_;
    cogip::motor::MotorDriverInterface* const drivers_[2] = {&left_, &right_};
    cogip::motor::MotorDriverSplit driver_;
};

char identify(cogip::motor::MotorDriverInterface& md);
void test_motor(cogip::motor::MotorDriverInterface& md, uint8_t id, const char* label, char side,
                motor_result_t* res);
void report(const motor_result_t* r, unsigned n);
bool print_conf(const motor_result_t* r, unsigned n);
void validate(const motor_result_t* r);
