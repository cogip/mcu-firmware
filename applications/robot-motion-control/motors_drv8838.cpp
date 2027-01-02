// Copyright (C) 2026 COGIP Robotics association <cogip35@gmail.com>
// This file is subject to the terms and conditions of the GNU Lesser
// General Public License v2.1. See the file LICENSE in the top level
// directory for more details.

/// @brief       Motion motors on the DRV8838 shield, one single-motor driver per motor
/// @author      COGIP Robotics

#include "motion_motors.hpp"
#include "motor/MotorDriverRIOT.hpp"
#include "motor/MotorDriverSplit.hpp"

namespace cogip {

namespace pf {

namespace motion_control {

/// DRV8838 shield: one driver per motor, the two PWMs are on different timers
/// (PA9 TIM1_CH2, PC2 TIM17_CH1). EN = PWM, PH = direction, nSLEEP = enable.
static const motor_driver_params_t motion_motors_params[] = {
    // Left motor (J1/J3)
    {.mode = MOTOR_DRIVER_1_DIR,
     .pwm_dev = 0,
     .pwm_mode = PWM_LEFT,
     .pwm_frequency = 20000U,
     .pwm_resolution = 500U,
     .brake_inverted = false,
     .enable_inverted = false,
     .nb_motors = 1,
     .motors = {{
         .pwm_channel = 1,
         .gpio_enable = GPIO_PIN(PORT_C, 13),
         .gpio_dir0 = GPIO_PIN(PORT_B, 8),
         .gpio_brake = GPIO_UNDEF,
         .gpio_dir_reverse = 1,
     }},
     .motor_set_post_cb = MOTION_MOTORS_POST_CB},
    // Right motor (J2/J4), mirrored
    {.mode = MOTOR_DRIVER_1_DIR,
     .pwm_dev = 1,
     .pwm_mode = PWM_LEFT,
     .pwm_frequency = 20000U,
     .pwm_resolution = 500U,
     .brake_inverted = false,
     .enable_inverted = false,
     .nb_motors = 1,
     .motors = {{
         .pwm_channel = 0,
         .gpio_enable = GPIO_PIN(PORT_B, 1),
         .gpio_dir0 = GPIO_PIN(PORT_B, 13),
         .gpio_brake = GPIO_UNDEF,
         .gpio_dir_reverse = 0,
     }},
     .motor_set_post_cb = MOTION_MOTORS_POST_CB},
};

cogip::motor::MotorDriverInterface& pf_motion_motor_driver()
{
    static cogip::motor::MotorDriverRIOT left_motor_driver(motion_motors_params[0]);
    static cogip::motor::MotorDriverRIOT right_motor_driver(motion_motors_params[1]);
    static cogip::motor::MotorDriverInterface* const motor_drivers[] = {&left_motor_driver,
                                                                        &right_motor_driver};
    static cogip::motor::MotorDriverSplit motor_driver(motor_drivers);
    return motor_driver;
}

} // namespace motion_control

} // namespace pf

} // namespace cogip
