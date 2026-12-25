// Copyright (C) 2026 COGIP Robotics association <cogip35@gmail.com>
// This file is subject to the terms and conditions of the GNU Lesser
// General Public License v2.1. See the file LICENSE in the top level
// directory for more details.

/// @brief       Motion motors on the DRV8873 shield, both on a single driver
/// @author      COGIP Robotics

#include "motion_motors.hpp"
#include "motor/MotorDriverDRV8873.hpp"

namespace cogip {

namespace pf {

namespace motion_control {

/* DRV8873 brake pins (cogip-board), a board may override them in its board.h */
#ifndef MOTION_MOTOR0_BRAKE_PIN
#define MOTION_MOTOR0_BRAKE_PIN GPIO_PIN(PORT_C, 8)
#endif
#ifndef MOTION_MOTOR1_BRAKE_PIN
#define MOTION_MOTOR1_BRAKE_PIN GPIO_PIN(PORT_B, 2)
#endif

/// Motion control motors
static const motor_driver_params_t motion_motors_params = {
    .mode = MOTOR_DRIVER_1_DIR_BRAKE,
    .pwm_dev = 0,
    .pwm_mode = PWM_LEFT,
    .pwm_frequency = 20000U,
    .pwm_resolution = 500U,
    .brake_inverted = true,
    .enable_inverted = false,
    .nb_motors = 2,
    .motors =
        {
            // Left motor
            {
                .pwm_channel = 0,
                .gpio_enable = GPIO_PIN(PORT_A, 10),
                .gpio_dir0 = GPIO_PIN(PORT_C, 6),
                .gpio_brake = MOTION_MOTOR0_BRAKE_PIN,
                .gpio_dir_reverse = 1,
            },
            // Right motor
            {
                .pwm_channel = 1,
                .gpio_enable = GPIO_PIN(PORT_B, 1),
                .gpio_dir0 = GPIO_PIN(PORT_B, 10),
                .gpio_brake = MOTION_MOTOR1_BRAKE_PIN,
                .gpio_dir_reverse = 0,
            },
        },
    .motor_set_post_cb = MOTION_MOTORS_POST_CB};

cogip::motor::MotorDriverInterface& pf_motion_motor_driver()
{
    static cogip::motor::MotorDriverDRV8873 motor_driver(motion_motors_params);
    return motor_driver;
}

} // namespace motion_control

} // namespace pf

} // namespace cogip
