/*
 * Copyright (C) 2026 COGIP Robotics association
 *
 * This file is subject to the terms and conditions of the GNU Lesser
 * General Public License v2.1. See the file LICENSE in the top level
 * directory for more details.
 */

/**
 * @file
 * @brief       Motion motors parameters of the PAMI DRV8838 motor board
 *
 * Each DRV8838 is driven in PH/EN mode: the PWM goes to EN, the direction
 * GPIO to PH and the enable GPIO to nSLEEP (active high). The PWM pins of the
 * two motors share no timer, hence one motor driver per motor.
 *
 * The direction of both motors is reversed so that a positive speed order
 * gives a positive speed with the encoders polarities of the PAMI robots
 * (left -1, right +1, motor 1 on the left).
 *
 * | Signal | Motor 1         | Motor 2          |
 * |--------|-----------------|------------------|
 * | EN     | PA9 (TIM1_CH2)  | PC2 (TIM17_CH1)  |
 * | PH     | PB8             | PB13             |
 * | nSLEEP | PC13            | PB1              |
 *
 * @author      Mathis Lécrivain <lecrivain.mathis@gmail.com>
 */

#pragma once

// Project includes
#include "board.h"
#include "motor_driver.h"

#ifndef CPU_FAM_STM32H5
#error "The DRV8838 motor board is only described for the STM32H5 module (cogip-board-h5)"
#endif

/// The motor board has one motor driver per motor
#define MOTION_MOTOR_DRIVER_PER_MOTOR 1

namespace cogip {

namespace pf {

namespace motion_control {

#ifndef MOTION_MOTORS_POST_CB
/// Motion control callback on motor_set() call
#define MOTION_MOTORS_POST_CB nullptr
#endif

/// Motor driver parameters of one DRV8838
#define MOTION_MOTOR_DRV8838_PARAMS(pwm, channel, enable_pin, dir_pin)                             \
    {                                                                                              \
        .mode = MOTOR_DRIVER_1_DIR,                                                                \
        .pwm_dev = (pwm),                                                                          \
        .pwm_mode = PWM_LEFT,                                                                      \
        .pwm_frequency = 20000U,                                                                   \
        .pwm_resolution = 500U,                                                                    \
        .brake_inverted = false,                                                                   \
        .enable_inverted = false,                                                                  \
        .nb_motors = 1,                                                                            \
        .motors =                                                                                  \
            {                                                                                      \
                {                                                                                  \
                    .pwm_channel = (channel),                                                      \
                    .gpio_enable = (enable_pin),                                                   \
                    .gpio_dir0 = (dir_pin),                                                        \
                    .gpio_dir1 = GPIO_UNDEF,                                                       \
                    .gpio_dir_reverse = 1,                                                         \
                },                                                                                 \
            },                                                                                     \
        .motor_set_post_cb = MOTION_MOTORS_POST_CB,                                                \
    }

/// Motion control motors, motor 1 then motor 2
static const motor_driver_params_t motion_motors_params[] = {
    MOTION_MOTOR_DRV8838_PARAMS(PWM_DEV(0), 1, GPIO_PIN(PORT_C, 13), GPIO_PIN(PORT_B, 8)),
    MOTION_MOTOR_DRV8838_PARAMS(PWM_DEV(1), 0, GPIO_PIN(PORT_B, 1), GPIO_PIN(PORT_B, 13)),
};

} // namespace motion_control

} // namespace pf

} // namespace cogip
