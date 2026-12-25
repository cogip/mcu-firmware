// Project includes
#include "board.h"
#include "motor_driver.h"

namespace cogip {

namespace pf {

namespace motion_control {

#ifndef MOTION_MOTORS_POST_CB
/// Motion control callback on motor_set() call
#define MOTION_MOTORS_POST_CB nullptr
#endif

/* DRV8873 brake pins (cogip-board), a board may override them in its board.h */
#ifndef MOTION_MOTOR0_BRAKE_PIN
#define MOTION_MOTOR0_BRAKE_PIN GPIO_PIN(PORT_C, 8)
#endif
#ifndef MOTION_MOTOR1_BRAKE_PIN
#define MOTION_MOTOR1_BRAKE_PIN GPIO_PIN(PORT_B, 2)
#endif

/**
 * @brief Simulate QDEC on motor_set() calls
 *
 * @param[in] motor_driver      motor driver to which motor is attached
 * @param[in] motor_id          motor ID on driver
 * @param[in] pwm_duty_cycle    Signed PWM duty_cycle to set motor speed and
 * direction
 *
 * @return                      0 on success
 */
void cogip_native_motor_driver_qdec_simulation(const motor_driver_t* motor_driver, uint8_t motor_id,
                                               int32_t pwm_duty_cycle);

#ifdef COGIP_MOTOR_SHIELD_DRV8838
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
#else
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

#endif

} // namespace motion_control

} // namespace pf

} // namespace cogip
