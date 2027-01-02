#pragma once

// Project includes
#include "board.h"
#include "motor/MotorDriverInterface.hpp"
#include "motor_driver.h"

namespace cogip {

namespace pf {

namespace motion_control {

#ifndef MOTION_MOTORS_POST_CB
/// Motion control callback on motor_set() call
#define MOTION_MOTORS_POST_CB nullptr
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

/// @brief Driver of the motion motors, provided by the application for its motor shield
/// @return driver routing the MOTOR_LEFT and MOTOR_RIGHT ids
cogip::motor::MotorDriverInterface& pf_motion_motor_driver();

} // namespace motion_control

} // namespace pf

} // namespace cogip
