/*
 * Copyright (C) 2026 COGIP Robotics association
 *
 * This file is subject to the terms and conditions of the GNU Lesser
 * General Public License v2.1. See the file LICENSE in the top level
 * directory for more details.
 */

/**
 * @file
 * @brief       Motion motors parameters of the selected motor board
 *
 * The motor board is selected by a pseudo-module of the platform:
 * - none (default): DRV8873 board, one motor driver for the two motors;
 * - pf_motion_motor_board_drv8838: PAMI board with two DRV8838, one motor
 *   driver per motor.
 *
 * @author      Mathis Lécrivain <lecrivain.mathis@gmail.com>
 */

#pragma once

#ifdef MODULE_PF_MOTION_MOTOR_BOARD_DRV8838
#include "motion_motors_params_drv8838.hpp"
#else
#include "motion_motors_params_drv8873.hpp"
#endif
