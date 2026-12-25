// Copyright (C) 2026 COGIP Robotics association <cogip35@gmail.com>
// This file is subject to the terms and conditions of the GNU Lesser
// General Public License v2.1. See the file LICENSE in the top level
// directory for more details.

/// @brief       Motor driver made of one single-motor driver per motor
/// @author      COGIP Robotics

#pragma once

#include "etl/span.h"

#include "MotorDriverInterface.hpp"

namespace cogip {

namespace motor {

/// Routes motor id N to drivers[N] (motor 0 of that driver), for boards where
/// the motor PWMs are not on a single timer.
class MotorDriverSplit : public MotorDriverInterface
{
  public:
    /// @brief Create a split motor driver
    /// @param drivers one single-motor driver per motor id
    explicit MotorDriverSplit(etl::span<MotorDriverInterface* const> drivers) : drivers_(drivers) {}

    int init() override;
    int reset() override;
    int enable(int id) override;
    int disable(int id) override;
    int set_speed(float speed, int id) override;
    int brake(int id) override;

  private:
    /// @brief Driver of a motor id, nullptr if out of range
    MotorDriverInterface* driver(int id) const;

    etl::span<MotorDriverInterface* const> drivers_;
};

} // namespace motor

} // namespace cogip
