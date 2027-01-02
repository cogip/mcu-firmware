// Copyright (C) 2026 COGIP Robotics association <cogip35@gmail.com>
// This file is subject to the terms and conditions of the GNU Lesser
// General Public License v2.1. See the file LICENSE in the top level
// directory for more details.

#pragma once

#include <cstdint>

#include "LocalizationDifferentialParameters.hpp"
#include "LocalizationInterface.hpp"
#include "encoder/EncoderInterface.hpp"

namespace cogip {

namespace localization {

/// Localization that also reads the wheel encoders and sends each wheel speed as telemetry,
/// without using them for the pose. With a robot level sensor, it tells which wheel slips or
/// sticks.
class LocalizationWheelMonitor : public LocalizationInterface
{
  public:
    /// @brief Construct a new wheel monitor
    /// @param localization Localization giving the pose
    /// @param parameters Wheels diameters and encoder polarities
    /// @param left_encoder Left wheel encoder
    /// @param right_encoder Right wheel encoder
    /// @param period_ms Period of the update() calls (ms)
    LocalizationWheelMonitor(LocalizationInterface& localization,
                             const LocalizationDifferentialParameters& parameters,
                             cogip::encoder::EncoderInterface& left_encoder,
                             cogip::encoder::EncoderInterface& right_encoder, uint32_t period_ms)
        : localization_(localization), parameters_(parameters), left_encoder_(left_encoder),
          right_encoder_(right_encoder), period_ms_(period_ms)
    {
    }

    void set_pose(float x, float y, float O) override
    {
        localization_.set_pose(x, y, O);
    }

    void set_pose(const cogip::cogip_defs::Pose& pose) override
    {
        localization_.set_pose(pose);
    }

    const cogip::cogip_defs::Pose& pose() override
    {
        return localization_.pose();
    }

    const cogip::cogip_defs::Polar& delta_polar_pose() override
    {
        return localization_.delta_polar_pose();
    }

    /// @brief Initialize the localization and the encoders
    /// @return the localization init result, an encoder failure only loses the wheel speeds
    int init() override;

    void reset() override;

    /// @brief Update the localization, then send the wheel speeds of the period
    int update() override;

    /// @brief Send the localization telemetry and the encoder counters
    void send_telemetry() override;

    void recalibrate() override
    {
        localization_.recalibrate();
    }

    bool wheel_deltas(float& left_mm, float& right_mm) const override
    {
        left_mm = left_mm_;
        right_mm = right_mm_;
        return true;
    }

  private:
    LocalizationInterface& localization_;
    const LocalizationDifferentialParameters& parameters_;
    cogip::encoder::EncoderInterface& left_encoder_;
    cogip::encoder::EncoderInterface& right_encoder_;
    const uint32_t period_ms_;
    float left_mm_ = 0.0f;
    float right_mm_ = 0.0f;
};

} // namespace localization

} // namespace cogip
