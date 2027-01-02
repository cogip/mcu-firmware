// Copyright (C) 2026 COGIP Robotics association <cogip35@gmail.com>
// This file is subject to the terms and conditions of the GNU Lesser
// General Public License v2.1. See the file LICENSE in the top level
// directory for more details.

/// @ingroup     localization
/// @{
/// @file
/// @brief       Localization implementation using SparkFun OTOS sensor
/// @author      Gilles DOFFE <g.doffe@gmail.com>

#pragma once

#include "localization/LocalizationInterface.hpp"
#include "otos/OTOS.hpp"
#include "parameter/ParameterInterface.hpp"

namespace cogip {
namespace localization {

/// @brief 2D localization using the SparkFun OTOS optical tracking sensor.
/// @details
///   Implements LocalizationInterface by reading the absolute pose from
///   the OTOS sensor and computing polar deltas for the control loop.
///   Drop-in replacement for LocalizationDifferential.
class LocalizationOTOS : public LocalizationInterface
{
  public:
    /// @brief OTOS configuration parameters.
    /// @details Holds references to the live linear / angular calibration
    /// scalars and to the mounting pose of the sensor; any runtime change
    /// to these parameters is picked up by update() through the
    /// ParameterInterface::has_changed() poll.
    struct Parameters
    {
        Parameters(const cogip::parameter::ParameterInterface<float>& linear_scalar_,
                   const cogip::parameter::ParameterInterface<float>& angular_scalar_,
                   const cogip::parameter::ParameterInterface<float>& offset_x_mm_,
                   const cogip::parameter::ParameterInterface<float>& offset_y_mm_,
                   const cogip::parameter::ParameterInterface<float>& offset_h_deg_,
                   const cogip::parameter::ParameterInterface<float>& velocity_fusion_tau_ms_,
                   const cogip::parameter::ParameterInterface<float>& accelerometer_fusion_,
                   const cogip::parameter::ParameterInterface<float>& forward_linear_scale_,
                   const cogip::parameter::ParameterInterface<float>& backward_linear_scale_,
                   float period_ms_)
            : linear_scalar(linear_scalar_), angular_scalar(angular_scalar_),
              offset_x_mm(offset_x_mm_), offset_y_mm(offset_y_mm_), offset_h_deg(offset_h_deg_),
              velocity_fusion_tau_ms(velocity_fusion_tau_ms_),
              accelerometer_fusion(accelerometer_fusion_),
              forward_linear_scale(forward_linear_scale_),
              backward_linear_scale(backward_linear_scale_), period_ms(period_ms_)
        {
        }

        const cogip::parameter::ParameterInterface<float>& linear_scalar;
        const cogip::parameter::ParameterInterface<float>& angular_scalar;
        const cogip::parameter::ParameterInterface<float>& offset_x_mm;
        const cogip::parameter::ParameterInterface<float>& offset_y_mm;
        const cogip::parameter::ParameterInterface<float>& offset_h_deg;
        /// Time constant of the speed fusion: below it the speeds follow the pose difference,
        /// above it the chip velocity. 0 uses the pose difference only.
        const cogip::parameter::ParameterInterface<float>& velocity_fusion_tau_ms;
        /// Non-zero feeds the chip accelerometer to its tracking filters
        const cogip::parameter::ParameterInterface<float>& accelerometer_fusion;
        /// Scale of the motion along the heading, moving forward and backward, on top of the chip
        /// linear scalar which both directions share: a pitching chip reads each way differently
        const cogip::parameter::ParameterInterface<float>& forward_linear_scale;
        const cogip::parameter::ParameterInterface<float>& backward_linear_scale;
        float period_ms;
    };

    /// @brief Constructor
    /// @param otos Reference to the OTOS driver instance
    /// @param params OTOS configuration parameters
    explicit LocalizationOTOS(cogip::otos::OTOS& otos, const Parameters& params);

    /// @brief Set the current pose (resets OTOS tracking)
    void set_pose(float x, float y, float O) override;

    /// @brief Set the current pose (resets OTOS tracking)
    void set_pose(const cogip::cogip_defs::Pose& pose) override;

    /// @brief Get the current pose
    const cogip::cogip_defs::Pose& pose() override;

    /// @brief Get the polar delta since last update
    const cogip::cogip_defs::Polar& delta_polar_pose() override;

    /// @brief Initialize the OTOS sensor and run IMU calibration
    /// @return 0 on success, negative on error
    int init() override;

    /// @brief No-op for OTOS (tracks absolute position)
    void reset() override;

    /// @brief Read fresh data from the OTOS sensor. Also polls the
    /// calibration scalars and offsets, and re-programs the chip if they were changed
    /// by the parameter handler since the last cycle.
    /// @return 0 on success, negative on error
    int update() override;

    /// @brief Restart the chip tracking and recalibrate its IMU at the next update, keeping
    /// the pose. The robot must stay still for about 0.6 s.
    void recalibrate() override
    {
        recalibration_requested_ = true;
    }

  private:
    /// @brief Push the current calibration scalars and offsets to the sensor
    /// chip if any of them was changed since the last poll.
    void poll_calibration_changes();

    /// @brief Program the mounting offset on the chip and mark it as handled.
    void apply_offset();

    /// @brief Scale of a motion along the heading, by its direction
    float linear_scale(float linear) const
    {
        return linear < 0 ? params_.backward_linear_scale.get()
                          : params_.forward_linear_scale.get();
    }

    cogip::otos::OTOS& otos_;
    const Parameters params_;
    cogip::cogip_defs::Pose pose_;
    cogip::cogip_defs::Pose prev_pose_;
    cogip::cogip_defs::Polar polar_;
    /// Chip position at the last cycle, the pose integrates its rescaled displacements
    float chip_x_ = 0.0f;
    float chip_y_ = 0.0f;
    bool first_update_;
    volatile bool recalibration_requested_ = false;
    bool recalibrating_ = false;
    uint32_t recalibration_cycles_ = 0;
    float fused_linear_mm_per_s_ = 0.0f;
    float fused_angular_deg_per_s_ = 0.0f;
    float prev_chip_linear_mm_per_s_ = 0.0f;
    float prev_chip_angular_deg_per_s_ = 0.0f;
};

} // namespace localization
} // namespace cogip

/// @}
