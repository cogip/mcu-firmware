// Copyright (C) 2026 COGIP Robotics association <cogip35@gmail.com>
// This file is subject to the terms and conditions of the GNU Lesser
// General Public License v2.1. See the file LICENSE in the top level
// directory for more details.

/// @ingroup     localization
/// @{
/// @file
/// @brief       Localization implementation using SparkFun OTOS sensor
/// @author      Gilles DOFFE <g.doffe@gmail.com>

#include <cmath>

#include "KeyHash.hpp"
#include "localization/LocalizationOTOS.hpp"
#include "log.h"
#include "telemetry/Telemetry.hpp"
#include "trigonometry.h"

namespace cogip {
namespace localization {

LocalizationOTOS::LocalizationOTOS(cogip::otos::OTOS& otos, const Parameters& params)
    : otos_(otos), params_(params), pose_(), prev_pose_(), polar_(), first_update_(true)
{
}

int LocalizationOTOS::init()
{
    int ret = otos_.init();
    if (ret < 0) {
        return ret;
    }
    // Push the initial calibration scalars to the chip and mark them as
    // handled so subsequent update() cycles only react to runtime changes.
    otos_.set_linear_scalar(params_.linear_scalar.get());
    otos_.set_angular_scalar(params_.angular_scalar.get());
    params_.linear_scalar.clear_changed();
    params_.angular_scalar.clear_changed();
    otos_.set_accelerometer_fusion(params_.accelerometer_fusion.get() != 0.0f);
    params_.accelerometer_fusion.clear_changed();

    apply_offset();
    return otos_.calibrate_imu();
}

void LocalizationOTOS::reset()
{
    // OTOS tracks absolute position, no counters to reset
}

void LocalizationOTOS::apply_offset()
{
    otos_.set_offset(params_.offset_x_mm.get(), params_.offset_y_mm.get(),
                     params_.offset_h_deg.get());
    params_.offset_x_mm.clear_changed();
    params_.offset_y_mm.clear_changed();
    params_.offset_h_deg.clear_changed();
}

void LocalizationOTOS::poll_calibration_changes()
{
    if (params_.linear_scalar.has_changed()) {
        otos_.set_linear_scalar(params_.linear_scalar.get());
        params_.linear_scalar.clear_changed();
    }
    if (params_.angular_scalar.has_changed()) {
        otos_.set_angular_scalar(params_.angular_scalar.get());
        params_.angular_scalar.clear_changed();
    }
    if (params_.accelerometer_fusion.has_changed()) {
        otos_.set_accelerometer_fusion(params_.accelerometer_fusion.get() != 0.0f);
        params_.accelerometer_fusion.clear_changed();
    }
    if (params_.offset_x_mm.has_changed() || params_.offset_y_mm.has_changed() ||
        params_.offset_h_deg.has_changed()) {
        apply_offset();
    }
}

void LocalizationOTOS::set_pose(float x, float y, float O)
{
    pose_.set_x(x);
    pose_.set_y(y);
    pose_.set_O(O);
    prev_pose_ = pose_;
    chip_x_ = x;
    chip_y_ = y;
    // While recalibrating the chip position is written back once done
    if (!recalibrating_) {
        otos_.set_position(x, y, O);
    }
}

void LocalizationOTOS::set_pose(const cogip::cogip_defs::Pose& pose)
{
    set_pose(pose.x(), pose.y(), pose.O());
}

const cogip::cogip_defs::Pose& LocalizationOTOS::pose()
{
    return pose_;
}

const cogip::cogip_defs::Polar& LocalizationOTOS::delta_polar_pose()
{
    return polar_;
}

int LocalizationOTOS::update()
{
    // Check whether the host updated the calibration since the last cycle
    // and re-program the chip if needed.
    poll_calibration_changes();

    // Run in this thread so the chip is not read while its tracking restarts
    if (recalibration_requested_) {
        recalibration_requested_ = false;
        otos_.start_imu_calibration();
        recalibrating_ = true;
        recalibration_cycles_ = 0;
        LOG_INFO("OTOS: IMU calibration started\n");
    }
    if (recalibrating_) {
        polar_.set_distance(0.0f);
        polar_.set_angle(0.0f);
        // About 0.6 s expected, give up waiting after 2 s
        constexpr uint32_t max_recalibration_cycles = 100;
        const bool done = otos_.imu_calibration_done();
        if (!done && ++recalibration_cycles_ < max_recalibration_cycles) {
            return 0;
        }
        if (!done) {
            LOG_ERROR("OTOS: IMU calibration timeout\n");
        }
        recalibrating_ = false;
        // Restart the tracking filters only once the new IMU bias is known
        otos_.reset_tracking();
        otos_.set_position(pose_.x(), pose_.y(), pose_.O());
        prev_pose_ = pose_;
        chip_x_ = pose_.x();
        chip_y_ = pose_.y();
        first_update_ = true;
        LOG_INFO("OTOS: recalibrated\n");
        return 0;
    }

    int ret = otos_.update();
    if (ret < 0) {
        return ret;
    }

    const auto& otos_pose = otos_.pose();

    // Store previous pose for delta computation
    prev_pose_ = pose_;

    // The chip scalar is shared by both directions: its displacement along the heading is
    // rescaled per direction and integrated, the heading is the chip one
    const float chip_dx = otos_pose.x - chip_x_;
    const float chip_dy = otos_pose.y - chip_y_;
    chip_x_ = otos_pose.x;
    chip_y_ = otos_pose.y;
    const float heading_rad = DEG2RAD(prev_pose_.O());
    const float chip_linear = chip_dx * cos(heading_rad) + chip_dy * sin(heading_rad);
    // Above 5 m/s the chip pose was set elsewhere, it is taken as is
    constexpr float max_displacement_mm_per_s = 5000.0f;
    if (first_update_ ||
        hypot(chip_dx, chip_dy) > max_displacement_mm_per_s * params_.period_ms / 1000.0f) {
        pose_.set_x(otos_pose.x);
        pose_.set_y(otos_pose.y);
    } else {
        const float correction = (linear_scale(chip_linear) - 1.0f) * chip_linear;
        pose_.set_x(pose_.x() + chip_dx + correction * cos(heading_rad));
        pose_.set_y(pose_.y() + chip_dy + correction * sin(heading_rad));
    }
    pose_.set_O(otos_pose.h);

    // On first update, no meaningful delta
    if (first_update_) {
        polar_.set_distance(0.0f);
        polar_.set_angle(0.0f);
        fused_linear_mm_per_s_ = 0.0f;
        fused_angular_deg_per_s_ = 0.0f;
        const auto& velocity = otos_.velocity();
        const float heading_now_rad = DEG2RAD(pose_.O());
        prev_chip_linear_mm_per_s_ =
            velocity.x * cos(heading_now_rad) + velocity.y * sin(heading_now_rad);
        prev_chip_linear_mm_per_s_ *= linear_scale(prev_chip_linear_mm_per_s_);
        prev_chip_angular_deg_per_s_ = velocity.h;
        first_update_ = false;
        return 0;
    }

    // Compute linear delta by projecting displacement onto heading direction
    // (matches the convention of LocalizationDifferential where positive = forward)
    float delta_linear = chip_linear * linear_scale(chip_linear);

    // Compute angular delta, normalized to [-180, 180]
    float delta_angular = limit_angle_deg(pose_.O() - prev_pose_.O());

    // The chip updates its pose faster than this loop and not in sync, so a pose difference
    // sometimes holds one chip update more. The chip velocity has no such step but is biased
    // at low speed. A complementary filter keeps the slow part of the former and the fast
    // part of the latter.
    const auto& velocity = otos_.velocity();
    const float heading_now_rad = DEG2RAD(pose_.O());
    float chip_linear_mm_per_s =
        velocity.x * cos(heading_now_rad) + velocity.y * sin(heading_now_rad);
    telemetry::Telemetry::send<float>(cogip::utils::hash_key("otos_linear_speed"),
                                      chip_linear_mm_per_s);
    chip_linear_mm_per_s *= linear_scale(chip_linear_mm_per_s);
    telemetry::Telemetry::send<float>(cogip::utils::hash_key("otos_angular_speed"), velocity.h);
    telemetry::Telemetry::send<float>(cogip::utils::hash_key("otos_velocity_x"), velocity.x);
    telemetry::Telemetry::send<float>(cogip::utils::hash_key("otos_velocity_y"), velocity.y);
    // Compared to the wheel acceleration, it shows the gravity seen by a pitching chip
    const auto& acceleration = otos_.acceleration();
    telemetry::Telemetry::send<float>(cogip::utils::hash_key("otos_linear_acceleration"),
                                      acceleration.x * cos(heading_now_rad) +
                                          acceleration.y * sin(heading_now_rad));
    const float period_s = params_.period_ms / 1000.0f;
    const float pose_linear_mm_per_s = delta_linear / period_s;
    const float pose_angular_deg_per_s = delta_angular / period_s;
    const float tau_ms = params_.velocity_fusion_tau_ms.get();
    const float chip_weight = tau_ms / (tau_ms + params_.period_ms);
    fused_linear_mm_per_s_ =
        chip_weight * (fused_linear_mm_per_s_ + chip_linear_mm_per_s - prev_chip_linear_mm_per_s_) +
        (1.0f - chip_weight) * pose_linear_mm_per_s;
    fused_angular_deg_per_s_ =
        chip_weight * (fused_angular_deg_per_s_ + velocity.h - prev_chip_angular_deg_per_s_) +
        (1.0f - chip_weight) * pose_angular_deg_per_s;
    prev_chip_linear_mm_per_s_ = chip_linear_mm_per_s;
    prev_chip_angular_deg_per_s_ = velocity.h;
    delta_linear = fused_linear_mm_per_s_ * period_s;
    delta_angular = fused_angular_deg_per_s_ * period_s;

    polar_.set_distance(delta_linear);
    polar_.set_angle(delta_angular);

    return 0;
}

} // namespace localization
} // namespace cogip

/// @}
