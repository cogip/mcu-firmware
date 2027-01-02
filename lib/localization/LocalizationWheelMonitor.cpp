// Copyright (C) 2026 COGIP Robotics association <cogip35@gmail.com>
// This file is subject to the terms and conditions of the GNU Lesser
// General Public License v2.1. See the file LICENSE in the top level
// directory for more details.

#include "localization/LocalizationWheelMonitor.hpp"
#include "log.h"
#ifdef MODULE_TELEMETRY
#include "telemetry/Telemetry.hpp"
#endif
#include "utils.hpp"

namespace cogip {

namespace localization {

int LocalizationWheelMonitor::init()
{
    if (left_encoder_.init()) {
        LOG_ERROR("Left encoder init failed, no left wheel speed\n");
    }
    if (right_encoder_.init()) {
        LOG_ERROR("Right encoder init failed, no right wheel speed\n");
    }
    return localization_.init();
}

void LocalizationWheelMonitor::reset()
{
    localization_.reset();
    left_encoder_.reset();
    right_encoder_.reset();
}

int LocalizationWheelMonitor::update()
{
    const int error = localization_.update();

    left_mm_ = left_encoder_.get_angle_and_reset() * parameters_.left_wheel_diameter_mm.get() *
               parameters_.left_polarity.get();
    right_mm_ = right_encoder_.get_angle_and_reset() * parameters_.right_wheel_diameter_mm.get() *
                parameters_.right_polarity.get();

#ifdef MODULE_TELEMETRY
    telemetry::Telemetry::send<float>(cogip::utils::hash_key("left_wheel_speed"),
                                      left_mm_ * 1000.0f / static_cast<float>(period_ms_));
    telemetry::Telemetry::send<float>(cogip::utils::hash_key("right_wheel_speed"),
                                      right_mm_ * 1000.0f / static_cast<float>(period_ms_));
#endif

    return error;
}

void LocalizationWheelMonitor::send_telemetry()
{
    localization_.send_telemetry();
#ifdef MODULE_TELEMETRY
    using cogip::utils::operator"" _key_hash;
    cogip::telemetry::Telemetry::send<int64_t>("encoder_left"_key_hash, left_encoder_.counter());
    cogip::telemetry::Telemetry::send<int64_t>("encoder_right"_key_hash, right_encoder_.counter());
#endif
}

} // namespace localization

} // namespace cogip
