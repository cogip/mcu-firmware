// Copyright (C) 2026 COGIP Robotics association <cogip35@gmail.com>
// This file is subject to the terms and conditions of the GNU Lesser
// General Public License v2.1. See the file LICENSE in the top level
// directory for more details.

/// @brief       Split motor driver implementation
/// @author      COGIP Robotics

#include <cerrno>

#include "motor/MotorDriverSplit.hpp"

namespace cogip {

namespace motor {

MotorDriverInterface* MotorDriverSplit::driver(int id) const
{
    if (id < 0 || static_cast<size_t>(id) >= drivers_.size()) {
        return nullptr;
    }
    return drivers_[id];
}

int MotorDriverSplit::init()
{
    for (auto d : drivers_) {
        int ret = d->init();
        if (ret) {
            return ret;
        }
    }
    return 0;
}

int MotorDriverSplit::reset()
{
    for (auto d : drivers_) {
        int ret = d->reset();
        if (ret) {
            return ret;
        }
    }
    return 0;
}

int MotorDriverSplit::enable(int id)
{
    auto d = driver(id);
    return d ? d->enable(0) : -EINVAL;
}

int MotorDriverSplit::disable(int id)
{
    auto d = driver(id);
    return d ? d->disable(0) : -EINVAL;
}

int MotorDriverSplit::set_speed(float speed, int id)
{
    auto d = driver(id);
    return d ? d->set_speed(speed, 0) : -EINVAL;
}

int MotorDriverSplit::brake(int id)
{
    auto d = driver(id);
    return d ? d->brake(0) : -EINVAL;
}

} // namespace motor

} // namespace cogip
