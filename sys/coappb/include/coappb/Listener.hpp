// Copyright (C) 2027 COGIP Robotics association <cogip35@gmail.com>
// This file is subject to the terms and conditions of the GNU Lesser
// General Public License v2.1. See the file LICENSE in the top level
// directory for more details.

/// @ingroup     sys_coappb
/// @{
/// @file
/// @brief       gcoap listener built from a table of resources
/// @author      Mathis Lécrivain <lecrivain.mathis@gmail.com>

#pragma once

#include <cstddef>

// RIOT includes
#include "net/gcoap.h"

namespace cogip {
namespace coappb {

/// @brief Build a gcoap listener serving a table of resources
/// @tparam N Number of resources
/// @param[in] resources Resources to serve, with a static storage duration
/// @return gcoap listener, to store in a static variable and give to Server::add_listener()
template <size_t N> constexpr gcoap_listener_t listener(const coap_resource_t (&resources)[N])
{
    gcoap_listener_t result = {};

    result.resources = resources;
    result.resources_len = N;

    return result;
}

} // namespace coappb
} // namespace cogip

/// @}
