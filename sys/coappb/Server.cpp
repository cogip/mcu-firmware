// Copyright (C) 2027 COGIP Robotics association <cogip35@gmail.com>
// This file is subject to the terms and conditions of the GNU Lesser
// General Public License v2.1. See the file LICENSE in the top level
// directory for more details.

#include "coappb/Server.hpp"

#include <cerrno>
#include <cinttypes>

// RIOT includes
#include "log.h"

namespace cogip {
namespace coappb {

Server& Server::instance()
{
    static Server server;

    return server;
}

int Server::add_listener(gcoap_listener_t& listener)
{
    if (started_ == true) {
        LOG_ERROR("Cannot add a listener once the server is started\n");
        return -EBUSY;
    }

    gcoap_register_listener(&listener);

    return 0;
}

int Server::start()
{
    kernel_pid_t pid = KERNEL_PID_UNDEF;

    if (started_ == true) {
        return -EALREADY;
    }

    pid = gcoap_init();
    if (pid < 0) {
        LOG_ERROR("Failed to start the server: %" PRIkernel_pid "\n", pid);
        return pid;
    }

    started_ = true;

    return 0;
}

} // namespace coappb
} // namespace cogip
