// Copyright (C) 2027 COGIP Robotics association <cogip35@gmail.com>
// This file is subject to the terms and conditions of the GNU Lesser
// General Public License v2.1. See the file LICENSE in the top level
// directory for more details.

/// @defgroup    sys_coappb CoAP Protobuf module
/// @ingroup     sys
/// @brief       Serve Protobuf messages over CoAP
/// @note        The network stack and its interface are chosen by the board or the application.
/// @note        See `examples/coappb_demo`.
/// @{
/// @file
/// @brief       CoAP server
/// @author      Mathis Lécrivain <lecrivain.mathis@gmail.com>

#pragma once

// RIOT includes
#include "net/gcoap.h"

namespace cogip {
namespace coappb {

/// @brief CoAP server, unique as the gcoap server it starts
class Server
{
  public:
    /// @brief Get the server
    /// @return Unique instance of the server
    static Server& instance();

    Server(const Server&) = delete;
    Server& operator=(const Server&) = delete;

    /// @brief Register the resources of a listener
    /// @note Listeners are registered before start(), so no request is handled while the
    ///       resources are being registered.
    /// @param[in] listener Listener to register, with a static storage duration
    /// @retval 0 Listener registered
    /// @retval -EBUSY Server already started
    int add_listener(gcoap_listener_t& listener);

    /// @brief Start the CoAP server thread
    /// @note Handlers run in this thread: data they share with other threads must be protected.
    /// @retval 0 Server started
    /// @retval -EALREADY Server already started
    /// @retval negative Error code of gcoap_init()
    int start();

  private:
    /// @brief Constructor
    Server() = default;

    bool started_ = false; ///< Set once the CoAP server thread is created
};

} // namespace coappb
} // namespace cogip

/// @}
