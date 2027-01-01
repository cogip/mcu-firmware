// Copyright (C) 2027 COGIP Robotics association <cogip35@gmail.com>
// This file is subject to the terms and conditions of the GNU Lesser
// General Public License v2.1. See the file LICENSE in the top level
// directory for more details.

/// @ingroup     examples
/// @{
/// @file
/// @brief       CoAP Protobuf demo: one resource per feature of the coappb module
/// @note        Payloads are the Protobuf messages of PB_CoapDemo.proto, DEMO_RESOURCES lists the
///              resources.
/// @author      Mathis Lécrivain <lecrivain.mathis@gmail.com>

#include <cinttypes>
#include <cstddef>
#include <cstdint>

// RIOT includes
#include "log.h"
#include "shell.h"

#include "coappb/Listener.hpp"
#include "coappb/Request.hpp"
#include "coappb/Route.hpp"
#include "coappb/Server.hpp"

#include "PB_CoapDemo.hpp"

namespace coappb = cogip::coappb;

/// @brief Number of values of the list, enough to need several 1024 bytes blocks
static constexpr uint32_t VALUES_COUNT = 400;

/// @brief Spacing of the values of the list, large enough to give multi-byte varints
static constexpr int32_t VALUE_STEP = 1000000;

/// @brief List message, sized for every value
using PbList = PB_CoapDemoList<VALUES_COUNT>;

/// @brief Text message, sized for the longest path
using PbText = PB_CoapDemoText<CONFIG_NANOCOAP_URI_MAX>;

/// @brief Handlers of the demo, one feature of coappb each
class Demo
{
  public:
    /// @brief Send a message: the value
    /// @param[in,out] request Request to answer
    /// @return Response size in bytes
    ssize_t read(coappb::Request& request)
    {
        PB_CoapDemoValue pb_value;

        pb_value.set_value(value_);

        return request.reply(COAP_CODE_CONTENT, pb_value);
    }

    /// @brief Receive a message: the new value
    /// @param[in,out] request Request to answer, carrying a PB_CoapDemoValue
    /// @return Response size in bytes
    ssize_t write(coappb::Request& request)
    {
        PB_CoapDemoValue pb_value;

        if (request.decode(pb_value) == false) {
            return request.reply(COAP_CODE_BAD_REQUEST);
        }
        value_ = pb_value.get_value();
        LOG_INFO("Value set to %" PRIi32 "\n", value_);

        return request.reply(COAP_CODE_CHANGED);
    }

    /// @brief Send a message larger than one block
    /// @param[in,out] request Request to answer
    /// @return Response size in bytes
    ssize_t list(coappb::Request& request)
    {
        pb_list_.clear();
        for (uint32_t index = 0; index < VALUES_COUNT; index++) {
            pb_list_.add_values(static_cast<int32_t>(index) * VALUE_STEP);
        }

        return request.reply(COAP_CODE_CONTENT, pb_list_);
    }

    /// @brief Read the end of the path, sent back as a text
    /// @param[in,out] request Request to answer
    /// @return Response size in bytes
    ssize_t echo(coappb::Request& request)
    {
        coappb::Path subpath;
        PbText pb_text;

        if (request.get_subpath(subpath) == false) {
            return request.reply(COAP_CODE_BAD_REQUEST);
        }
        pb_text.mutable_text() = subpath.c_str();

        return request.reply(COAP_CODE_CONTENT, pb_text);
    }

    /// @brief Reset the value
    void reset()
    {
        value_ = 0;
    }

  private:
    PbList pb_list_;    ///< List sent by list(), kept off the stack
    int32_t value_ = 0; ///< Value served by read() and set by write()
};

/// @brief Object the handlers are called on
static Demo _demo;

/// @brief Use a free function as a handler, and answer without payload
/// @param[in,out] request Request to answer
/// @return Response size in bytes
static ssize_t _reset(coappb::Request& request)
{
    _demo.reset();
    LOG_INFO("Value reset\n");

    return request.reply(COAP_CODE_CHANGED);
}

/// @brief CoAP resources of the demo
static constexpr coap_resource_t DEMO_RESOURCES[] = {
    // Send a message
    coappb::route<&Demo::read>(_demo, "/demo/read", COAP_GET),
    // Receive a message
    coappb::route<&Demo::write>(_demo, "/demo/write", COAP_PUT),
    // Send a message larger than one block
    coappb::route<&Demo::list>(_demo, "/demo/list", COAP_GET),
    // Serve every path under a prefix
    coappb::route<&Demo::echo>(_demo, "/demo/echo/", COAP_GET | COAP_MATCH_SUBTREE),
    // Use a free function as a handler
    coappb::route<&_reset>("/demo/reset", COAP_POST),
};

/// @brief Listener serving the resources of the demo
static gcoap_listener_t _demo_listener = coappb::listener(DEMO_RESOURCES);

/// @brief Start the CoAP server, then run the shell
/// @return 0 when the shell ends, 1 if the server cannot be started
int main()
{
    char line_buffer[SHELL_DEFAULT_BUFSIZE] = {};
    int ret = 0;

    LOG_INFO("== CoAP Protobuf demo ==\n");

    ret = coappb::Server::instance().add_listener(_demo_listener);
    if (ret < 0) {
        LOG_ERROR("Failed to add the demo listener: %d\n", ret);
        return 1;
    }

    ret = coappb::Server::instance().start();
    if (ret < 0) {
        LOG_ERROR("Failed to start the CoAP server: %d\n", ret);
        return 1;
    }

    shell_run(nullptr, line_buffer, sizeof(line_buffer));

    return 0;
}

/// @}
