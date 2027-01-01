// Copyright (C) 2027 COGIP Robotics association <cogip35@gmail.com>
// This file is subject to the terms and conditions of the GNU Lesser
// General Public License v2.1. See the file LICENSE in the top level
// directory for more details.

/// @ingroup     sys_coappb
/// @{
/// @file
/// @brief       CoAP resources handled by C++ functions
/// @note        A handler takes the request and returns the result of its reply, see
///              `examples/coappb_demo`.
/// @author      Mathis Lécrivain <lecrivain.mathis@gmail.com>

#pragma once

#include <cstddef>
#include <cstdint>

// RIOT includes
#include "net/gcoap.h"

// ETL includes
#include "etl/type_traits.h"

#include "coappb/Request.hpp"

namespace cogip {
namespace coappb {

namespace detail {

/// @brief gcoap handler calling a member function
/// @tparam Class   Class of the object stored in the resource
/// @tparam Handler Member function handling the requests
/// @param[in,out] pdu     Request packet, turned into the response
/// @param[out]    buffer  Buffer holding the packet
/// @param[in]     length  Buffer size in bytes
/// @param[in]     context Request context given by gcoap
/// @return Response size in bytes, negative if it cannot be built
template <typename Class, ssize_t (Class::*Handler)(Request&)>
ssize_t handle_member(coap_pkt_t* pdu, uint8_t* buffer, size_t length, coap_request_ctx_t* context)
{
    Request request(*pdu, buffer, length, *context);
    Class& object = *static_cast<Class*>(coap_request_ctx_get_context(context));

    return (object.*Handler)(request);
}

/// @brief gcoap handler calling a free function
/// @tparam Handler Free function handling the requests
/// @param[in,out] pdu     Request packet, turned into the response
/// @param[out]    buffer  Buffer holding the packet
/// @param[in]     length  Buffer size in bytes
/// @param[in]     context Request context given by gcoap
/// @return Response size in bytes, negative if it cannot be built
template <ssize_t (*Handler)(Request&)>
ssize_t handle_free(coap_pkt_t* pdu, uint8_t* buffer, size_t length, coap_request_ctx_t* context)
{
    Request request(*pdu, buffer, length, *context);

    return Handler(request);
}

} // namespace detail

/// @brief Build a resource handled by a member function
/// @tparam Handler Member function handling the requests, `ssize_t (Class::*)(Request&)`
/// @tparam Class   Class of the object
/// @param[in] object  Object the handler is called on, with a static storage duration
/// @param[in] path    Path of the resource, with a static storage duration
/// @param[in] methods OR'ed methods (`COAP_GET`, ...) and flags (`COAP_MATCH_SUBTREE`)
/// @return gcoap resource
template <auto Handler, typename Class>
constexpr coap_resource_t route(Class& object, const char* path, coap_method_flags_t methods)
{
    static_assert(etl::is_same<decltype(Handler), ssize_t (Class::*)(Request&)>::value,
                  "coappb handler must be: ssize_t Class::handler(coappb::Request&), "
                  "Class being the type of the object");

    return {
        .path = path,
        .methods = methods,
        .handler = &detail::handle_member<Class, Handler>,
        .context = &object,
    };
}

/// @brief Build a resource handled by a free function
/// @tparam Handler Free function handling the requests, `ssize_t (*)(Request&)`
/// @param[in] path    Path of the resource, with a static storage duration
/// @param[in] methods OR'ed methods (`COAP_GET`, ...) and flags (`COAP_MATCH_SUBTREE`)
/// @return gcoap resource
template <auto Handler>
constexpr coap_resource_t route(const char* path, coap_method_flags_t methods)
{
    static_assert(etl::is_same<decltype(Handler), ssize_t (*)(Request&)>::value,
                  "coappb handler must be: ssize_t handler(coappb::Request&)");

    return {
        .path = path,
        .methods = methods,
        .handler = &detail::handle_free<Handler>,
        .context = nullptr,
    };
}

} // namespace coappb
} // namespace cogip

/// @}
