// Copyright (C) 2027 COGIP Robotics association <cogip35@gmail.com>
// This file is subject to the terms and conditions of the GNU Lesser
// General Public License v2.1. See the file LICENSE in the top level
// directory for more details.

/// @ingroup     sys_coappb
/// @{
/// @file
/// @brief       CoAP request given to a handler, and the way to answer it
/// @author      Mathis Lécrivain <lecrivain.mathis@gmail.com>

#pragma once

#include <cstddef>
#include <cstdint>

// RIOT includes
#include "net/gcoap.h"

// ETL includes
#include "etl/string.h"

// EmbeddedProto includes
#include "MessageInterface.h"

namespace cogip {
namespace coappb {

/// @brief Path of a request, sized for the longest one gcoap accepts
using Path = etl::string<CONFIG_NANOCOAP_URI_MAX>;

/// @brief CoAP request given to a handler, and the way to answer it
/// @note gcoap builds the response in the buffer holding the request: a handler reads what it
///       needs first, then ends with one reply(), whose result it returns.
class Request
{
  public:
    /// @brief Constructor
    /// @param[in,out] pdu     Request packet, turned into the response by reply()
    /// @param[out]    buffer  Buffer holding the packet
    /// @param[in]     length  Buffer size in bytes
    /// @param[in]     context Request context given by gcoap
    Request(coap_pkt_t& pdu, uint8_t* buffer, size_t length, const coap_request_ctx_t& context)
        : pdu_(pdu), buffer_(buffer), length_(length), context_(context)
    {
    }

    /// @brief Get the request packet
    /// @note Only holds the request until reply() is called.
    /// @return Request packet
    coap_pkt_t& pdu() const;

    /// @brief Get the request context
    /// @return Request context given by gcoap
    const coap_request_ctx_t& context() const;

    /// @brief Decode the payload of the request into a Protobuf message
    /// @note Must be called before reply(), which overwrites the request.
    /// @note A payload cut inside a field tag is not detected.
    /// @param[out] message Decoded message, left with its default values by an empty payload
    /// @return true on success, false if the payload is not a valid message
    bool decode(EmbeddedProto::MessageInterface& message) const;

    /// @brief Get what follows the path of the resource in the path of the request
    /// @note For a COAP_MATCH_SUBTREE resource: a request to `/log/motor` matched by the
    ///       resource `/log/` gives `motor`.
    /// @note Must be called before reply(), which overwrites the request.
    /// @param[out] subpath End of the path, empty when the request targets the resource itself
    /// @return true on success, false if the path of the request cannot be read
    bool get_subpath(Path& subpath) const;

    /// @brief Write a response without payload
    /// @param[in] code Response code, a `COAP_CODE_*` of RIOT
    /// @return Response size in bytes, negative if it cannot be built
    ssize_t reply(unsigned code);

    /// @brief Write a response carrying a Protobuf message
    /// @note Sent by blocks (Block2, RFC 7959) when larger than one: the handler runs again for
    ///       each block, so the message must not change in between.
    /// @param[in] code    Response code, a `COAP_CODE_*` of RIOT
    /// @param[in] message Message to send
    /// @return Response size in bytes, negative if it cannot be built
    ssize_t reply(unsigned code, const EmbeddedProto::MessageInterface& message);

  private:
    coap_pkt_t& pdu_;                   ///< Request packet, then response packet
    uint8_t* buffer_;                   ///< Buffer holding the packet
    size_t length_;                     ///< Buffer size in bytes
    const coap_request_ctx_t& context_; ///< Request context given by gcoap
};

} // namespace coappb
} // namespace cogip

/// @}
