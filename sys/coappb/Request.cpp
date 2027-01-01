// Copyright (C) 2027 COGIP Robotics association <cogip35@gmail.com>
// This file is subject to the terms and conditions of the GNU Lesser
// General Public License v2.1. See the file LICENSE in the top level
// directory for more details.

#include "coappb/Request.hpp"

#include <cstring>

// RIOT includes
#include "log.h"
#include "net/gcoap.h"

// EmbeddedProto includes
#include "Errors.h"

#include "coappb/ReadBuffer.hpp"
#include "coappb/WriteBuffer.hpp"

namespace cogip {
namespace coappb {

/// @brief Add the options of a response carrying a message
/// @param[in,out] pdu    Response packet, initialized
/// @param[in,out] slicer Block of the response
/// @return 0 on success, negative errno code if the options do not fit in the packet
static ssize_t _add_message_options(coap_pkt_t& pdu, coap_block_slicer_t& slicer)
{
    ssize_t ret = coap_opt_add_format(&pdu, COAP_FORMAT_OCTET);
    if (ret < 0) {
        return ret;
    }

    // Placeholder, as gcoap requires: coap_block2_finish() sets the real "more" flag
    ret = coap_opt_add_block2(&pdu, &slicer, true);
    if (ret < 0) {
        return ret;
    }

    ret = coap_opt_finish(&pdu, COAP_OPT_FINISH_PAYLOAD);
    if (ret < 0) {
        return ret;
    }

    return 0;
}

/// @brief Turn a response being built into a response without option nor payload
/// @note gcoap_resp_init() cannot be called again: it reads the request it has overwritten.
/// @param[in,out] pdu  Response packet, initialized
/// @param[in]     code Response code
/// @return Response size in bytes
static ssize_t _reduce_to_code(coap_pkt_t& pdu, uint8_t code)
{
    coap_pkt_set_code(&pdu, code);

    return coap_get_total_hdr_len(&pdu);
}

coap_pkt_t& Request::pdu() const
{
    return pdu_;
}

const coap_request_ctx_t& Request::context() const
{
    return context_;
}

bool Request::decode(EmbeddedProto::MessageInterface& message) const
{
    ReadBuffer buffer(pdu_.payload, pdu_.payload_len);

    message.clear();

    // A message with all its fields at their default value is serialized as an empty payload
    if (pdu_.payload_len == 0) {
        return true;
    }

    return message.deserialize(buffer) == EmbeddedProto::Error::NO_ERRORS;
}

bool Request::get_subpath(Path& subpath) const
{
    char path[CONFIG_NANOCOAP_URI_MAX] = {};
    const char* resource_path = coap_request_ctx_get_path(&context_);
    size_t resource_path_length = 0;

    subpath.clear();

    // Negative when the path does not fit
    if (coap_get_uri_path(&pdu_, path) <= 0) {
        return false;
    }

    if (resource_path != nullptr) {
        resource_path_length = strlen(resource_path);
    }

    if (resource_path_length < strlen(path)) {
        subpath.assign(path + resource_path_length);
    }

    return true;
}

ssize_t Request::reply(unsigned code)
{
    return gcoap_response(&pdu_, buffer_, length_, code);
}

ssize_t Request::reply(unsigned code, const EmbeddedProto::MessageInterface& message)
{
    coap_block_slicer_t slicer = {};

    // The block asked by the request is read first: the response is built in the same buffer
    if (coap_block2_init(&pdu_, &slicer) < 0) {
        return reply(COAP_CODE_BAD_OPTION);
    }

    if (gcoap_resp_init(&pdu_, buffer_, length_, code) < 0) {
        return -1;
    }

    if (_add_message_options(pdu_, slicer) < 0) {
        LOG_ERROR("Response options do not fit in the packet\n");
        return _reduce_to_code(pdu_, COAP_CODE_INTERNAL_SERVER_ERROR);
    }

    WriteBuffer write_buffer(pdu_, slicer);
    if ((message.serialize(write_buffer) != EmbeddedProto::Error::NO_ERRORS) ||
        (write_buffer.has_overflowed() == true)) {
        LOG_ERROR("Failed to serialize the response\n");
        return _reduce_to_code(pdu_, COAP_CODE_INTERNAL_SERVER_ERROR);
    }

    if ((write_buffer.written() == 0) && (slicer.start > 0)) {
        return _reduce_to_code(pdu_, COAP_CODE_BAD_OPTION);
    }

    coap_block2_finish(&slicer);

    if (write_buffer.written() == 0) {
        // Empty message: the payload marker must not be sent without payload
        return (pdu_.payload - buffer_) - static_cast<ssize_t>(COAP_PAYLOAD_MARKER_SIZE);
    }

    return pdu_.payload - buffer_;
}

} // namespace coappb
} // namespace cogip
