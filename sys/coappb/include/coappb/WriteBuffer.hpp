// Copyright (C) 2027 COGIP Robotics association <cogip35@gmail.com>
// This file is subject to the terms and conditions of the GNU Lesser
// General Public License v2.1. See the file LICENSE in the top level
// directory for more details.

/// @ingroup     sys_coappb
/// @{
/// @file
/// @brief       EmbeddedProto write buffer filling one block of a CoAP response
/// @author      Mathis Lécrivain <lecrivain.mathis@gmail.com>

#pragma once

#include <cstdint>

// RIOT includes
#include "net/gcoap.h"

// EmbeddedProto includes
#include "WriteBufferInterface.h"

namespace cogip {
namespace coappb {

/// @brief EmbeddedProto write buffer filling one block of a CoAP response
/// @note The whole message is serialized through the buffer, which only copies the bytes of
///       the requested block into the packet: no intermediate buffer is needed.
class WriteBuffer : public EmbeddedProto::WriteBufferInterface
{
  public:
    /// @brief Constructor
    /// @param[in,out] pdu    Response packet, options finished, ready to receive its payload
    /// @param[in,out] slicer Block to fill, initialized from the request
    WriteBuffer(coap_pkt_t& pdu, coap_block_slicer_t& slicer)
        : pdu_(pdu), slicer_(slicer), payload_(pdu.payload)
    {
    }

    /// @brief Does nothing, bytes already copied into the packet cannot be taken back
    void clear() override;

    /// @brief Get the number of bytes serialized so far
    /// @return Serialized bytes, copied into the packet or not
    uint32_t get_size() const override;

    /// @brief Get the largest message the buffer accepts
    /// @return Limit of a 32-bit size, as bytes outside the block are dropped
    uint32_t get_max_size() const override;

    /// @brief Get the number of bytes the buffer still accepts
    /// @return Bytes left before the largest message size
    uint32_t get_available_size() const override;

    /// @brief Serialize one byte
    /// @param[in] byte Byte to append
    /// @return true on success, false if the packet is full
    bool push(const uint8_t byte) override;

    /// @brief Serialize several bytes
    /// @param[in] bytes  Bytes to append
    /// @param[in] length Number of bytes
    /// @return true on success, false if the packet is full
    bool push(const uint8_t* bytes, const uint32_t length) override;

    /// @brief Get the payload size of the response
    /// @return Number of bytes copied into the packet
    uint32_t written() const;

    /// @brief Tell whether a block did not fit in the packet
    /// @return true if bytes of the block were lost
    bool has_overflowed() const;

  private:
    coap_pkt_t& pdu_;             ///< Response packet
    coap_block_slicer_t& slicer_; ///< Block to fill
    const uint8_t* payload_;      ///< Start of the payload in the packet
    bool overflowed_ = false;     ///< Set when the packet is too small for the block
};

} // namespace coappb
} // namespace cogip

/// @}
