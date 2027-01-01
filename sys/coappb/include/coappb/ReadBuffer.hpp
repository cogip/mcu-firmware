// Copyright (C) 2027 COGIP Robotics association <cogip35@gmail.com>
// This file is subject to the terms and conditions of the GNU Lesser
// General Public License v2.1. See the file LICENSE in the top level
// directory for more details.

/// @ingroup     sys_coappb
/// @{
/// @file
/// @brief       EmbeddedProto read buffer over the payload of a CoAP request
/// @author      Mathis Lécrivain <lecrivain.mathis@gmail.com>

#pragma once

#include <cstdint>

// EmbeddedProto includes
#include "ReadBufferInterface.h"

namespace cogip {
namespace coappb {

/// @brief EmbeddedProto read buffer over the payload of a CoAP request
/// @note The payload is read in place, without copy.
class ReadBuffer : public EmbeddedProto::ReadBufferInterface
{
  public:
    /// @brief Constructor
    /// @param[in] data Payload of the request, must outlive the buffer
    /// @param[in] size Payload size in bytes
    ReadBuffer(const uint8_t* data, uint32_t size) : data_(data), size_(size) {}

    /// @brief Get the number of bytes left to read
    /// @return Number of unread bytes
    uint32_t get_size() const override;

    /// @brief Get the payload size
    /// @return Payload size in bytes
    uint32_t get_max_size() const override;

    /// @brief Read the next byte without consuming it
    /// @param[out] byte Next byte, untouched when the buffer is empty
    /// @return true if a byte was read
    bool peek(uint8_t& byte) const override;

    /// @brief Consume the next byte
    /// @return true if a byte was consumed
    bool advance() override;

    /// @brief Consume several bytes
    /// @param[in] n_bytes Number of bytes to consume
    /// @return true if the buffer held at least n_bytes, nothing is consumed otherwise
    bool advance(const uint32_t n_bytes) override;

    /// @brief Read and consume the next byte
    /// @param[out] byte Next byte, untouched when the buffer is empty
    /// @return true if a byte was read
    bool pop(uint8_t& byte) override;

  private:
    const uint8_t* data_;     ///< Payload of the request
    uint32_t size_;           ///< Payload size in bytes
    uint32_t read_index_ = 0; ///< Number of bytes already consumed
};

} // namespace coappb
} // namespace cogip

/// @}
