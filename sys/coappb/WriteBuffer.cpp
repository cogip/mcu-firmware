// Copyright (C) 2027 COGIP Robotics association <cogip35@gmail.com>
// This file is subject to the terms and conditions of the GNU Lesser
// General Public License v2.1. See the file LICENSE in the top level
// directory for more details.

#include "coappb/WriteBuffer.hpp"

namespace cogip {
namespace coappb {

void WriteBuffer::clear() {}

uint32_t WriteBuffer::get_size() const
{
    return static_cast<uint32_t>(slicer_.cur);
}

uint32_t WriteBuffer::get_max_size() const
{
    return UINT32_MAX;
}

uint32_t WriteBuffer::get_available_size() const
{
    return get_max_size() - get_size();
}

bool WriteBuffer::push(const uint8_t byte)
{
    return push(&byte, 1);
}

bool WriteBuffer::push(const uint8_t* bytes, const uint32_t length)
{
    if (coap_blockwise_put_bytes_pkt(&pdu_, &slicer_, bytes, length) < 0) {
        overflowed_ = true;
        return false;
    }

    return true;
}

uint32_t WriteBuffer::written() const
{
    return static_cast<uint32_t>(pdu_.payload - payload_);
}

bool WriteBuffer::has_overflowed() const
{
    return overflowed_;
}

} // namespace coappb
} // namespace cogip
