// Copyright (C) 2027 COGIP Robotics association <cogip35@gmail.com>
// This file is subject to the terms and conditions of the GNU Lesser
// General Public License v2.1. See the file LICENSE in the top level
// directory for more details.

#include "coappb/ReadBuffer.hpp"

namespace cogip {
namespace coappb {

uint32_t ReadBuffer::get_size() const
{
    return size_ - read_index_;
}

uint32_t ReadBuffer::get_max_size() const
{
    return size_;
}

bool ReadBuffer::peek(uint8_t& byte) const
{
    if (read_index_ >= size_) {
        return false;
    }

    byte = data_[read_index_];

    return true;
}

bool ReadBuffer::advance()
{
    return advance(1);
}

bool ReadBuffer::advance(const uint32_t n_bytes)
{
    if (n_bytes > get_size()) {
        return false;
    }

    read_index_ += n_bytes;

    return true;
}

bool ReadBuffer::pop(uint8_t& byte)
{
    if (peek(byte) == false) {
        return false;
    }

    read_index_++;

    return true;
}

} // namespace coappb
} // namespace cogip
