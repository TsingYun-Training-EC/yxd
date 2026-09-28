#include "Buffer.h"

#include <cstdlib>
#include <cstring>
#include <algorithm>
#include <cassert>

void Buffer::init(size_t max_n)
{
    assert(this->max_n == 0);
    assert(max_n > 0);
    this->max_n = max_n;

    buf = (uint8_t*)std::malloc(max_n);
    assert(buf != nullptr);
}

size_t Buffer::add(const uint8_t* data, size_t size)
{
    size = std::min(max_n - n, size);
    if (size == 0)
        return 0;

    size_t tail_remaining = max_n - (begin_i + n);
    if (tail_remaining < size)
    {
        std::memmove(&buf[0], &buf[begin_i], n);
        begin_i = 0;
    }

    std::memcpy(&buf[begin_i + n], data, size);
    n += size;

    return size;
}

size_t Buffer::space() const
{
    return max_n - n;
}

void Buffer::clear()
{
    n = 0;
    begin_i = 0;
}

size_t Buffer::available() const
{
    return n;
}
void Buffer::consume(size_t count)
{
    count = std::min(count, available());

    begin_i += count;
    n -= count;
    if (n == 0)
    {
        begin_i = 0;
    }
}

uint8_t Buffer::read()
{
    uint8_t result = buf[begin_i];
    consume(1);

    return result;
}

const uint8_t* Buffer::data() const
{
    return &buf[begin_i];
}

bool Buffer::matches(const uint8_t* pattern, size_t pattern_length) const
{
    if (available() < pattern_length)
    {
        return false;
    }

    for (size_t i = 0; i < pattern_length; i++)
    {
        if (buf[begin_i + i] != pattern[i])
        {
            return false;
        }
    }

    return true;
}

const uint8_t& Buffer::operator[](size_t i) const
{
    assert(i < available());

    return buf[begin_i + i];
}
