#include "Buffer.h"

#include <cstdlib>
#include <cstring>
#include <algorithm>
#include <cassert>

Buffer::Buffer(size_t max_n) : max_n(max_n)
{
    assert(max_n > 0);

    buf = (uint8_t*)std::malloc(max_n);
    assert(buf != nullptr);
}

Buffer::~Buffer()
{
    if (buf != nullptr)
    {
        std::free(buf);
        buf = nullptr;
    }
}

Buffer::Buffer(const Buffer& src) : max_n(src.max_n), n(src.n)
{
    buf = (uint8_t*)std::malloc(max_n);
    assert(buf != nullptr);

    begin_i = 0;
    if (src.n > 0)
        std::memcpy(buf, &src.buf[src.begin_i], src.n);
}

Buffer::Buffer(Buffer&& src) noexcept : buf(src.buf), max_n(src.max_n), n(src.n), begin_i(src.begin_i)
{
    src.buf = nullptr;
    src.max_n = 0;
    src.n = 0;
    src.begin_i = 0;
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

    std::memcpy(&buf[begin_i], data, size);
    n += size;

    return size;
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
