#ifndef BUFFER_H
#define BUFFER_H

#include <cstdint>
#include <cstddef>

class Buffer
{
private:
    uint8_t* buf = nullptr;
    size_t max_n;
    size_t n = 0;
    size_t begin_i = 0;

public:
    explicit Buffer(size_t max_n);

    ~Buffer();

    Buffer(const Buffer& src);

    Buffer(Buffer&& src) noexcept;

    size_t add(const uint8_t* data, size_t size);

    void clear();

    size_t available() const;

    void consume(size_t count);

    uint8_t read();

    const uint8_t* data() const;

    bool matches(const uint8_t* pattern, size_t pattern_length) const;

    const uint8_t& operator[](size_t i) const;
};

#endif  // BUFFER_H
