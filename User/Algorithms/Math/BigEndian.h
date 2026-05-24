#ifndef BIG_ENDIAN_H
#define BIG_ENDIAN_H

#include <cstdint>

/**
 * @brief 转换为大端序
 * @tparam T 原始数据类型
 */
template<typename T>
struct __packed BigEndian
{
private:
    uint8_t data[sizeof(T)];

public:
    BigEndian() : BigEndian(T{})
    {
    }

    BigEndian(const T& value)
    {
        set(value);
    }

    const T& operator=(const T& value)
    {
        set(value);
        return value;
    }

    operator T() const
    {
        return get();
    }

private:
    void set(const T& value)
    {
        const uint8_t* value_data = (const uint8_t*)&value;
        for (size_t i = 0; i < sizeof(T); i++)
        {
            data[sizeof(T) - 1 - i] = value_data[i];
        }
    }

    T get() const
    {
        T value;
        uint8_t* value_data = (uint8_t*)&value;
        for (size_t i = 0; i < sizeof(T); i++)
        {
            value_data[i] = data[sizeof(T) - 1 - i];
        }
        return value;
    }
};

#endif  // BIG_ENDIAN_H
