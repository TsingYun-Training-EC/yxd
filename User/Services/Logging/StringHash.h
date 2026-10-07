#ifndef STRING_HASH_H
#define STRING_HASH_H

#include <string_view>

constexpr uint32_t FNV1a32_Constexpr(std::string_view str) noexcept
{
    uint32_t h = 2166136261u;
    for (auto c : str)
    {
        h ^= static_cast<uint8_t>(c);
        h *= 16777619u;
    }
    return h;
}

inline uint32_t FNV1a32(const char* str)
{
    uint32_t h = 2166136261u;
    for (uint32_t i = 0; str[i] != 0; i++)
    {
        h ^= static_cast<uint8_t>(str[i]);
        h *= 16777619u;
    }
    return h;
}

#endif  // STRING_HASH_H
