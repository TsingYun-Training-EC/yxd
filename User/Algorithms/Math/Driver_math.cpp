#include "Driver_math.h"

#include <cmath>

void Math_Endian_Reverse_16(void *Address)
{
    uint8_t *temp_address_8 = static_cast<uint8_t *>(Address);
    uint16_t *temp_address_16 = static_cast<uint16_t *>(Address);
    *temp_address_16 = static_cast<uint16_t>((temp_address_8[0] << 8) | temp_address_8[1]);
}

void Math_Endian_Reverse_16(void *Source, void *Destination)
{
    uint8_t *temp_source = static_cast<uint8_t *>(Source);
    uint8_t *temp_destination = static_cast<uint8_t *>(Destination);

    temp_destination[0] = temp_source[1];
    temp_destination[1] = temp_source[0];
}

void Math_Endian_Reverse_32(void *Address)
{
    uint8_t *temp_address_8 = static_cast<uint8_t *>(Address);
    uint32_t *temp_address_32 = static_cast<uint32_t *>(Address);
    *temp_address_32 = (static_cast<uint32_t>(temp_address_8[0]) << 24) |
                       (static_cast<uint32_t>(temp_address_8[1]) << 16) |
                       (static_cast<uint32_t>(temp_address_8[2]) << 8) |
                       static_cast<uint32_t>(temp_address_8[3]);
}

void Math_Endian_Reverse_32(void *Source, void *Destination)
{
    uint8_t *temp_source = static_cast<uint8_t *>(Source);
    uint8_t *temp_destination = static_cast<uint8_t *>(Destination);

    temp_destination[0] = temp_source[3];
    temp_destination[1] = temp_source[2];
    temp_destination[2] = temp_source[1];
    temp_destination[3] = temp_source[0];
}

uint8_t Math_Sum_8(uint8_t *Address, uint32_t Length)
{
    uint8_t sum = 0;
    for (uint32_t i = 0; i < Length; i++)
    {
        sum = static_cast<uint8_t>(sum + Address[i]);
    }
    return sum;
}

uint16_t Math_Sum_16(uint16_t *Address, uint32_t Length)
{
    uint16_t sum = 0;
    for (uint32_t i = 0; i < Length; i++)
    {
        sum = static_cast<uint16_t>(sum + Address[i]);
    }
    return sum;
}

uint32_t Math_Sum_32(uint32_t *Address, uint32_t Length)
{
    uint32_t sum = 0;
    for (uint32_t i = 0; i < Length; i++)
    {
        sum += Address[i];
    }
    return sum;
}

float Math_Sinc(float x)
{
    if (Math_Abs(x) <= 2.0f * FLT_EPSILON)
    {
        return 1.0f;
    }

    return sinf(x) / x;
}

float Math_Wrap_Angle_Deg(float angle_deg)
{
    angle_deg = Math_Wrap_Angle_Deg_360(angle_deg);
    return angle_deg >= 180.0f ? angle_deg - 360.0f : angle_deg;
}

float Math_Wrap_Angle_Deg_360(float angle_deg)
{
    float circ_count = std::floor(angle_deg / 360.0f);
    return angle_deg - circ_count * 360.0f;
}

float Math_Wrap_Angle_Rad(float angle_rad)
{
    angle_rad = Math_Wrap_Angle_Rad_360(angle_rad);
    return angle_rad >= PI ? angle_rad - 2.0f * PI : angle_rad;
}

float Math_Wrap_Angle_Rad_360(float angle_rad)
{
    float circ_count = std::floor(angle_rad / (2.0f * PI));
    return angle_rad - circ_count * (2.0f * PI);
}

float Math_Angle_Diff_Deg(float target_deg, float now_deg)
{
    return Math_Wrap_Angle_Deg(target_deg - now_deg);
}

float Math_Deg_To_Rad(float angle_deg)
{
    return angle_deg * DEG2RAD;
}

float Math_Rad_To_Deg(float angle_rad)
{
    return angle_rad * RAD2DEG;
}

float Math_Rpm_To_Rad_S(float rpm)
{
    return rpm * (2.0f * PI / 60.0f);
}

float Math_Rpm_To_Reduced_Rad_S(float rpm, float reduction_rate)
{
    if (reduction_rate <= FLT_EPSILON)
    {
        return 0.0f;
    }

    return Math_Rpm_To_Rad_S(rpm) / reduction_rate;
}

float Math_Ceil_To_Step(float value, float step)
{
    if (step <= FLT_EPSILON)
    {
        return value;
    }

    return ceilf(value / step) * step;
}

float Math_Smoothstep(float x)
{
    if (x < 0.0f)
        return 0.0f;
    else if (x > 1.0f)
        return 1.0f;

    return 3.0f * x * x - 2.0f * x * x * x;
}
