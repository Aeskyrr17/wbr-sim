#pragma once

#include <cmath>
#include <cstdint>

constexpr float PI = 3.14159265358979323846f;

namespace Numeric
{
constexpr float Gravity = 9.78f;
constexpr float DegreeToRad = PI / 180.0f;

inline float FloatConstrain(float input, float low, float high)
{
    return high < low ? input : (input > high ? high : (input < low ? low : input));
}

inline float LimitABS(float input, float max)
{
    return FloatConstrain(input, -max, max);
}

inline float LoopFloatConstrain(float input, float low, float high)
{
    if (high < low)
    {
        return input;
    }
    const float range = high - low;
    if (range == 0)
    {
        return low;
    }
    float result = std::fmod(input - low, range);
    if (result < 0)
    {
        result += range;
    }
    return low + result;
}

inline float abs(float value)
{
    return std::fabs(value);
}
} // namespace Numeric
