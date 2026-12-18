#pragma once

#include <cstdint>

namespace jensen {

template <typename T>
constexpr T clamp(T v, T lo, T hi) {
    if (!(v >= lo)) return lo;
    if (!(v <= hi)) return hi;
    return v;
}

constexpr float clamp01(float v) {
    return clamp(v, 0.0f, 1.0f);
}

constexpr float lerp(float a, float b, float t) {
    return a + (b - a) * t;
}

constexpr float lerpClamped(float a, float b, float t) {
    return lerp(a, b, clamp01(t));
}

constexpr float mapRange(float x, float inLo, float inHi, float outLo, float outHi) {
    return (inHi == inLo) ? outLo
                          : outLo + (x - inLo) * (outHi - outLo) / (inHi - inLo);
}

constexpr float mapClamped(float x, float inLo, float inHi, float outLo, float outHi) {
    const float y = mapRange(x, inLo, inHi, outLo, outHi);
    return (outLo <= outHi) ? clamp(y, outLo, outHi) : clamp(y, outHi, outLo);
}

constexpr float approach(float current, float target, float maxDelta) {
    if (maxDelta <= 0.0f) return current;
    const float diff = target - current;
    if (diff > maxDelta) return current + maxDelta;
    if (diff < -maxDelta) return current - maxDelta;
    return target;
}

constexpr float absf(float v) {
    return v < 0.0f ? -v : v;
}

constexpr bool approxEqual(float a, float b, float eps = 1e-4f) {
    return absf(a - b) <= eps;
}

constexpr uint16_t clampU16(int32_t v, uint16_t lo, uint16_t hi) {
    if (v < static_cast<int32_t>(lo)) return lo;
    if (v > static_cast<int32_t>(hi)) return hi;
    return static_cast<uint16_t>(v);
}

}
