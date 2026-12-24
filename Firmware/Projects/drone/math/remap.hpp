#pragma once

#include <algorithm>

/**
 *  Maps a value `v` in range [-1, 1] to the DAC range [0, 4096-1].
 *  The result is clamped so that, even if `v` exceeds the range above,
 *  it remains inside the DAC range.
 */
inline uint16_t map_to_dac(float v) {
    constexpr float MAX = static_cast<float>(1 << 12);
    float n = (v + 1.0f) * 0.5f * (MAX - 1.0f);
    float c = std::clamp(n, 0.0f, MAX - 1.0f);
    return static_cast<uint16_t>(c);
}

template<class I>
inline I map_to_integer(float v, I min, I max) {
    float n = (v + 1.0f) * 0.5f * (max - min) + min;
    return static_cast<I>(n);
}
