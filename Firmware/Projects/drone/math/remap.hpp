#pragma once

#include <algorithm>

/**
* Maps a centered float (roughly within +-1 after scaling) onto the
* 12-bit unsigned DAC range, centered at half scale and clamped.
*/
inline uint16_t remap_to_u12(float v, float scale) {
    float n = v * scale * 0.5f + 2048.0f;
    return static_cast<uint16_t>(std::clamp(n, 0.0f, 4095.0f));
}
