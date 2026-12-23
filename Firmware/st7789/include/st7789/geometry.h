#pragma once
#include <cstdint>

namespace st7789
{
/** A pixel position. (0, 0) is the top-left corner; x grows to the right and
 *  y grows downwards. Positions may lie off-screen: drawing calls clip. */
struct Point
{
    int16_t x;
    int16_t y;
};

} // namespace st7789
