#pragma once
#include <cstdint>
#include "st7789/indexed_canvas.h"
#include "st7789/palette.h"

namespace st7789
{
/** Converts canvas rows to pixels the panel understands, looking up each
 *  index in the palette. The result can be sent over SPI as it is.
 *
 *  @param canvas  Source canvas.
 *  @param palette Colours to use.
 *  @param y       First row to convert.
 *  @param rows    Number of rows. y to y + rows - 1 must be in the canvas.
 *  @param out     Receives rows * canvas.Width() pixels. */
template <int Bpp>
void ExpandRows(const IndexedCanvas<Bpp>& canvas,
                const Palette<Bpp>&       palette,
                int16_t                   y,
                int16_t                   rows,
                Color565*                 out);

extern template void ExpandRows<8>(
    const IndexedCanvas<8>&, const Palette<8>&, int16_t, int16_t, Color565*);
extern template void ExpandRows<4>(
    const IndexedCanvas<4>&, const Palette<4>&, int16_t, int16_t, Color565*);
extern template void ExpandRows<2>(
    const IndexedCanvas<2>&, const Palette<2>&, int16_t, int16_t, Color565*);
extern template void ExpandRows<1>(
    const IndexedCanvas<1>&, const Palette<1>&, int16_t, int16_t, Color565*);

} // namespace st7789
