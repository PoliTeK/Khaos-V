#include "st7789/palette_expander.h"

namespace st7789
{
template <int Bpp>
void ExpandRows(const IndexedCanvas<Bpp>& canvas,
                const Palette<Bpp>&       palette,
                int16_t                   y,
                int16_t                   rows,
                Color565*                 out)
{
    const Color565* lut   = palette.Data();
    const int32_t   width = canvas.Width();
    for(int32_t r = 0; r < rows; r++)
    {
        const uint8_t* src = canvas.Row(int16_t(y + r));
        if(Bpp == 8)
        {
            for(int32_t x = 0; x < width; x++)
                *out++ = lut[src[x]];
        }
        else
        {
            for(int32_t x = 0; x + 1 < width; x += 2)
            {
                const uint8_t b = *src++;
                *out++          = lut[b >> 4];
                *out++          = lut[b & 0x0F];
            }
            if(width & 1)
                *out++ = lut[*src >> 4];
        }
    }
}

template void ExpandRows<8>(
    const IndexedCanvas<8>&, const Palette<8>&, int16_t, int16_t, Color565*);
template void ExpandRows<4>(
    const IndexedCanvas<4>&, const Palette<4>&, int16_t, int16_t, Color565*);

} // namespace st7789
