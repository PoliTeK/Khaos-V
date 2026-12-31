#include "st7789/palette_expander.h"
#include <cstring>

namespace st7789
{
namespace
{
    // Writes two pixels with one store. The output is usually in uncached
    // memory, where the number of stores decides how long a chunk takes.
    // `left` lands at the lower address on the little-endian STM32.
    inline void WritePair(Color565* out, Color565 left, Color565 right)
    {
        const uint32_t pair = left.wire | (uint32_t(right.wire) << 16);
        std::memcpy(static_cast<void*>(out), &pair, sizeof(pair));
    }
} // namespace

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
        int32_t        x   = 0;
        if(Bpp == 8)
        {
            for(; x + 1 < width; x += 2, out += 2)
                WritePair(out, lut[src[x]], lut[src[x + 1]]);
            if(x < width) // odd width
                *out++ = lut[src[x]];
        }
        else
        {
            constexpr int PER_BYTE = 8 / Bpp;
            constexpr int MASK     = (1 << Bpp) - 1;
            for(; x + PER_BYTE <= width; x += PER_BYTE)
            {
                const int byte = *src++;
                for(int bit = 0; bit < 8; bit += 2 * Bpp, out += 2)
                    WritePair(out,
                              lut[((byte << bit) >> (8 - Bpp)) & MASK],
                              lut[((byte << (bit + Bpp)) >> (8 - Bpp)) & MASK]);
            }
            // The last byte, if only part of it is used.
            for(int bit = 0; x < width; x++, bit += Bpp)
                *out++ = lut[((*src << bit) >> (8 - Bpp)) & MASK];
        }
    }
}

template void ExpandRows<8>(
    const IndexedCanvas<8>&, const Palette<8>&, int16_t, int16_t, Color565*);
template void ExpandRows<4>(
    const IndexedCanvas<4>&, const Palette<4>&, int16_t, int16_t, Color565*);
template void ExpandRows<2>(
    const IndexedCanvas<2>&, const Palette<2>&, int16_t, int16_t, Color565*);
template void ExpandRows<1>(
    const IndexedCanvas<1>&, const Palette<1>&, int16_t, int16_t, Color565*);

} // namespace st7789
