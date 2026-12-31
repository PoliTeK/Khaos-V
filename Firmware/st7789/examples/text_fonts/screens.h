#pragma once
#include "st7789/indexed_canvas.h"

// The text test screens. They only use the canvas, so they also show how
// each text call is used. Drawn for 240x240.

/** The screens work at 4 and 8 bpp, so they need the named colours at both.
 *  With a single depth, just write pal4::WHITE or pal8::WHITE. */
template <int Bpp>
constexpr st7789::ColorIndex<Bpp> At(st7789::ColorIndex<4> c)
{
    return st7789::ColorIndex<Bpp>(c.Value());
}

/** Every character of one font on a checkerboard of two backgrounds, with
 *  the font name at the bottom. Expect no character to touch or lose pixels
 *  to its neighbours' cells. */
template <int Bpp>
void DrawGlyphSheet(st7789::IndexedCanvas<Bpp>& c,
                    const st7789::Font&         font,
                    const char*                 name)
{
    using namespace st7789;
    const int16_t cell_w  = c.StringWidth("A", font);
    const int16_t columns = c.Width() / cell_w;
    c.Fill(At<Bpp>(pal4::BLACK));
    for(int i = 0; i < 95; i++) // ' ' to '~'
    {
        const int16_t         col = i % columns, row = i / columns;
        const ColorIndex<Bpp> bg = (col + row) % 2 ? At<Bpp>(pal4::DARK_BLUE) : At<Bpp>(pal4::DARK_GREY);
        c.DrawChar(col * cell_w,
                   row * font.Height(),
                   char(' ' + i),
                   font,
                   At<Bpp>(pal4::WHITE),
                   bg);
    }
    c.DrawStringAligned(name,
                        Font_7x10,
                        daisy::Rectangle(0, 220, c.Width(), 20),
                        daisy::Alignment::centered,
                        At<Bpp>(pal4::YELLOW));
}

/** All nine alignments in one box, plus text with and without a background
 *  over stripes, and text cut off at each side of the screen. */
template <int Bpp>
void DrawAlignmentScreen(st7789::IndexedCanvas<Bpp>& c)
{
    using namespace st7789;
    using daisy::Alignment;
    c.Fill(At<Bpp>(pal4::BLACK));

    // Expect each label to touch the frame on the sides it names.
    const daisy::Rectangle box(20, 20, 200, 90);
    c.DrawRect(19, 19, 202, 92, At<Bpp>(pal4::GREY));
    c.DrawStringAligned("TL", Font_11x18, box, Alignment::topLeft, At<Bpp>(pal4::CYAN));
    c.DrawStringAligned("TC", Font_11x18, box, Alignment::topCentered, At<Bpp>(pal4::CYAN));
    c.DrawStringAligned("TR", Font_11x18, box, Alignment::topRight, At<Bpp>(pal4::CYAN));
    c.DrawStringAligned("CL", Font_11x18, box, Alignment::centeredLeft, At<Bpp>(pal4::GREEN));
    c.DrawStringAligned("CC", Font_11x18, box, Alignment::centered, At<Bpp>(pal4::GREEN));
    c.DrawStringAligned("CR", Font_11x18, box, Alignment::centeredRight, At<Bpp>(pal4::GREEN));
    c.DrawStringAligned("BL", Font_11x18, box, Alignment::bottomLeft, At<Bpp>(pal4::ORANGE));
    c.DrawStringAligned("BC", Font_11x18, box, Alignment::bottomCentered, At<Bpp>(pal4::ORANGE));
    c.DrawStringAligned("BR", Font_11x18, box, Alignment::bottomRight, At<Bpp>(pal4::ORANGE));

    // Stripes show through the first text but not through the second.
    for(int16_t x = 30; x < 210; x += 8)
        c.FillRect(x, 122, 4, 62, At<Bpp>(pal4::DARK_RED));
    c.DrawString(43, 127, "no background", Font_11x18, At<Bpp>(pal4::WHITE));
    c.DrawString(43, 159, "background", Font_11x18, At<Bpp>(pal4::WHITE), At<Bpp>(pal4::DARK_BLUE));

    // Cut off at the left, right, top and bottom edges.
    c.DrawString(-8, 200, "LEFT", Font_16x26, At<Bpp>(pal4::MAGENTA));
    c.DrawString(184, 200, "RIGHT", Font_16x26, At<Bpp>(pal4::MAGENTA));
    c.DrawString(102, -9, "TOP", Font_11x18, At<Bpp>(pal4::MAGENTA));
    c.DrawString(87, 231, "BOTTOM", Font_11x18, At<Bpp>(pal4::MAGENTA));
}

/** A page like the ones a module UI would show: title bar, parameter list
 *  with one row selected, and values lined up on the right. */
template <int Bpp>
void DrawPageScreen(st7789::IndexedCanvas<Bpp>& c)
{
    using namespace st7789;
    using daisy::Alignment;
    using daisy::Rectangle;
    static const char* const names[]  = {"Sigma", "Rho", "Beta", "Rate", "Level"};
    static const char* const values[] = {"10.00", "28.00", "2.67", "0.5 Hz", "80 %"};
    const int                selected = 1;

    c.Fill(At<Bpp>(pal4::BLACK));
    c.FillRect(0, 0, c.Width(), 36, At<Bpp>(pal4::DARK_BLUE));
    c.DrawStringAligned("LORENZ",
                        Font_16x26,
                        Rectangle(0, 0, c.Width(), 36),
                        Alignment::centered,
                        At<Bpp>(pal4::WHITE));

    for(int i = 0; i < 5; i++)
    {
        const Rectangle       row(0, 44 + i * 34, c.Width(), 30);
        const Rectangle       text = row.Reduced(12, 0);
        const ColorIndex<Bpp> fg   = i == selected ? At<Bpp>(pal4::BLACK) : At<Bpp>(pal4::LIGHT_GREY);
        if(i == selected)
            c.FillRect(
                row.GetX(), row.GetY(), row.GetWidth(), row.GetHeight(), At<Bpp>(pal4::ORANGE));
        c.DrawStringAligned(names[i], Font_11x18, text, Alignment::centeredLeft, fg);
        c.DrawStringAligned(values[i], Font_11x18, text, Alignment::centeredRight, fg);
    }
    c.DrawStringAligned("push: edit   turn: select",
                        Font_6x8,
                        Rectangle(0, 218, c.Width(), 20),
                        Alignment::centered,
                        At<Bpp>(pal4::GREY));
}
