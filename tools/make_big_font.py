#!/usr/bin/env python3
"""Make big_font.h, the large smooth font for the display.

Needs Pillow and DejaVuSansCondensed-Bold.ttf (https://dejavu-fonts.github.io).
  tools/make_big_font.py DejaVuSansCondensed-Bold.ttf > arduino/rtd-reader-c3/big_font.h
"""
import sys
from PIL import Image, ImageDraw, ImageFont

SIZE = 62      # pixels per em; digits are about 45 pixels high
CHARS = " %-.0123456789Cehimnrsv\u00b0"

font = ImageFont.truetype(sys.argv[1], SIZE, layout_engine=ImageFont.Layout.BASIC)
boxes = [font.getbbox(c, anchor="ls") for c in CHARS if c != " "]
top, bottom = min(b[1] for b in boxes), max(b[3] for b in boxes)
height = bottom - top

data, glyphs = [], []
for c in CHARS:
    advance = round(font.getlength(c))
    im = Image.new("L", (advance, height), 0)
    ImageDraw.Draw(im).text((0, -top), c, font=font, fill=255, anchor="ls")
    im = im.point(lambda v: (v + 8) // 17)  # 16 shades
    x0, y0, x1, y1 = im.getbbox() or (0, 0, 0, 0)
    glyphs.append((c, len(data), x0, y0, x1 - x0, y1 - y0, advance))
    for y in range(y0, y1):
        row = [im.getpixel((x, y)) for x in range(x0, x1)]
        row += [0] * (len(row) % 2)
        data += [row[i] << 4 | row[i + 1] for i in range(0, len(row), 2)]

print(f"""// Large smooth font for the display: DejaVu Sans Condensed Bold, {SIZE} pixels per em.
// Only these characters: {CHARS.strip().replace(chr(176), "")} and the degree sign
// License: see THIRD_PARTY_LICENSES.md
//
// Made by tools/make_big_font.py, do not edit.

#pragma once
#include <Arduino.h>

constexpr int BIG_HEIGHT = {height};

struct BigGlyph {{
  uint8_t code;     // Latin-1, so the degree sign is 0xB0
  uint16_t start;   // in BIG_PIXELS
  uint8_t left;     // empty columns before the pixels
  uint8_t top;      // empty rows above them
  uint8_t width;    // of the pixels; each row starts on a new byte
  uint8_t height;
  uint8_t advance;  // to the next character
}};

const BigGlyph BIG_GLYPHS[] = {{""")
for c, start, left, y0, width, rows, advance in glyphs:
    print(f"  {{ 0x{ord(c):02X}, {start}, {left}, {y0}, {width}, {rows}, {advance} }},")
print("};\n\n// Two pixels per byte, the left one in the high half: 0 = background, 15 = text\nconst uint8_t BIG_PIXELS[] = {")
for i in range(0, len(data), 24):
    print("  " + ",".join(f"0x{b:02x}" for b in data[i:i + 24]) + ",")
print("};")
