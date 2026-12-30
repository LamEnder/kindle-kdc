/* 3x5 pixel font shared by the tools (digits and a few capitals). */
#ifndef KDC_TOOLS_FONT_H
#define KDC_TOOLS_FONT_H

#include <stdint.h>
#include <string.h>

static const char *glyph(char c)
{
	switch (c) {
	case '0': return "111101101101111";
	case '1': return "010110010010111";
	case '2': return "111001111100111";
	case '3': return "111001111001111";
	case '4': return "101101111001001";
	case '5': return "111100111001111";
	case '6': return "111100111101111";
	case '7': return "111001001001001";
	case '8': return "111101111101111";
	case '9': return "111101111001111";
	case 'K': return "101101110101101";
	case 'D': return "110101101101110";
	case 'L': return "100100100100111";
	case 'W': return "101101101111101";
	case 'A': return "010101111101101";
	case 'B': return "110101110101110";
	case 'C': return "111100100100111";
	case 'E': return "111100110100111";
	case 'I': return "111010010010111";
	case 'O': return "111101101101111";
	case 'P': return "111101111100100";
	case 'S': return "111100111001111";
	case 'T': return "111010010010010";
	case 'U': return "101101101101111";
	case 'G': return "111100101101111";
	case 'R': return "110101110101101";
	case 'Y': return "101101010010010";
	case 'V': return "101101101101010";
	case '>': return "100010001010100";
	case '+': return "000010111010000";
	default:  return "000000000000000";
	}
}

static void text(uint8_t *img, int w, int x, int y, int scale, const char *s, uint8_t v)
{
	for (; *s; s++, x += 4 * scale) {
		const char *g = glyph(*s);
		for (int r = 0; r < 5; r++)
			for (int c = 0; c < 3; c++)
				if (g[r * 3 + c] == '1')
					for (int yy = 0; yy < scale; yy++)
						memset(img + (size_t)(y + r * scale + yy) * w + x + c * scale, v, (size_t)scale);
	}
}

#endif
