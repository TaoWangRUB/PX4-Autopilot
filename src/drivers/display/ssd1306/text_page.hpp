/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file text_page.hpp
 *
 * Renders one line of text into one SSD1306 display page (128 x 8 pixels).
 * Kept free of PX4 dependencies so the layout can be checked on a host.
 */

#pragma once

#include <stdint.h>
#include <string.h>

#include "font_5x7.h"

namespace ssd1306
{

static constexpr int WIDTH = 128;                      ///< display width [px]
static constexpr int PAGES = 8;                        ///< 64 px / 8 px per page
static constexpr int CHAR_CELL = FONT_WIDTH + 1;       ///< glyph plus 1 px spacing
static constexpr int COLS = WIDTH / CHAR_CELL;         ///< 21 characters per line
static constexpr int LEFT_MARGIN = (WIDTH - COLS * CHAR_CELL) / 2;

/**
 * Render up to COLS characters of @p text into @p page.
 * Each byte is one pixel column, bit 0 = top row. Characters outside the
 * font range are shown as '?'. An inverted line keeps the bottom pixel row
 * dark, so it does not merge with the line below.
 */
inline void render_text_page(const char *text, bool inverted, uint8_t page[WIDTH])
{
	memset(page, 0, WIDTH);

	for (int i = 0; i < COLS && text[i] != '\0'; i++) {
		char c = text[i];

		if (c < FONT_FIRST_CHAR || c > FONT_LAST_CHAR) {
			c = '?';
		}

		memcpy(&page[LEFT_MARGIN + i * CHAR_CELL], FONT_5X7[c - FONT_FIRST_CHAR], FONT_WIDTH);
	}

	if (inverted) {
		for (int col = 0; col < WIDTH; col++) {
			page[col] = ~page[col] & 0x7F;
		}
	}
}

} // namespace ssd1306
