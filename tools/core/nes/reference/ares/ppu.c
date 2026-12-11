/*
 * The NES's PPU (2C02, NTSC), ported to C from ares (commit 99a40a4): ares/fc/ppu/ (ppu.cpp, memory.cpp,
 * render.cpp, scroll.cpp, sprite.cpp, model.cpp with the RP2C02's raster). See nes.h for ares's licence and what
 * differs: here renderScanline is a state machine of (line, dot).
 *
 *   ares
 *
 *   Copyright (c) 2004-2025 ares team, Near et al
 *
 *   Permission to use, copy, modify, and/or distribute this software for any
 *   purpose with or without fee is hereby granted, provided that the above
 *   copyright notice and this permission notice appear in all copies.
 *
 *   THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 *   WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 *   MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 *   ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 *   WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 *   ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 *   OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 */
#include <math.h>
#include <string.h>

#include "nes.h"

#define P (nes.ppu)

void nes_nmi_line(bool line);       // (nes.c: the CPU's NMI input, edge-sensitive)

// the RP2C02's raster (model.cpp)
#define VLINES 262
#define VBLANK_SCANLINE 241
#define CANVAS_HEIGHT 242

static const uint8_t cgramBootValue[32] = {
	0x09, 0x01, 0x00, 0x01, 0x00, 0x02, 0x02, 0x0D,
	0x08, 0x10, 0x08, 0x24, 0x00, 0x00, 0x04, 0x2C,
	0x09, 0x01, 0x34, 0x03, 0x00, 0x04, 0x00, 0x14,
	0x08, 0x3A, 0x00, 0x02, 0x00, 0x20, 0x2C, 0x08,
};

// ---- the scroll registers' fields (ppu.hpp's BitRanges) ----

#define TILE_X(r) ((r) & 0x1f)
#define TILE_Y(r) (((r) >> 5) & 0x1f)
#define NT_X(r) (((r) >> 10) & 1)
#define NT_Y(r) (((r) >> 11) & 1)
#define FINE_Y(r) (((r) >> 12) & 7)
#define NAMETABLE(r) (((r) >> 10) & 3)
#define ATTR_X(r) (((r) >> 2) & 7)
#define ATTR_Y(r) (((r) >> 7) & 7)

static inline uint16_t set_field(uint16_t r, int low, int bits, unsigned value)
{
	const uint16_t mask = (uint16_t)(((1u << bits) - 1) << low);
	return (uint16_t)((r & ~mask) | ((value << low) & mask));
}

#define SET_TILE_X(r, x) ((r) = set_field((r), 0, 5, (x)))
#define SET_TILE_Y(r, x) ((r) = set_field((r), 5, 5, (x)))
#define SET_NT_X(r, x) ((r) = set_field((r), 10, 1, (x)))
#define SET_NT_Y(r, x) ((r) = set_field((r), 11, 1, (x)))
#define SET_FINE_Y(r, x) ((r) = set_field((r), 12, 3, (x)))
#define SET_NAMETABLE(r, x) ((r) = set_field((r), 10, 2, (x)))

// the sprite evaluation's counters (ppu.hpp's BitRanges on oamAddress and oamTempCounter)
#define MAIN_TIMING() (P.oamAddress & 3)
#define SET_MAIN_TIMING(x) (P.oamAddress = (uint8_t)((P.oamAddress & ~3) | ((x) & 3)))
#define MAIN_INDEX() (P.oamAddress >> 2)
#define SET_MAIN_INDEX(x) (P.oamAddress = (uint8_t)((P.oamAddress & 3) | ((x) & 0x3f) << 2))
#define TEMP_TIMING() (P.oamTempCounter & 3)
#define TEMP_INDEX() ((P.oamTempCounter >> 2) & 7)

static inline uint8_t inc_main_index(void)    // ++oamMainCounterIndex: the new value
{
	SET_MAIN_INDEX(MAIN_INDEX() + 1);
	return MAIN_INDEX();
}

// ---- model.cpp ----

static bool evaluatesSprites(uint32_t y) { return y < 240; }   // (the RP2C02 evaluates only on visible lines)
static bool restrictsOAM(uint32_t y) { return evaluatesSprites(y) || y == VLINES - 1; }

uint32_t nes_palette(uint16_t input)
{
	const double saturation = 1.5, hue = 0.0, contrast = 1.0, brightness = 1.0, gamma = 2.2;
	const int color = input & 0x0f, level = color < 0xe ? (input >> 4 & 3) : 1;
	static const double black = 0.518, white = 1.962, attenuation = 0.746;
	static const double levels[8] = { 0.350, 0.518, 0.962, 1.550, 1.094, 1.506, 1.962, 1.962 };
	const double loAndHi[2] = { levels[level + 4 * (color == 0x0)], levels[level + 4 * (color < 0xd)] };
	double y = 0.0, i = 0.0, q = 0.0;
#define WAVE(phase, c) (((c) + (phase) + 8) % 12 < 6)
	for (int phase = 0; phase < 12; phase++)
	{
		double spot = loAndHi[WAVE(phase, color)];
		if (((input & 0x040) && WAVE(phase, 12)) || ((input & 0x080) && WAVE(phase, 4))
			|| ((input & 0x100) && WAVE(phase, 8)))
			spot *= attenuation;
		double value = (spot - black) / (white - black);
		value = (value - 0.5) * contrast + 0.5;
		value *= brightness / 12.0;
		y += value;
		i += value * cos((3.14159265358979323846 / 6.0) * (phase + hue));
		q += value * sin((3.14159265358979323846 / 6.0) * (phase + hue));
	}
#undef WAVE
	i *= saturation;
	q *= saturation;
	double rgb[3] = { y + 0.946882 * i + 0.623557 * q, y + -0.274788 * i + -0.635691 * q,
		y + -1.108545 * i + 1.709007 * q };
	uint32_t out = 0;
	for (int k = 0; k < 3; k++)
	{
		double v = rgb[k] < 0.0 ? 0.0 : pow(rgb[k], 2.2 / gamma);
		v *= 65535.0;
		const uint32_t c16 = v >= 65535.0 ? 65535u : v <= 0.0 ? 0u : (uint32_t)v;
		out = out << 8 | (c16 >> 8);
	}
	return out;
}

// ---- memory.cpp ----

static uint8_t readCGRAM(uint8_t address)
{
	address &= 0x1f;
	if ((address & 0x3) == 0x0)
		address &= ~0x10;
	uint8_t data = P.cgram[address];
	if (P.grayscale)
		data &= 0x30;
	return data;
}

static void writeCGRAM(uint8_t address, uint8_t data)
{
	address &= 0x1f;
	data &= 0x3f;
	P.cgram[address] = data;
	if ((address & 0x3) == 0x0)
		P.cgram[address ^ 0x10] = data;
}

static bool enable(void) { return P.bgEnable || P.spriteEnable; }
static bool rendering(void) { return enable() && (P.ly < 240 || P.ly == VLINES - 1); }

static void incrementVRAMAddressX(void)
{
	const unsigned x = (TILE_X(P.v) + 1) & 0x1f;
	SET_TILE_X(P.v, x);
	if (x == 0)
		SET_NT_X(P.v, NT_X(P.v) ^ 1);
}

static void incrementVRAMAddressY(void)
{
	const unsigned fine = (FINE_Y(P.v) + 1) & 7;
	SET_FINE_Y(P.v, fine);
	if (fine == 0)
	{
		const unsigned y = (TILE_Y(P.v) + 1) & 0x1f;
		SET_TILE_Y(P.v, y);
		if (y == 30)
		{
			SET_NT_Y(P.v, NT_Y(P.v) ^ 1);
			SET_TILE_Y(P.v, 0);
		}
	}
}

static void set_bus_address(uint16_t address)
{
	P.busAddress = address & 0x3fff;
	cart_ppu_address_bus(P.busAddress);
}

uint8_t ppu_read_io(uint16_t address)
{
	uint8_t result = P.mdr;
	switch (address & 7)
	{
	case 2:     // PPUSTATUS
		result = (uint8_t)((result & 0x1f) | P.spriteOverflow << 5 | P.spriteZeroHit << 6 | P.nmiFlag << 7);
		P.latch = 0;
		P.nmiHold = 0;
		P.nmiFlag = 0;
		nes_nmi_line(false);
		break;
	case 4:     // OAMDATA
		result = P.oam[P.oamAddress];
		if (restrictsOAM(P.ly) && enable())
			result = P.oamData;
		break;
	case 7:     // PPUDATA
	{
		if (P.blockingRead)
		{
			result = P.mdr;
			break;
		}
		const uint16_t at = P.busAddress;
		result = P.latchData;
		P.renderingRead = 0;
		P.latchData = cart_read_chr(at);
		P.renderingRead = 1;
		if (at >= 0x3f00)
			result = (uint8_t)(readCGRAM((uint8_t)at) | (P.mdr & 0xc0));
		if (rendering())
		{
			incrementVRAMAddressX();
			incrementVRAMAddressY();
		}
		else
		{
			P.v = (P.v + P.vramIncrement) & 0x7fff;
			set_bus_address(P.v);
		}
		P.blockingRead = 6;
		break;
	}
	}
	return P.mdr = result;
}

void ppu_write_io(uint16_t address, uint8_t data)
{
	P.mdr = data;
	switch (address & 7)
	{
	case 0:     // PPUCTRL
		SET_NAMETABLE(P.t, data & 3);
		if (P.lx == 257 && rendering())
			SET_NT_X(P.v, nes.openBus & 1);
		P.vramIncrement = data & 0x04 ? 32 : 1;
		P.spriteAddress = data & 0x08 ? 0x1000 : 0x0000;
		P.bgAddress = data & 0x10 ? 0x1000 : 0x0000;
		P.spriteHeight = data & 0x20 ? 16 : 8;
		P.masterSelect = (data >> 6) & 1;
		P.nmiEnable = (data >> 7) & 1;
		nes_nmi_line(P.nmiEnable && P.nmiHold && P.nmiFlag);
		break;
	case 1:     // PPUMASK
		P.grayscale = data & 1;
		P.bgEdgeEnable = (data >> 1) & 1;
		P.spriteEdgeEnable = (data >> 2) & 1;
		P.bgEnable = (data >> 3) & 1;
		P.spriteEnable = (data >> 4) & 1;
		P.emphasis = data >> 5;
		break;
	case 2:     // PPUSTATUS
		break;
	case 3:     // OAMADDR
		P.oamAddress = data;
		break;
	case 4:     // OAMDATA
		// writes during rendering do not change OAM but bump the address's high 6 bits
		if (restrictsOAM(P.ly) && enable())
		{
			inc_main_index();
			SET_MAIN_TIMING(0);
			return;
		}
		// the three unimplemented bits of each sprite's byte 2 read back as 0
		if (MAIN_TIMING() == 2)
			data &= ~0x1c;
		P.oam[P.oamAddress] = data;
		P.oamAddress++;
		break;
	case 5:     // PPUSCROLL
		if (P.latch++ == 0)
		{
			P.fineX = data & 7;
			SET_TILE_X(P.t, data >> 3);
			if (P.lx == 257 && rendering())
				SET_TILE_X(P.v, nes.openBus >> 3);
		}
		else
		{
			SET_FINE_Y(P.t, data & 7);
			SET_TILE_Y(P.t, data >> 3);
		}
		P.latch &= 1;
		break;
	case 6:     // PPUADDR
		if (P.latch++ == 0)
		{
			P.t = (uint16_t)((P.t & 0x00ff) | (data & 0x3f) << 8);    // (bit 14 cleared)
			if (P.lx == 257 && rendering())
				SET_NAMETABLE(P.v, (nes.openBus >> 2) & 3);
		}
		else
		{
			P.t = (uint16_t)((P.t & 0x7f00) | data);
			P.transferDelay = 3;
		}
		P.latch &= 1;
		break;
	case 7:     // PPUDATA
	{
		const uint16_t at = P.busAddress;
		if (at >= 0x3f00)
			writeCGRAM((uint8_t)at, data);
		else
			cart_write_chr(at, data);
		if (rendering())
		{
			incrementVRAMAddressX();
			incrementVRAMAddressY();
		}
		else
		{
			P.v = (P.v + P.vramIncrement) & 0x7fff;
			set_bus_address(P.v);
		}
		break;
	}
	}
}

// ---- scroll.cpp ----

static void transferScrollX(void)
{
	SET_TILE_X(P.v, TILE_X(P.t));
	SET_NT_X(P.v, NT_X(P.t));
}

static void transferScrollY(void)
{
	SET_TILE_Y(P.v, TILE_Y(P.t));
	SET_NT_Y(P.v, NT_Y(P.t));
	SET_FINE_Y(P.v, FINE_Y(P.t));
}

static void cycleScroll(void)
{
	if (P.lx == 0)
		return;
	if (P.lx <= 256)
	{
		if (P.lx & 7)
			return;
		incrementVRAMAddressX();
		if (P.lx == 256)
			incrementVRAMAddressY();
		return;
	}
	if (P.lx == 257)
	{
		transferScrollX();
		return;
	}
	if (P.ly == VLINES - 1)
	{
		if (P.lx >= 280 && P.lx <= 304)
		{
			transferScrollY();
			return;
		}
	}
	if (P.lx > 320 && P.lx <= 336)
	{
		if (P.lx & 7)
			return;
		incrementVRAMAddressX();
		return;
	}
}

static void scrollTransferDelay(void)
{
	if (!P.transferDelay || --P.transferDelay)
		return;
	const bool isRendering = rendering();
	const bool isTransferX = isRendering && P.lx != 0 && (P.lx & 7) == 0 && (P.lx <= 256 || P.lx > 320);
	const bool isTransferY = isRendering && P.lx == 256;
	if (isTransferX)
	{
		SET_TILE_X(P.t, TILE_X(P.v) & TILE_X(P.t));
		SET_NT_X(P.t, NT_X(P.v) & NT_X(P.t));
	}
	if (isTransferY)
	{
		SET_TILE_Y(P.t, TILE_Y(P.v) & TILE_Y(P.t));
		SET_NT_Y(P.t, NT_Y(P.v) & NT_Y(P.t));
		SET_FINE_Y(P.t, FINE_Y(P.v) & FINE_Y(P.t));
	}
	transferScrollX();
	transferScrollY();
	if (!isRendering)
		set_bus_address(P.v);
}

// ---- sprite.cpp ----

static void cycleSpriteEvaluation(void)
{
	if (P.lx == 0)
		return;
	if (P.lx <= 64)
	{
		if ((P.lx & 1) == 1)
			P.oamData = 0xff;
		else
		{
			P.soam[P.oamTempCounter] = P.oamData;
			P.oamTempCounter = (P.oamTempCounter + 1) & 0x1f;
		}
		if (P.lx == 64)
			P.oamTempCounter = 0;
		return;
	}
	if (P.lx <= 256)
	{
		if ((P.lx & 1) == 1)
		{
			P.oamData = P.oam[P.oamAddress];
			return;
		}
		if (P.oamMainCounterOverflow)
		{
			inc_main_index();
			if (P.oamTempCounterOverflow)
				P.oamData = P.soam[P.oamTempCounter];
			return;
		}
		const int32_t ly = P.ly == VLINES - 1 ? -1 : (int32_t)P.ly;
		const uint32_t y = (uint32_t)(ly - P.oamData);
		if (P.oamTempCounterOverflow)
			P.oamData = P.soam[P.oamTempCounter];
		else
			P.soam[P.oamTempCounter] = P.oamData;
		if (TEMP_TIMING() == 0)
		{
			if (P.oamTempCounterOverflow)
			{
				if (y >= P.spriteHeight)
				{
					if (inc_main_index() == 0)
						P.oamMainCounterOverflow = true;
					SET_MAIN_TIMING(MAIN_TIMING() + 1);
					return;
				}
				P.spriteOverflow = 1;
			}
			else
			{
				if (y >= P.spriteHeight)
				{
					SET_MAIN_TIMING(0);
					if (inc_main_index() == 0)
						P.oamMainCounterOverflow = true;
					return;
				}
				// the first sprite evaluated is sprite zero
				P.oamId[TEMP_INDEX()] = P.lx == 66 ? 0 : 1;
			}
			P.oamTempCounter = (P.oamTempCounter + 1) & 0x1f;
			if (++P.oamAddress == 0)
				P.oamMainCounterOverflow = true;
		}
		else
		{
			P.oamTempCounter = (P.oamTempCounter + 1) & 0x1f;
			if (++P.oamAddress == 0)
				P.oamMainCounterOverflow = true;
			if (P.oamTempCounter == 0)
				P.oamTempCounterOverflow = true;
			if (TEMP_TIMING() == 0 && y >= P.spriteHeight)
				SET_MAIN_TIMING(0);
		}
		return;
	}
	if (P.lx <= 320)
	{
		const uint32_t step = (P.lx - 257) & 7;
		const uint32_t index = (((P.lx - 257) >> 3) << 2) + (step < 3 ? step : 3);
		P.oamAddress = 0;
		P.oamTempCounter = 0;
		P.oamMainCounterOverflow = false;
		P.oamTempCounterOverflow = false;
		P.oamData = P.soam[index];
		return;
	}
	if (P.lx <= 340)
	{
		P.oamData = P.soam[0];
		return;
	}
}

static void cyclePrepareSpriteEvaluation(void)
{
	// sprite evaluation does not happen on the pre-render line (nesdev: "PPU sprite evaluation")
	if (P.lx > 0 && P.lx <= 8)
		if (MAIN_INDEX() >= 2)
			P.oam[P.lx - 1] = P.oam[(P.oamAddress & 0xf8) + P.lx - 1];
}

// ---- render.cpp ----

static uint8_t loadCHR(uint16_t address)
{
	if (enable())
	{
		set_bus_address(address);
		return cart_read_chr(address & 0x3fff);
	}
	return 0x00;
}

static uint32_t bgShift(void)
{
	if (!enable())
		return 0;
	const uint32_t mask = 0x8000u >> P.fineX;
	uint32_t palette = 0;
	palette |= P.tiledataLo & mask ? 1 : 0;
	palette |= P.tiledataHi & mask ? 2 : 0;
	palette |= P.attributeLo & mask ? 4 : 0;
	palette |= P.attributeHi & mask ? 8 : 0;
	P.tiledataLo <<= 1;
	P.tiledataHi <<= 1;
	P.tiledataHi |= 0x0001;
	P.attributeLo <<= 1;
	P.attributeHi <<= 1;
	return palette;
}

static uint8_t reverse8(uint8_t b)
{
	b = (uint8_t)((b & 0xf0) >> 4 | (b & 0x0f) << 4);
	b = (uint8_t)((b & 0xcc) >> 2 | (b & 0x33) << 2);
	b = (uint8_t)((b & 0xaa) >> 1 | (b & 0x55) << 1);
	return b;
}

static void renderPixel(void)
{
	if (P.ly >= CANVAS_HEIGHT)
		return;
	const uint32_t x = P.lx - 1u;
	uint32_t objectPalette = 0;
	bool objectPriority = 0;

	uint32_t palette = bgShift();
	if (!(palette & 3)) palette = 0;
	if (!P.bgEnable) palette = 0;
	if (!P.bgEdgeEnable && x < 8) palette = 0;

	for (int sprite = 7; sprite >= 0; sprite--)
	{
		NesSprite *s = &P.sprite[sprite];
		if (s->id == 64) continue;
		if (!s->x) s->counting = false;
		if (s->counting)
		{
			s->x--;
			continue;
		}
		if (!enable()) continue;

		// shift out sprite pixels once the x-position countdown expires
		uint32_t spritePalette = 0;
		spritePalette |= s->tiledataLo & 0x80 ? 1 : 0;
		spritePalette |= s->tiledataHi & 0x80 ? 2 : 0;
		s->tiledataLo <<= 1;
		s->tiledataHi <<= 1;

		if (!P.spriteEnable) continue;
		if (!P.spriteEdgeEnable && x < 8) continue;
		if (spritePalette == 0) continue;

		if (s->id == 0 && palette && x != 255) P.spriteZeroHit = 1;
		spritePalette |= (s->attr & 3) << 2;
		objectPriority = s->attr & 0x20;
		objectPalette = 16 + spritePalette;
	}

	if (objectPalette && (palette == 0 || objectPriority == 0))
		palette = objectPalette;

	uint16_t color;
	if (enable() || (P.v & 0x3fff) < 0x3f00)
		color = (uint16_t)(P.emphasis << 6 | readCGRAM((uint8_t)palette));
	else
		color = (uint16_t)(P.emphasis << 6 | readCGRAM((uint8_t)P.v));
	if (P.ly < NES_HEIGHT && x < NES_WIDTH)
		P.picture[P.ly * NES_WIDTH + x] = color;
}

// the background tile's fetches at its 8 dots (base: its first dot); 'pixels': renderPixel, else bgShift
static void background_dot(uint32_t step, bool pixels)
{
	switch (step)
	{
	case 0:
		P.fetchNametable = loadCHR((uint16_t)(0x2000 | (P.v & 0x0fff)));
		P.fetchAddress = (uint16_t)(P.bgAddress | P.fetchNametable << 4 | FINE_Y(P.v));
		break;
	case 2:
	{
		uint32_t attribute = loadCHR((uint16_t)(0x23c0 | NAMETABLE(P.v) << 10 | ATTR_Y(P.v) << 3 | ATTR_X(P.v)));
		if (TILE_Y(P.v) & 2) attribute >>= 4;
		if (TILE_X(P.v) & 2) attribute >>= 2;
		P.fetchAttribute = (uint8_t)attribute;
		break;
	}
	case 4:
		P.fetchLo = loadCHR(P.fetchAddress + 0);
		break;
	case 6:
		P.fetchHi = loadCHR(P.fetchAddress + 8);
		break;
	}
	if (pixels)
		renderPixel();
	else
		bgShift();
}

// what follows a tile's eighth step, before the next fetch
static void load_latches(void)
{
	P.attributeLo = (uint16_t)((P.attributeLo & 0xff00) | ((P.fetchAttribute & 1) ? 0xff : 0x00));
	P.attributeHi = (uint16_t)((P.attributeHi & 0xff00) | ((P.fetchAttribute & 2) ? 0xff : 0x00));
	P.tiledataLo = (uint16_t)((P.tiledataLo & 0xff00) | P.fetchLo);
	P.tiledataHi = (uint16_t)((P.tiledataHi & 0xff00) | P.fetchHi);
}

static void sprite_dot(uint32_t sprite, uint32_t step)
{
	NesSprite *s = &P.sprite[sprite];
	switch (step)
	{
	case 0:
		loadCHR((uint16_t)(0x2000 | (P.v & 0x0fff)));
		break;
	case 2:
		loadCHR((uint16_t)(0x23c0 | NAMETABLE(P.v) << 10 | (TILE_Y(P.v) >> 2) << 3 | TILE_X(P.v) >> 2));
		P.fetchAddress = P.spriteHeight == 8 ? (uint16_t)(P.spriteAddress + s->tile * 16)
			: (uint16_t)((s->tile & ~1) * 16 + (s->tile & 1) * 0x1000);
		break;
	case 4:
	{
		uint32_t spriteY = (uint32_t)(P.ly - s->y) & (P.spriteHeight - 1u);
		if (s->attr & 0x80) spriteY ^= P.spriteHeight - 1u;
		P.fetchAddress = (uint16_t)(P.fetchAddress + spriteY + (spriteY & 8));
		s->tiledataLo = loadCHR(P.fetchAddress + 0);
		if (s->attr & 0x40) s->tiledataLo = reverse8(s->tiledataLo);
		break;
	}
	case 6:
		s->tiledataHi = loadCHR(P.fetchAddress + 8);
		if (s->attr & 0x40) s->tiledataHi = reverse8(s->tiledataHi);
		break;
	}
}

// renderScanline's work at dot P.lx, before that dot's step
static void render_dot(void)
{
	const uint32_t lx = P.lx;
	if (lx == 0)
		return;         // (the backdrop's fill, at the line's start, is in scanline(); then step(1))
	if (lx == 1)
		for (int i = 0; i < 8; i++)
			P.oamId[i] = 64;            // force clear the sprite counter at the start of each line
	if (lx <= 256)
	{
		if (lx > 1 && ((lx - 1) & 7) == 0)
			load_latches();
		background_dot((lx - 1) & 7, true);
		return;
	}
	if (lx <= 320)
	{
		if (lx == 257)
		{
			load_latches();
			for (int n = 0; n < 8; n++)
			{
				P.sprite[n].id = P.oamId[n];
				P.sprite[n].y = P.soam[4 * n + 0];
				P.sprite[n].tile = P.soam[4 * n + 1];
				P.sprite[n].attr = P.soam[4 * n + 2];
				P.sprite[n].x = P.soam[4 * n + 3];
			}
		}
		sprite_dot((lx - 257) >> 3, (lx - 257) & 7);
		return;
	}
	if (lx <= 336)
	{
		if (lx == 329)
			load_latches();
		background_dot((lx - 321) & 7, false);
		return;
	}
	if (lx == 337)
	{
		load_latches();
		loadCHR((uint16_t)(0x2000 | (P.v & 0x0fff)));
		P.skip = enable() && P.field == 1 && P.ly == VLINES - 1;   // (the RP2C02 skips a dot on odd frames)
		return;
	}
	if (lx == 339)
	{
		loadCHR((uint16_t)(0x2000 | (P.v & 0x0fff)));
		if (enable())
			for (int n = 0; n < 8; n++)
				P.sprite[n].counting = true;
	}
}

// ---- ppu.cpp ----

// PPU::step's work for one dot
static void step_dot(void)
{
	if (P.blockingRead)
		--P.blockingRead;
	scrollTransferDelay();

	if (enable() && P.ly == VLINES - 1)
		cyclePrepareSpriteEvaluation();
	if (enable() && evaluatesSprites(P.ly))
		cycleSpriteEvaluation();
	if (enable() && (P.ly < 240 || P.ly == VLINES - 1))
		cycleScroll();

	if (P.ly == VBLANK_SCANLINE - 1 && P.lx == 1) set_bus_address(P.v);
	if (P.ly == VBLANK_SCANLINE - 1 && P.lx == 340) P.nmiHold = 1;
	if (P.ly == VBLANK_SCANLINE && P.lx == 0) P.nmiFlag = P.nmiHold;
	if (P.ly == VBLANK_SCANLINE && P.lx == 2) nes_nmi_line(P.nmiEnable && P.nmiFlag);

	if (P.ly == VLINES - 2 && P.lx == 340) P.spriteZeroHit = 0, P.spriteOverflow = 0;

	if (P.ly == VLINES - 2 && P.lx == 340) P.nmiHold = 0;
	if (P.ly == VLINES - 1 && P.lx == 0) P.nmiFlag = P.nmiHold;
	if (P.ly == VLINES - 1 && P.lx == 2) nes_nmi_line(P.nmiEnable && P.nmiFlag);
}

static void scanline(void)
{
	P.lx = 0;
	if (++P.ly == VLINES)
	{
		P.ly = 0;
		P.field ^= 1;           // frame()
		P.mdr = 0;              // (decays after about a frame)
	}
	cart_scanline(P.ly);
	if (P.ly < CANVAS_HEIGHT && P.ly < NES_HEIGHT)
	{
		// renderScanline's start: the line filled with the backdrop
		const uint16_t backdrop = (uint16_t)(P.emphasis << 6 | readCGRAM(0));
		for (int n = 0; n < NES_WIDTH; n++)
			P.picture[P.ly * NES_WIDTH + n] = backdrop;
	}
	if (P.ly == VBLANK_SCANLINE && nes.frameEnded)
	{
		nes.frames++;
		nes.frameEnded();
	}
}

void ppu_dot(void)
{
	if (P.advance)
	{
		// ares's io.lx++ after the step's switch to the CPU, and the end of the line
		P.lx++;
		const bool visible = P.ly < 240 || P.ly == VLINES - 1;
		if (P.lx == 341 || (visible && P.lx == 340 && P.skip))
		{
			P.skip = false;
			scanline();
		}
	}
	P.advance = true;
	if (P.ly < 240 || P.ly == VLINES - 1)
		render_dot();
	step_dot();
}

void ppu_power(void)
{
	NesPpu *p = &nes.ppu;
	memset(p, 0, sizeof *p);
	memcpy(p->cgram, cgramBootValue, sizeof p->cgram);
	p->vramIncrement = 1;
	p->spriteHeight = 8;
	for (int n = 0; n < 8; n++)
	{
		p->oamId[n] = 0;
		p->sprite[n] = (NesSprite){ 64, 0xff, 0xff, 0xff, 0xff, 0, 0, false };
	}
	// line 0's start (ares's first renderScanline): its backdrop
	const uint16_t backdrop = (uint16_t)readCGRAM(0);
	for (int n = 0; n < NES_WIDTH; n++)
		p->picture[n] = backdrop;
}
