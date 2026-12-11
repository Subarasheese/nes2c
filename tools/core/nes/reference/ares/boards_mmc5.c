/*
 * Cartridge boards for nesref, ported to C from ares (commit 99a40a4), ares/fc/cartridge/board/. See board.h for
 * how a board of ares's becomes C, and nes.h for ares's licence.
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
 *
 * This file: the MMC5 (HVC-EKROM, HVC-ELROM, HVC-ETROM, HVC-EWROM; iNES mapper 5), from ares's
 * ares/fc/cartridge/board/hvc-exrom.cpp, with its sound (two pulse channels and the PCM channel, hvc-exrom.cpp's
 * own Envelope and Pulse) mixed as ares does with the APU's length table and pulse DAC (ares/fc/apu/apu.hpp,
 * apu.cpp: copied here from nesref's apu.c).
 *
 * What differs from ares:
 * - Nothing in behaviour. ares's chip revision is always MMC5A (load() sets it), so the MMC5A-only registers
 *   ($5207-$520A, $5800-$5BFF) are always on, as in ares.
 * - ares's MMC5 finds the start of a line itself (two equal nametable fetches in readCHR call its scanline());
 *   that scanline() is not ares's Interface::scanline(y), so the PPU's line hook is not used (NULL), as in ares.
 * - The sound's output (ares's stream frame, sclamp<16>(-output) / 32768) is kept in nes.cart.audio as
 *   sclamp<16>(-output), each CPU cycle.
 * - A pattern fetch with no CHR-ROM (ares would read an empty memory) reads the open bus value given.
 */
#include "board.h"

// ---- the APU's tables (ares/fc/apu: Length::table, pulseDAC) ----

static const uint8_t lengthTable[32] = {
	0x0a, 0xfe, 0x14, 0x02, 0x28, 0x04, 0x50, 0x06,
	0xa0, 0x08, 0x3c, 0x0a, 0x0e, 0x0c, 0x1a, 0x0e,
	0x0c, 0x10, 0x18, 0x12, 0x30, 0x14, 0x60, 0x16,
	0xc0, 0x18, 0x48, 0x1a, 0x10, 0x1c, 0x20, 0x1e,
};

static uint16_t pulseDAC[32];

static void pulse_dac_init(void)
{
	for (uint32_t amp = 0; amp < 32; amp++)
		pulseDAC[amp] = amp == 0 ? 0 : (uint16_t)(32768.0 * 95.88 / (8128.0 / amp + 100.0));
}

// ---- HVC-ExROM (hvc-exrom.cpp) ----

enum { EKROM, ELROM, ETROM, EWROM };

typedef struct
{
	uint8_t speed;              /* 4 bits */
	uint8_t useSpeedAsVolume, loopMode, reloadDecay;
	uint8_t decayCounter;
	uint8_t decayVolume;        /* 4 bits */
} Mmc5Envelope;

typedef struct
{
	Mmc5Envelope envelope;
	uint16_t lengthCounter, periodCounter;
	uint8_t duty;               /* 2 bits */
	uint8_t dutyCounter;        /* 3 bits */
	uint16_t period;            /* 11 bits */
} Mmc5Pulse;

typedef struct
{
	uint8_t mode, irqEnable, irqLine, dac;
} Mmc5Pcm;

typedef struct
{
	uint8_t source;             /* 0 = $5208, 1 = $5800-5bff */
	uint8_t direction;          /* 0 = output, 1 = input */
	uint8_t line;
} Mmc5Pin;

typedef struct
{
	uint8_t exram[1024];

	Mmc5Pulse pulse1, pulse2;   /* $5000-5007 */
	Mmc5Pcm pcm;                /* $5010-5011 */
	Mmc5Pin cl3, sl3;           /* $5207-5208 */

	uint8_t programMode;        /* $5100, 2 bits */
	uint8_t characterMode;      /* $5101, 2 bits */
	uint8_t ramWriteProtect[2]; /* $5102-5103, 2 bits */
	uint8_t exramMode;          /* $5104, 2 bits */
	uint8_t nametableMode[4];   /* $5105, 2 bits */
	uint8_t fillmodeTile;       /* $5106 */
	uint8_t fillmodeColor;      /* $5107 */
	uint8_t ramSelect;          /* $5113, 1 bit */
	uint8_t ramBank;            /* $5113, 2 bits */
	uint8_t programBank[4];     /* $5114-5117 */
	uint16_t characterSpriteBank[8];     /* $5120-5127, 10 bits */
	uint16_t characterBackgroundBank[4]; /* $5128-512b, 10 bits */
	uint8_t characterBankHi;    /* $5130, 2 bits */
	uint8_t vsplitEnable, vsplitSide;    /* $5200 */
	uint8_t vsplitTile;         /* $5200, 5 bits */
	uint8_t vsplitScroll;       /* $5201 */
	uint8_t vsplitBank;         /* $5202 */
	uint8_t irqCoincidence;     /* $5203 */
	uint8_t irqEnable;          /* $5204 */
	uint8_t multiplicand;       /* $5205 */
	uint8_t multiplier;         /* $5206 */
	uint16_t timerCounter;      /* $5209-520a */
	uint8_t timerLine;

	int32_t frameDivider;
	uint8_t cycleCounter;       /* 2 bits */
	uint8_t irqLine, inFrame;
	uint16_t vcounter, hcounter, characterAccess;
	uint8_t characterMatch;
	uint8_t characterActive, sprite8x16;
	uint8_t exbank, exattr;
	uint8_t vsplitFetch;
	uint8_t vsplitVoffset, vsplitHoffset;
} Mmc5;
BOARD_STATE_CHECK(Mmc5);
#define M BOARD_STATE(Mmc5)

static uint32_t envelope_volume(const Mmc5Envelope *e)
{
	return e->useSpeedAsVolume ? e->speed : e->decayVolume;
}

static void envelope_clock(Mmc5Envelope *e)
{
	if (e->reloadDecay)
	{
		e->reloadDecay = 0;
		e->decayVolume = 0xf;
		e->decayCounter = (uint8_t)(e->speed + 1);
		return;
	}
	if (--e->decayCounter == 0)
	{
		e->decayCounter = (uint8_t)(e->speed + 1);
		if (e->decayVolume || e->loopMode)
			e->decayVolume = (e->decayVolume - 1) & 0xf;
	}
}

static void pulse_clock_length(Mmc5Pulse *p)
{
	if (p->envelope.loopMode == 0)
		if (p->lengthCounter)
			p->lengthCounter--;
}

static uint8_t pulse_clock(Mmc5Pulse *p)
{
	if (p->lengthCounter == 0)
		return 0;
	static const uint8_t dutyTable[4][8] = {
		{ 0, 0, 0, 0, 0, 0, 0, 1 },  // 12.5%
		{ 0, 0, 0, 0, 0, 0, 1, 1 },  // 25.0%
		{ 0, 0, 0, 0, 1, 1, 1, 1 },  // 50.0%
		{ 1, 1, 1, 1, 1, 1, 0, 0 },  // 25.0% (negated)
	};
	const uint8_t result = (uint8_t)(dutyTable[p->duty][p->dutyCounter] ? envelope_volume(&p->envelope) : 0);
	if (--p->periodCounter == 0)
	{
		p->periodCounter = (uint16_t)((p->period + 1) * 2);
		p->dutyCounter = (p->dutyCounter - 1) & 7;
	}
	return result;
}

static void mmc5_main(void)
{
	if (M->cycleCounter && --M->cycleCounter == 0) M->inFrame = 0;
	if (M->timerCounter && --M->timerCounter == 0) M->timerLine = 1;

	M->frameDivider -= 2;
	if (M->frameDivider <= 0)
	{
		// length counter clocked at twice the rate of the APU pulse channels
		pulse_clock_length(&M->pulse1);
		envelope_clock(&M->pulse1.envelope);
		pulse_clock_length(&M->pulse2);
		envelope_clock(&M->pulse2.envelope);
		M->frameDivider += 14915;   // ~(21.477MHz / 6 / 240hz)
	}

	int32_t output = 0;
	const uint32_t pulse1 = pulse_clock(&M->pulse1);
	const uint32_t pulse2 = pulse_clock(&M->pulse2);
	output += pulseDAC[pulse1 + pulse2];
	output += M->pcm.dac << 7;
	output = -output;
	if (output > 32767) output = 32767;
	if (output < -32768) output = -32768;
	C.audio = output;

	nes_irq_line((M->irqLine & M->irqEnable) || (M->pcm.irqLine & M->pcm.irqEnable) || M->timerLine);
}

static void mmc5_scanline(void)
{
	M->hcounter = 0;

	if (!M->inFrame)
	{
		M->inFrame = 1;
		M->irqLine = 0;
		M->vcounter = 0;
	}
	else
	{
		M->vcounter++;
		if (M->vcounter == M->irqCoincidence) M->irqLine = 1;
	}
}

static uint32_t program_ram_address(uint32_t address)
{
	if (C.revision == ETROM) return (uint32_t)M->ramSelect << 13 | (address & 0x1fff);
	return (uint32_t)M->ramBank << 13 | (address & 0x1fff);
}

static uint32_t program_rom_address(uint32_t address)
{
	uint8_t bank = 0;
	const uint8_t *programBank = M->programBank;

	if (M->programMode == 0)
	{
		bank = programBank[3] & ~3;
		address &= 0x7fff;
	}
	else if (M->programMode == 1)
	{
		if ((address & 0xc000) == 0x8000) bank = programBank[1] & ~1;
		if ((address & 0xc000) == 0xc000) bank = programBank[3] & ~1;
		address &= 0x3fff;
	}
	else if (M->programMode == 2)
	{
		if ((address & 0xe000) == 0x8000) bank = (programBank[1] & ~1) | 0;
		if ((address & 0xe000) == 0xa000) bank = (programBank[1] & ~1) | 1;
		if ((address & 0xe000) == 0xc000) bank = programBank[2];
		if ((address & 0xe000) == 0xe000) bank = programBank[3];
		address &= 0x1fff;
	}
	else if (M->programMode == 3)
	{
		if ((address & 0xe000) == 0x8000) bank = programBank[0];
		if ((address & 0xe000) == 0xa000) bank = programBank[1];
		if ((address & 0xe000) == 0xc000) bank = programBank[2];
		if ((address & 0xe000) == 0xe000) bank = programBank[3];
		address &= 0x1fff;
	}

	return (uint32_t)bank << 13 | address;
}

static int32_t mmc5_prg_offset(uint16_t address)
{
	if (address < 0x8000) return -1;
	const uint32_t programAddress = program_rom_address(address);
	if (!(programAddress >> 20 & 1)) return -1;    // PRG-RAM
	return (int32_t)programAddress;
}

static uint8_t mmc5_read_prg(uint16_t address, uint8_t data)
{
	if ((address & 0xfc00) == 0x5800)
	{
		// (chipRevision is MMC5A)
		if (M->cl3.direction == 1) M->cl3.line = 0;  // !M2
		if (M->sl3.direction == 1) M->sl3.line = 0;  // !M2
		return data;
	}

	if ((address & 0xfc00) == 0x5c00)
	{
		if (M->exramMode >= 2) return M->exram[address & 0x3ff];
		return data;
	}

	if ((address & 0xe000) == 0x6000)
	{
		if (cart_has_prg_ram()) return cart_prg_ram_read(program_ram_address(address), data);
		return data;
	}

	if (address >= 0x8000)
	{
		const int32_t offset = mmc5_prg_offset(address);
		if (offset >= 0)
		{
			data = cart_prg_rom((uint32_t)offset);
		}
		else
		{
			uint32_t programAddress = program_rom_address(address);
			if (C.revision == ETROM) programAddress &= 0x1fff;
			data = cart_prg_ram_read(programAddress, data);
		}
		if (M->pcm.mode == 1 && (address & 0xc000) == 0x8000) M->pcm.dac = data;
		return data;
	}

	switch (address)
	{
	case 0x5010:
		data = (uint8_t)(M->pcm.mode | (M->pcm.irqLine & M->pcm.irqEnable) << 7);
		M->pcm.irqLine = 0;
		break;

	case 0x5015:
		data = (uint8_t)((M->pulse1.lengthCounter != 0) | (M->pulse2.lengthCounter != 0) << 1);
		break;

	case 0x5204:
		data = (uint8_t)(M->inFrame << 6 | M->irqLine << 7);
		M->irqLine = 0;
		break;

	case 0x5205:
		return (uint8_t)(M->multiplier * M->multiplicand >> 0);

	case 0x5206:
		return (uint8_t)(M->multiplier * M->multiplicand >> 8);

	case 0x5208:
		data = (uint8_t)(M->cl3.line << 6 | M->sl3.line << 7);
		break;

	case 0x5209:
		data = (uint8_t)(M->timerLine << 7);
		M->timerLine = 0;
		break;
	}

	return data;
}

static void mmc5_write_prg(uint16_t address, uint8_t data)
{
	if ((address & 0xfc00) == 0x5800)
	{
		if (M->cl3.direction == 1) M->cl3.line = 0;  // !M2
		if (M->sl3.direction == 1) M->sl3.line = 0;  // !M2
		return;
	}

	if ((address & 0xfc00) == 0x5c00)
	{
		// writes 0x00 *during* Vblank (not during screen rendering ...)
		if (M->exramMode == 0 || M->exramMode == 1) M->exram[address & 0x3ff] = M->inFrame ? data : 0x00;
		if (M->exramMode == 2) M->exram[address & 0x3ff] = data;
		return;
	}

	if ((address & 0xe000) == 0x6000)
	{
		if (cart_has_prg_ram() && M->ramWriteProtect[0] == 2 && M->ramWriteProtect[1] == 1)
			cart_prg_ram_write(program_ram_address(address), data);
		return;
	}

	if (address >= 0x8000)
	{
		uint32_t programAddress = program_rom_address(address);
		if (programAddress >> 20 & 1) return;
		if (C.revision == ETROM) programAddress &= 0x1fff;
		if (cart_has_prg_ram() && M->ramWriteProtect[0] == 2 && M->ramWriteProtect[1] == 1)
			cart_prg_ram_write(programAddress, data);
		return;
	}

	Mmc5Pulse *pulse = address & 4 ? &M->pulse2 : &M->pulse1;
	switch (address)
	{
	case 0x2000:
		M->sprite8x16 = data >> 5 & 1;
		break;

	case 0x2001:
		// if background + sprites are disabled; enter video blanking period
		if (!(data & 0x18)) M->inFrame = 0;
		break;

	case 0x5000: case 0x5004:
		pulse->envelope.speed = data & 0xf;
		pulse->envelope.useSpeedAsVolume = data >> 4 & 1;
		pulse->envelope.loopMode = data >> 5 & 1;
		pulse->duty = data >> 6 & 3;
		break;

	case 0x5001: case 0x5005:
		break;

	case 0x5002: case 0x5006:
		pulse->period = (uint16_t)((pulse->period & 0x700) | data);
		break;

	case 0x5003: case 0x5007:
		pulse->period = (uint16_t)((pulse->period & 0x0ff) | (data & 7) << 8);
		pulse->dutyCounter = 0;
		pulse->envelope.reloadDecay = 1;
		pulse->lengthCounter = lengthTable[data >> 3];
		break;

	case 0x5010:
		M->pcm.mode = data & 1;
		M->pcm.irqEnable = data >> 7 & 1;
		break;

	case 0x5011:
		if (M->pcm.mode == 0)
		{
			if (data == 0x00) M->pcm.irqLine = 1;
			if (data != 0x00) M->pcm.dac = data;
		}
		break;

	case 0x5100: M->programMode = data & 3; break;
	case 0x5101: M->characterMode = data & 3; break;
	case 0x5102: M->ramWriteProtect[0] = data & 3; break;
	case 0x5103: M->ramWriteProtect[1] = data & 3; break;
	case 0x5104: M->exramMode = data & 3; break;

	case 0x5105:
		M->nametableMode[0] = data >> 0 & 3;
		M->nametableMode[1] = data >> 2 & 3;
		M->nametableMode[2] = data >> 4 & 3;
		M->nametableMode[3] = data >> 6 & 3;
		break;

	case 0x5106: M->fillmodeTile = data; break;
	case 0x5107: M->fillmodeColor = (uint8_t)((data & 3) * 0x55); break;

	case 0x5113:
		M->ramBank = data & 3;
		M->ramSelect = data >> 2 & 1;
		break;

	case 0x5114: M->programBank[0] = data; break;
	case 0x5115: M->programBank[1] = data; break;
	case 0x5116: M->programBank[2] = data; break;
	case 0x5117: M->programBank[3] = data | 0x80; break;

	case 0x5120: case 0x5121: case 0x5122: case 0x5123:
	case 0x5124: case 0x5125: case 0x5126: case 0x5127:
		M->characterSpriteBank[address & 7] = (uint16_t)((M->characterBankHi << 8 | data) & 0x3ff);
		M->characterActive = 0;
		break;

	case 0x5128: case 0x5129: case 0x512a: case 0x512b:
		M->characterBackgroundBank[address & 3] = (uint16_t)((M->characterBankHi << 8 | data) & 0x3ff);
		M->characterActive = 1;
		break;

	case 0x5130: M->characterBankHi = data & 3; break;

	case 0x5200:
		M->vsplitTile = data & 0x1f;
		M->vsplitSide = data >> 6 & 1;
		M->vsplitEnable = data >> 7 & 1;
		break;

	case 0x5201: M->vsplitScroll = data; break;
	case 0x5202: M->vsplitBank = data; break;
	case 0x5203: M->irqCoincidence = data; break;
	case 0x5204: M->irqEnable = data >> 7 & 1; break;
	case 0x5205: M->multiplicand = data; break;
	case 0x5206: M->multiplier = data; break;

	case 0x5207:
		M->cl3.source = data & 1;
		M->sl3.source = data >> 1 & 1;
		M->cl3.direction = data >> 6 & 1;
		M->sl3.direction = data >> 7 & 1;
		break;

	case 0x5208:
		if (M->cl3.source == 0 && M->cl3.direction == 0) M->cl3.line = data >> 6 & 1;
		if (M->sl3.source == 0 && M->sl3.direction == 0) M->sl3.line = data >> 7 & 1;
		break;

	case 0x5209: M->timerCounter = (uint16_t)((M->timerCounter & 0xff00) | data); break;
	case 0x520a: M->timerCounter = (uint16_t)((M->timerCounter & 0x00ff) | data << 8); break;
	}
}

static uint8_t read_ciram(uint32_t address)
{
	if (M->vsplitFetch && (M->hcounter & 2) == 0)
		return M->exram[(M->vsplitVoffset / 8 * 32 + M->vsplitHoffset / 8) & 0x3ff];
	if (M->vsplitFetch && (M->hcounter & 2) != 0)
		return M->exram[(M->vsplitVoffset / 32 * 8 + M->vsplitHoffset / 32 + 0x03c0) & 0x3ff];

	switch (M->nametableMode[address >> 10 & 3])
	{
	case 0: return ciram_read(0x0000 | (address & 0x3ff));
	case 1: return ciram_read(0x0400 | (address & 0x3ff));
	case 2: return M->exramMode < 2 ? M->exram[address & 0x3ff] : 0x00;
	default: return (M->hcounter & 2) == 0 ? M->fillmodeTile : M->fillmodeColor;
	}
}

static uint32_t character_sprite_address(uint32_t address)
{
	switch (M->characterMode)
	{
	case 0: return (uint32_t)M->characterSpriteBank[7] << 13 | (address & 0x1fff);
	case 1: return (uint32_t)M->characterSpriteBank[((address >> 12) * 4 + 3) & 7] << 12 | (address & 0x0fff);
	case 2: return (uint32_t)M->characterSpriteBank[((address >> 11) * 2 + 1) & 7] << 11 | (address & 0x07ff);
	default: return (uint32_t)M->characterSpriteBank[(address >> 10) & 7] << 10 | (address & 0x03ff);
	}
}

static uint32_t character_background_address(uint32_t address)
{
	address &= 0x0fff;
	switch (M->characterMode)
	{
	case 0: return (uint32_t)M->characterBackgroundBank[3] << 13 | (address & 0x0fff);
	case 1: return (uint32_t)M->characterBackgroundBank[3] << 12 | (address & 0x0fff);
	case 2: return (uint32_t)M->characterBackgroundBank[(address >> 11) * 2 + 1] << 11 | (address & 0x07ff);
	default: return (uint32_t)M->characterBackgroundBank[address >> 10] << 10 | (address & 0x03ff);
	}
}

static uint32_t character_vsplit_address(uint32_t address)
{
	return (uint32_t)M->vsplitBank << 12 | (address & 0x0ff8) | (M->vsplitVoffset & 7);
}

static uint8_t mmc5_read_chr(uint16_t address, uint8_t data)
{
	M->cycleCounter = 3;

	// detect two unused nametable fetches at end of each scanline
	if (address & 0x2000)
	{
		if (M->characterAccess != address)
		{
			M->characterMatch = 0;
		}
		else
		{
			M->characterMatch++;
			if (M->characterMatch >= 2) mmc5_scanline();
		}
		M->characterAccess = address;
	}

	if (!M->inFrame)
	{
		M->vsplitFetch = 0;
		if (address & 0x2000) return read_ciram(address);
		return cart_chr_rom_read(M->characterActive ? character_background_address(address)
			: character_sprite_address(address), data);
	}

	const bool backgroundFetch = M->hcounter < 256 || M->hcounter >= 320;
	data = 0x00;

	if ((M->hcounter & 7) == 0)
	{
		M->vsplitHoffset = (uint8_t)(M->hcounter >= 320 ? M->hcounter - 320 : M->hcounter + 16);
		M->vsplitVoffset = (uint8_t)(M->vcounter + M->vsplitScroll);
		M->vsplitFetch = M->vsplitEnable && backgroundFetch && M->exramMode < 2
			&& (M->vsplitSide ? M->vsplitHoffset / 8 >= M->vsplitTile : M->vsplitHoffset / 8 < M->vsplitTile);
		if (M->vsplitVoffset >= 240) M->vsplitVoffset -= 240;

		data = read_ciram(address);

		const uint8_t ex = M->exram[address & 0x3ff];
		M->exbank = (uint8_t)(M->characterBankHi << 6 | (ex & 0x3f));
		M->exattr = (uint8_t)((ex >> 6 & 3) * 0x55);
	}
	else if ((M->hcounter & 7) == 2)
	{
		data = read_ciram(address);
		if (backgroundFetch && M->exramMode == 1) data = M->exattr;
	}
	else
	{
		if (M->vsplitFetch) data = cart_chr_rom_read(character_vsplit_address(address), data);
		else if (M->sprite8x16 ? backgroundFetch : M->characterActive)
			data = cart_chr_rom_read(character_background_address(address), data);
		else data = cart_chr_rom_read(character_sprite_address(address), data);
		if (backgroundFetch && M->exramMode == 1)
			data = cart_chr_rom_read((uint32_t)M->exbank << 12 | (address & 0x0fff), data);
	}

	M->hcounter += 2;
	return data;
}

static void mmc5_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000)
	{
		switch (M->nametableMode[address >> 10 & 3])
		{
		case 0: ciram_write(0x0000 | (address & 0x3ff), data); return;
		case 1: ciram_write(0x0400 | (address & 0x3ff), data); return;
		case 2: M->exram[address & 0x3ff] = data; break;
		}
	}
}

static void mmc5_power(void)
{
	pulse_dac_init();
	memset(M->exram, 0xff, sizeof M->exram);
	M->programMode = 3;
	M->programBank[3] = 0xff;
	M->frameDivider = 1;
}

/* the registers at $5000-$5FFF (reads with side effects, ExRAM written by in-frame state), the snooped $2000 and
   $2001, the PCM's read mode (a read of $8000-$BFFF sets its DAC) and writes to $8000-$FFFF */
static bool mmc5_is_register(uint16_t address, bool write)
{
	if (address >= 0x5000 && address <= 0x5fff) return true;
	if (write) return address == 0x2000 || address == 0x2001 || address >= 0x8000;
	return M->pcm.mode == 1 && (address & 0xc000) == 0x8000;
}

static const NesBoardType mmc5 = {
	"MMC5", mmc5_power, mmc5_main, mmc5_read_prg, mmc5_write_prg, mmc5_read_chr, mmc5_write_chr, NULL, NULL,
	mmc5_prg_offset, mmc5_is_register,
};

bool boards_mmc5_create(const char *id)
{
	static const struct { const char *id; int revision; } names[] = {
		{ "HVC-EKROM", EKROM }, { "HVC-ELROM", ELROM }, { "HVC-ETROM", ETROM }, { "HVC-EWROM", EWROM },
	};
	for (size_t i = 0; i < sizeof names / sizeof names[0]; i++)
		if (!strcmp(names[i].id, id))
		{
			C.type = &mmc5;
			C.board = BOARD_OTHER;
			C.revision = names[i].revision;
			return true;
		}
	return false;
}
