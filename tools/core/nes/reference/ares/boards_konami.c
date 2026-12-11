/*
 * Cartridge boards for nesref, ported to C from ares (commit 99a40a4), ares/fc/cartridge/board/: konami-vrc1.cpp
 * (VRC1), konami-vrc2.cpp (VRC2, VRC2A), konami-vrc3.cpp (VRC3), konami-vrc4.cpp (VRC4, which mia also gives the
 * VRC2 chips of mappers 23 and 25: ares's VRC4 does not look at the chip type, so those run as a VRC4 here too),
 * konami-vrc5.cpp (VRC5, the Q-Tai), konami-vrc6.cpp (VRC6 with its two pulses and sawtooth) and konami-vrc7.cpp
 * (VRC7 with its FM sound), and ares/component/audio/ym2413/ (the YM2413, OPLL, that the VRC7's sound is: by
 * Talarubi, ym2413.cpp, constants.cpp, operator.cpp, voice.cpp, io.cpp). See board.h for how a board of ares's
 * becomes C, and nes.h for ares's licence.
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
 * What differs from ares:
 * - The expansion sound is the stream's value before ares's filters (as the APU's): the VRC7's stream has a
 *   2280 Hz low-pass filter in ares, not here. The VRC6's value is taken every CPU cycle, the VRC7's every 36
 *   (and held between), as ares's streams are fed. The value is truncated toward zero to an integer.
 * - The VRC5's memories ares reads without checking they are there (PRG-RAM, CHR-ROM, CHR-RAM) read the open bus
 *   when the cartridge has none. (No iNES mapper names the VRC5 in mia; only a manifest naming KONAMI-VRC-5 gets
 *   it.)
 */
#include <math.h>

#include "board.h"

// the nametable mirroring of VRC2's, VRC4's, VRC6's and VRC7's register: vertical, horizontal, one-screen
static uint32_t vrc_ciram(uint8_t mirror, uint32_t address)
{
	switch (mirror & 3)
	{
	case 0: return (address >> 0 & 0x0400) | (address & 0x03ff);
	case 1: return (address >> 1 & 0x0400) | (address & 0x03ff);
	case 2: return 0x0000 | (address & 0x03ff);
	default: return 0x0400 | (address & 0x03ff);
	}
}

// the register address of VRC2/4/6's: A12-A15, with the pins chip/pinout a0 and a1 as A0 and A1
static uint16_t vrc_register(uint16_t address)
{
	const uint8_t pinA0 = (uint8_t)(1u << C.pinoutA0), pinA1 = (uint8_t)(1u << C.pinoutA1);
	const bool a0 = (address & pinA0) != 0, a1 = (address & pinA1) != 0;
	return (uint16_t)((address & 0xf000) | a0 << 0 | a1 << 1);
}

// ---- VRC1 (konami-vrc1.cpp) ----

typedef struct
{
	uint8_t programBank[3];         // 4 bits
	uint8_t characterBank[2];       // 5 bits
	uint8_t mirror;                 // 1 bit
} Vrc1;
BOARD_STATE_CHECK(Vrc1);
#define V1 BOARD_STATE(Vrc1)

static int32_t vrc1_prg_offset(uint16_t address)
{
	uint32_t bank;
	switch (address & 0xe000)
	{
	case 0x8000: bank = V1->programBank[0]; break;
	case 0xa000: bank = V1->programBank[1]; break;
	case 0xc000: bank = V1->programBank[2]; break;
	default: bank = 0xf; break;
	}
	return (int32_t)(bank << 13 | (address & 0x1fff));
}

static uint8_t vrc1_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return data;
	return cart_prg_rom((uint32_t)vrc1_prg_offset(address));
}

static void vrc1_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return;
	switch (address & 0xf000)
	{
	case 0x8000: V1->programBank[0] = data & 0x0f; break;
	case 0x9000:
		V1->mirror = data & 1;
		V1->characterBank[0] = (uint8_t)((V1->characterBank[0] & 0x0f) | (data >> 1 & 1) << 4);
		V1->characterBank[1] = (uint8_t)((V1->characterBank[1] & 0x0f) | (data >> 2 & 1) << 4);
		break;
	case 0xa000: V1->programBank[1] = data & 0x0f; break;
	case 0xc000: V1->programBank[2] = data & 0x0f; break;
	case 0xe000: V1->characterBank[0] = (uint8_t)((V1->characterBank[0] & 0x10) | (data & 0x0f)); break;
	case 0xf000: V1->characterBank[1] = (uint8_t)((V1->characterBank[1] & 0x10) | (data & 0x0f)); break;
	}
}

static uint32_t vrc1_chr(uint16_t address)
{
	return (uint32_t)V1->characterBank[(address & 0x1000) != 0] << 12 | (address & 0x0fff);
}

static uint8_t vrc1_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read((address >> V1->mirror & 0x0400) | (address & 0x03ff));
	return cart_chr_read(vrc1_chr(address), data);
}

static void vrc1_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) { ciram_write((address >> V1->mirror & 0x0400) | (address & 0x03ff), data); return; }
	cart_chr_write(vrc1_chr(address), data);
}

static const NesBoardType vrc1 = {
	"VRC1", NULL, NULL, vrc1_read_prg, vrc1_write_prg, vrc1_read_chr, vrc1_write_chr, NULL, NULL,
	vrc1_prg_offset, NULL,
};

// ---- VRC2 (konami-vrc2.cpp) ----

enum { VRC2, VRC2A };

typedef struct
{
	uint8_t programBank[2];         // 5 bits
	uint8_t characterBank[8];
	uint8_t mirror;                 // 1 bit
	uint8_t latch;                  // 1 bit
} Vrc2;
BOARD_STATE_CHECK(Vrc2);
#define V2 BOARD_STATE(Vrc2)

// the bank in a 5-bit field, as ares's n5 (VRC2's and VRC4's PRG banks: the count of 8 KB banks too)
static uint32_t vrc_banks(void) { return (uint32_t)(C.prgRomSize >> 13) & 0x1f; }

static int32_t vrc2_prg_offset(uint16_t address)
{
	const uint32_t banks = vrc_banks();
	uint32_t bank;
	switch (address & 0xe000)
	{
	case 0x8000: bank = V2->programBank[0]; break;
	case 0xa000: bank = V2->programBank[1]; break;
	case 0xc000: bank = (banks - 2) & 0x1f; break;
	default: bank = (banks - 1) & 0x1f; break;
	}
	return (int32_t)(bank << 13 | (address & 0x1fff));
}

static uint8_t vrc2_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return data;
	if (address < 0x8000)
	{
		if (!cart_has_prg_ram() && (address & 0xf000) == 0x6000) return data | V2->latch;
		if (!cart_has_prg_ram()) return data;
		return cart_prg_ram_read(address & 0x1fff, data);
	}
	return cart_prg_rom((uint32_t)vrc2_prg_offset(address));
}

// the CHR bank registers of VRC2's and VRC4's ($B000-$E003): a nibble each, low or high
static void vrc_character_bank(uint8_t *characterBank, uint16_t address, uint8_t data)
{
	const unsigned n = ((address >> 12) - 0xb) * 2 + (address >> 1 & 1);
	if (address & 1)
		characterBank[n] = (uint8_t)((characterBank[n] & 0x0f) | (data & 0x0f) << 4);
	else
		characterBank[n] = (uint8_t)((characterBank[n] & 0xf0) | (data & 0x0f));
}

static void vrc2_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return;
	if (address < 0x8000)
	{
		if (!cart_has_prg_ram() && (address & 0xf000) == 0x6000) V2->latch = data & 1;
		if (!cart_has_prg_ram()) return;
		cart_prg_ram_write(address & 0x1fff, data);
		return;
	}
	address = vrc_register(address);
	switch (address & 0xf000)
	{
	case 0x8000: V2->programBank[0] = data & 0x1f; break;
	case 0x9000: V2->mirror = data & 1; break;
	case 0xa000: V2->programBank[1] = data & 0x1f; break;
	case 0xb000: case 0xc000: case 0xd000: case 0xe000: vrc_character_bank(V2->characterBank, address, data); break;
	}
}

static uint32_t vrc2_chr(uint16_t address)
{
	uint8_t bank = V2->characterBank[address >> 10 & 7];
	if (C.revision == VRC2A) bank >>= 1;
	return (uint32_t)bank << 10 | (address & 0x03ff);
}

static uint8_t vrc2_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(vrc_ciram(V2->mirror, address));
	return cart_chr_read(vrc2_chr(address), data);
}

static void vrc2_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) { ciram_write(vrc_ciram(V2->mirror, address), data); return; }
	cart_chr_write(vrc2_chr(address), data);
}

// the latch at $6000-$6FFF a VRC2 without PRG-RAM has (written and read back)
static bool vrc2_is_register(uint16_t address, bool write)
{
	if (write && address >= 0x8000) return true;
	return !cart_has_prg_ram() && (address & 0xf000) == 0x6000;
}

static const NesBoardType vrc2 = {
	"VRC2", NULL, NULL, vrc2_read_prg, vrc2_write_prg, vrc2_read_chr, vrc2_write_chr, NULL, NULL,
	vrc2_prg_offset, vrc2_is_register,
};

// ---- VRC3 (konami-vrc3.cpp) ----

typedef struct
{
	uint8_t programBank;            // 4 bits
	uint8_t irqMode, irqEnable, irqAcknowledge;
	uint16_t irqLatch, irqCounter;
	uint8_t irqLine;
} Vrc3;
BOARD_STATE_CHECK(Vrc3);
#define V3 BOARD_STATE(Vrc3)

static void vrc3_main(void)
{
	if (V3->irqEnable)
	{
		if (V3->irqMode == 0)      // 16-bit
		{
			if (++V3->irqCounter == 0)
			{
				V3->irqLine = 1;
				V3->irqEnable = V3->irqAcknowledge;
				V3->irqCounter = V3->irqLatch;
			}
		}
		if (V3->irqMode == 1)      // 8-bit
		{
			const uint8_t low = (uint8_t)(V3->irqCounter + 1);
			V3->irqCounter = (uint16_t)((V3->irqCounter & 0xff00) | low);
			if (low == 0)
			{
				V3->irqLine = 1;
				V3->irqEnable = V3->irqAcknowledge;
				V3->irqCounter = (uint16_t)((V3->irqCounter & 0xff00) | (V3->irqLatch & 0xff));
			}
		}
	}
	nes_irq_line(V3->irqLine);
}

static int32_t vrc3_prg_offset(uint16_t address)
{
	const uint32_t bank = address < 0xc000 ? V3->programBank : 0xf;
	return (int32_t)(bank << 14 | (address & 0x3fff));
}

static uint8_t vrc3_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return data;
	if (address < 0x8000 && !cart_has_prg_ram()) return data;
	if (address < 0x8000) return cart_prg_ram_read(address & 0x1fff, data);
	return cart_prg_rom((uint32_t)vrc3_prg_offset(address));
}

static void vrc3_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return;
	if (address < 0x8000 && !cart_has_prg_ram()) return;
	if (address < 0x8000) { cart_prg_ram_write(address & 0x1fff, data); return; }
	switch (address & 0xf000)
	{
	case 0x8000: V3->irqLatch = (uint16_t)((V3->irqLatch & 0xfff0) | (data & 0x0f) << 0); break;
	case 0x9000: V3->irqLatch = (uint16_t)((V3->irqLatch & 0xff0f) | (data & 0x0f) << 4); break;
	case 0xa000: V3->irqLatch = (uint16_t)((V3->irqLatch & 0xf0ff) | (data & 0x0f) << 8); break;
	case 0xb000: V3->irqLatch = (uint16_t)((V3->irqLatch & 0x0fff) | (data & 0x0f) << 12); break;
	case 0xc000:
		V3->irqAcknowledge = data & 1;
		V3->irqEnable = data >> 1 & 1;
		V3->irqMode = data >> 2 & 1;
		if (V3->irqEnable) V3->irqCounter = V3->irqLatch;
		break;
	case 0xd000:
		V3->irqLine = 0;
		V3->irqEnable = V3->irqAcknowledge;
		break;
	case 0xf000: V3->programBank = data & 0x0f; break;
	}
}

static uint8_t vrc3_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(ciram_soldered(address, C.vertical));
	return cart_chr_ram_read(address, data);
}

static void vrc3_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) { ciram_write(ciram_soldered(address, C.vertical), data); return; }
	cart_chr_ram_write(address, data);
}

static const NesBoardType vrc3 = {
	"VRC3", NULL, vrc3_main, vrc3_read_prg, vrc3_write_prg, vrc3_read_chr, vrc3_write_chr, NULL, NULL,
	vrc3_prg_offset, NULL,
};

// ---- the IRQ counter of VRC4, VRC6 and VRC7: a prescaler of 341/3 CPU cycles (a scanline), or every cycle ----

typedef struct
{
	uint8_t latch, mode, enable, acknowledge, counter, line;
	int16_t scalar;
} VrcIrq;

static void vrc_irq_main(VrcIrq *irq)
{
	if (irq->enable)
	{
		if (irq->mode == 0)
		{
			irq->scalar = (int16_t)(irq->scalar - 3);
			if (irq->scalar <= 0)
			{
				irq->scalar = (int16_t)(irq->scalar + 341);
				if (irq->counter == 0xff)
				{
					irq->counter = irq->latch;
					irq->line = 1;
				}
				else
					irq->counter++;
			}
		}
		if (irq->mode == 1)
		{
			if (irq->counter == 0xff)
			{
				irq->counter = irq->latch;
				irq->line = 1;
			}
			else
				irq->counter++;
		}
	}
	nes_irq_line(irq->line);
}

// the control register ($F002 of VRC4's, $F001 of VRC6's, $F000 of VRC7's)
static void vrc_irq_control(VrcIrq *irq, uint8_t data)
{
	irq->acknowledge = data & 1;
	irq->enable = data >> 1 & 1;
	irq->mode = data >> 2 & 1;
	if (irq->enable)
	{
		irq->counter = irq->latch;
		irq->scalar = 341;
	}
	irq->line = 0;
}

// the acknowledge register
static void vrc_irq_acknowledge(VrcIrq *irq)
{
	irq->enable = irq->acknowledge;
	irq->line = 0;
}

// ---- VRC4 (konami-vrc4.cpp) ----

typedef struct
{
	uint8_t programMode;
	uint8_t programBank[2];         // 5 bits
	uint8_t mirror;                 // 2 bits
	uint8_t characterBank[8];
	VrcIrq irq;
} Vrc4;
BOARD_STATE_CHECK(Vrc4);
#define V4 BOARD_STATE(Vrc4)

static void vrc4_main(void) { vrc_irq_main(&V4->irq); }

static int32_t vrc4_prg_offset(uint16_t address)
{
	const uint32_t banks = vrc_banks();
	uint32_t bank;
	switch (address & 0xe000)
	{
	case 0x8000: bank = V4->programMode == 0 ? V4->programBank[0] : (banks - 2) & 0x1f; break;
	case 0xa000: bank = V4->programBank[1]; break;
	case 0xc000: bank = V4->programMode == 1 ? V4->programBank[0] : (banks - 2) & 0x1f; break;
	default: bank = (banks - 1) & 0x1f; break;
	}
	return (int32_t)(bank << 13 | (address & 0x1fff));
}

static uint8_t vrc4_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return data;
	if (address < 0x8000 && !cart_has_prg_ram()) return data;
	if (address < 0x8000) return cart_prg_ram_read(address & 0x1fff, data);
	return cart_prg_rom((uint32_t)vrc4_prg_offset(address));
}

static void vrc4_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return;
	if (address < 0x8000 && !cart_has_prg_ram()) return;
	if (address < 0x8000) { cart_prg_ram_write(address & 0x1fff, data); return; }
	address = vrc_register(address);
	switch (address)
	{
	case 0x8000: case 0x8001: case 0x8002: case 0x8003: V4->programBank[0] = data & 0x1f; break;
	case 0x9000: case 0x9001: V4->mirror = data & 3; break;
	case 0x9002: case 0x9003: V4->programMode = data >> 1 & 1; break;
	case 0xa000: case 0xa001: case 0xa002: case 0xa003: V4->programBank[1] = data & 0x1f; break;
	case 0xf000: V4->irq.latch = (uint8_t)((V4->irq.latch & 0xf0) | (data & 0x0f)); break;
	case 0xf001: V4->irq.latch = (uint8_t)((V4->irq.latch & 0x0f) | (data & 0x0f) << 4); break;
	case 0xf002: vrc_irq_control(&V4->irq, data); break;
	case 0xf003: vrc_irq_acknowledge(&V4->irq); break;
	default:
		if (address >= 0xb000 && address < 0xf000) vrc_character_bank(V4->characterBank, address, data);
		break;
	}
}

static uint32_t vrc_chr(const uint8_t *characterBank, uint16_t address)
{
	return (uint32_t)characterBank[address >> 10 & 7] << 10 | (address & 0x03ff);
}

static uint8_t vrc4_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(vrc_ciram(V4->mirror, address));
	return cart_chr_read(vrc_chr(V4->characterBank, address), data);
}

static void vrc4_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) { ciram_write(vrc_ciram(V4->mirror, address), data); return; }
	cart_chr_write(vrc_chr(V4->characterBank, address), data);
}

static const NesBoardType vrc4 = {
	"VRC4", NULL, vrc4_main, vrc4_read_prg, vrc4_write_prg, vrc4_read_chr, vrc4_write_chr, NULL, NULL,
	vrc4_prg_offset, NULL,
};

// ---- VRC5: the Q-Tai (konami-vrc5.cpp) ----
// PRG-ROM: 128 KB internal + 512 KB external (concatenated); CHR-ROM 256 KB; PRG-RAM 8 KB internal + 8 KB
// external; CHR-RAM 8 KB; QTRAM 2 KB

typedef struct
{
	uint8_t saveBank0, saveBank1;
	uint8_t saveChip0, saveChip1;   // 0: external, 1: internal
	uint8_t programBank0, programBank1, programBank2, programBank3;    // 6 bits (bank 3 fixed)
	uint8_t programChip0, programChip1, programChip2, programChip3;    // 0: internal, 1: external
	uint8_t graphicBank0, graphicBank1;
	uint16_t irqCounter, irqLatch;
	uint8_t irqRepeat, irqEnable;
	uint8_t qtramEnable;            // 0: CIRAM, 1: QTRAM
	uint8_t mirror;                 // 0: vertical, 1: horizontal
	uint8_t jisPosition;            // 2 bits
	uint8_t jisAttribute;
	uint8_t jisColumn, jisRow;      // 7 bits
	uint8_t chrLatchData, chrLatchCount;
	uint8_t qtram[0x800];
} Vrc5;
BOARD_STATE_CHECK(Vrc5);
#define V5 BOARD_STATE(Vrc5)

static void vrc5_main(void)
{
	if (V5->irqEnable)
	{
		if (++V5->irqCounter == 0)
		{
			V5->irqCounter = V5->irqLatch;
			nes_irq_line(1);
		}
	}
}

// a JIS X 0208 code point as a CIRAM tile and a QTRAM bank
static uint16_t vrc5_jis_lookup(void)
{
	static const uint8_t table[4][8] = {
		{ 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 },
		{ 0x00, 0x00, 0x40, 0x10, 0x28, 0x00, 0x18, 0x30 },
		{ 0x00, 0x00, 0x48, 0x18, 0x30, 0x08, 0x20, 0x38 },
		{ 0x00, 0x00, 0x80, 0x20, 0x38, 0x10, 0x28, 0xb0 },
	};
	const uint8_t data = table[V5->jisColumn >> 5][V5->jisRow >> 4];
	const uint8_t lo = (uint8_t)(V5->jisPosition | (V5->jisColumn & 31) << 2 | (V5->jisRow & 1) << 7);
	uint8_t hi = (uint8_t)((V5->jisRow >> 1 & 7) | (data & 0x3f) | 0x40 | V5->jisAttribute << 7);
	if (data & 0x40)
		hi &= 0xfb;
	else if (data & 0x80)
		hi |= 0x04;
	return (uint16_t)(hi << 8 | lo);
}

static int32_t vrc5_prg_offset(uint16_t address)
{
	if (address >= 0xdc00 && address <= 0xddff) return -1;
	uint32_t chip, bank;
	switch (address & 0xe000)
	{
	case 0x8000: chip = V5->programChip0, bank = V5->programBank0; break;
	case 0xa000: chip = V5->programChip1, bank = V5->programBank1; break;
	case 0xc000: chip = V5->programChip2, bank = V5->programBank2; break;
	default: chip = V5->programChip3, bank = V5->programBank3; break;
	}
	return (int32_t)((chip ? 0x20000u : 0x00000u) + (bank << 13) + (address & 0x1fff));
}

static uint8_t vrc5_read_prg(uint16_t address, uint8_t data)
{
	// (these replace program bank 2's)
	if (address >= 0xdc00 && address <= 0xdcff) return (uint8_t)(vrc5_jis_lookup() >> 0);
	if (address >= 0xdd00 && address <= 0xddff) return (uint8_t)(vrc5_jis_lookup() >> 8);
	if (address >= 0x6000 && address <= 0x6fff)
	{
		const uint32_t chip = !V5->saveChip0 ? 0x2000 : 0x0000;
		return cart_prg_ram_read(chip + ((uint32_t)V5->saveBank0 << 12) + (address & 0x0fff), data);
	}
	if (address >= 0x7000 && address <= 0x7fff)
	{
		const uint32_t chip = !V5->saveChip1 ? 0x2000 : 0x0000;
		return cart_prg_ram_read(chip + ((uint32_t)V5->saveBank1 << 12) + (address & 0x0fff), data);
	}
	if (address >= 0x8000) return cart_prg_rom((uint32_t)vrc5_prg_offset(address));
	return data;
}

static void vrc5_write_prg(uint16_t address, uint8_t data)
{
	if (address >= 0x6000 && address <= 0x6fff)
	{
		const uint32_t chip = !V5->saveChip0 ? 0x2000 : 0x0000;
		cart_prg_ram_write(chip + ((uint32_t)V5->saveBank0 << 12) + (address & 0x0fff), data);
		return;
	}
	if (address >= 0x7000 && address <= 0x7fff)
	{
		const uint32_t chip = !V5->saveChip1 ? 0x2000 : 0x0000;
		cart_prg_ram_write(chip + ((uint32_t)V5->saveBank1 << 12) + (address & 0x0fff), data);
		return;
	}
	switch (address & 0xff00)
	{
	case 0xd000: V5->saveBank0 = data & 1; V5->saveChip0 = data >> 3 & 1; break;
	case 0xd100: V5->saveBank1 = data & 1; V5->saveChip1 = data >> 3 & 1; break;
	case 0xd200:
		V5->programBank0 = data & 0x3f;
		V5->programChip0 = data >> 6 & 1;
		if (!V5->programChip0) V5->programBank0 &= 0x0f;
		break;
	case 0xd300:
		V5->programBank1 = data & 0x3f;
		V5->programChip1 = data >> 6 & 1;
		if (!V5->programChip1) V5->programBank1 &= 0x0f;
		break;
	case 0xd400:
		V5->programBank2 = data & 0x3f;
		V5->programChip2 = data >> 6 & 1;
		if (!V5->programChip2) V5->programBank2 &= 0x0f;
		break;
	case 0xd500: V5->graphicBank0 = data & 1; break;
	case 0xd600: V5->irqLatch = (uint16_t)((V5->irqLatch & 0xff00) | data); break;
	case 0xd700: V5->irqLatch = (uint16_t)((V5->irqLatch & 0x00ff) | data << 8); break;
	case 0xd800:
		V5->irqEnable = V5->irqRepeat;
		nes_irq_line(0);
		break;
	case 0xd900:
		V5->irqRepeat = data & 1;
		V5->irqEnable = data >> 1 & 1;
		V5->irqCounter = V5->irqLatch;
		nes_irq_line(0);
		break;
	case 0xda00: V5->qtramEnable = data & 1; V5->mirror = data >> 1 & 1; break;
	case 0xdb00: V5->jisPosition = data & 3; V5->jisAttribute = data >> 2 & 1; break;
	case 0xdc00: V5->jisColumn = data & 0x7f; break;
	case 0xdd00: V5->jisRow = data & 0x7f; break;
	}
}

static uint8_t vrc5_read_chr(uint16_t address, uint8_t data)
{
	if (address <= 0x1fff && V5->chrLatchCount)
	{
		// (A12 is ignored here)
		V5->chrLatchCount--;
		data = V5->chrLatchData;
		if ((data & 0x80) && (data & 0x40) && (address & 1 << 3))
			data = 0xff;
		else if (data & 0x40)
			data = cart_chr_rom_read(((uint32_t)(data & 0x3f) << 12) + (address & 0x0fff), data);
		else
			data = cart_chr_ram_read(((uint32_t)(data & 1) << 12) + (address & 0x0fff), data);
		return data;
	}
	if (address <= 0x0fff) return cart_chr_ram_read(((uint32_t)V5->graphicBank0 << 12) + (address & 0x0fff), data);
	if (address <= 0x1fff) return cart_chr_ram_read(((uint32_t)V5->graphicBank1 << 12) + (address & 0x0fff), data);
	if (address <= 0x2fff)
	{
		const uint32_t a = (address >> V5->mirror & 0x400) | (address & 0x3ff);
		const uint8_t ciram = ciram_read(a);
		const uint8_t qtram = V5->qtram[a];
		// (ares's hack: how does the VRC5 know the nametable entries are being fetched?)
		const uint32_t x = nes.ppu.lx;
		if ((x >= 1 && x <= 256) || (x >= 321 && x <= 336))
		{
			const uint32_t step = (x - 1) & 7;
			if (step == 0)
			{
				// a nametable fetch: the next two tile data fetches are the QTRAM's
				V5->chrLatchData = qtram;
				V5->chrLatchCount = 2;
			}
		}
		return !V5->qtramEnable ? ciram : qtram;
	}
	return data;    // (should never occur)
}

static void vrc5_write_chr(uint16_t address, uint8_t data)
{
	if (address <= 0x0fff) { cart_chr_ram_write(((uint32_t)V5->graphicBank0 << 12) + (address & 0x0fff), data); return; }
	if (address <= 0x1fff) { cart_chr_ram_write(((uint32_t)V5->graphicBank1 << 12) + (address & 0x0fff), data); return; }
	if (address <= 0x2fff)
	{
		const uint32_t a = (address >> V5->mirror & 0x400) | (address & 0x3ff);
		if (!V5->qtramEnable)
			ciram_write(a, data);
		else
			V5->qtram[a] = data;
	}
}

static void vrc5_power(void)
{
	V5->programBank3 = 0x3f;
	V5->programChip3 = 1;
	V5->graphicBank1 = 1;
}

// the JIS lookup is read at $DC00-$DDFF
static bool vrc5_is_register(uint16_t address, bool write)
{
	if (write) return address >= 0x8000;
	return address >= 0xdc00 && address <= 0xddff;
}

static const NesBoardType vrc5 = {
	"VRC5", vrc5_power, vrc5_main, vrc5_read_prg, vrc5_write_prg, vrc5_read_chr, vrc5_write_chr, NULL, NULL,
	vrc5_prg_offset, vrc5_is_register,
};

// ---- VRC6 (konami-vrc6.cpp) ----

typedef struct
{
	uint8_t mode;                   // 1 bit
	uint8_t duty;                   // 3 bits
	uint8_t volume;                 // 4 bits
	uint8_t enable;
	uint16_t frequency, divider;    // 12 bits
	uint8_t cycle, output;          // 4 bits
} Vrc6Pulse;

typedef struct
{
	uint8_t rate;                   // 6 bits
	uint8_t enable;
	uint16_t frequency, divider;    // 12 bits
	uint8_t phase;                  // 1 bit
	uint8_t stage;                  // 3 bits
	uint8_t accumulator;
	uint8_t output;                 // 5 bits
} Vrc6Sawtooth;

typedef struct
{
	Vrc6Pulse pulse1, pulse2;
	Vrc6Sawtooth sawtooth;
	uint8_t programBank[2];
	uint8_t characterBank[8];
	uint8_t mirror;                 // 2 bits
	VrcIrq irq;
} Vrc6;
BOARD_STATE_CHECK(Vrc6);
#define V6 BOARD_STATE(Vrc6)

static void vrc6_pulse_clock(Vrc6Pulse *p)
{
	p->divider = (uint16_t)((p->divider - 1) & 0xfff);
	if (p->divider == 0)
	{
		p->divider = (uint16_t)((p->frequency + 1) & 0xfff);
		p->cycle = (uint8_t)((p->cycle + 1) & 0xf);
		p->output = (p->mode == 1 || p->cycle > p->duty) ? p->volume : 0;
	}
	if (!p->enable) p->output = 0;
}

static void vrc6_sawtooth_clock(Vrc6Sawtooth *s)
{
	s->divider = (uint16_t)((s->divider - 1) & 0xfff);
	if (s->divider == 0)
	{
		s->divider = (uint16_t)((s->frequency + 1) & 0xfff);
		s->phase ^= 1;
		if (s->phase == 0)
		{
			s->accumulator = (uint8_t)(s->accumulator + s->rate);
			s->stage = (uint8_t)((s->stage + 1) & 7);
			if (s->stage == 7)
			{
				s->stage = 0;
				s->accumulator = 0;
			}
		}
	}
	s->output = (uint8_t)(s->accumulator >> 3);
	if (!s->enable) s->output = 0;
}

static void vrc6_main(void)
{
	vrc_irq_main(&V6->irq);
	vrc6_pulse_clock(&V6->pulse1);
	vrc6_pulse_clock(&V6->pulse2);
	vrc6_sawtooth_clock(&V6->sawtooth);
	const double output = (V6->pulse1.output + V6->pulse2.output + V6->sawtooth.output) / 61.0 * 0.5;
	C.audio = (int32_t)(-output * 32768.0);
}

static int32_t vrc6_prg_offset(uint16_t address)
{
	if ((address & 0xc000) == 0x8000) return (int32_t)((uint32_t)V6->programBank[0] << 14 | (address & 0x3fff));
	if ((address & 0xe000) == 0xc000) return (int32_t)((uint32_t)V6->programBank[1] << 13 | (address & 0x1fff));
	if ((address & 0xe000) == 0xe000) return (int32_t)(0xffu << 13 | (address & 0x1fff));
	return 0;
}

static uint8_t vrc6_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return data;
	if (address < 0x8000 && !cart_has_prg_ram()) return data;
	if (address < 0x8000) return cart_prg_ram_read(address & 0x1fff, data);
	return cart_prg_rom((uint32_t)vrc6_prg_offset(address));
}

static void vrc6_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return;
	if (address < 0x8000 && !cart_has_prg_ram()) return;
	if (address < 0x8000) { cart_prg_ram_write(address & 0x1fff, data); return; }
	address = vrc_register(address);
	switch (address)
	{
	case 0x8000: case 0x8001: case 0x8002: case 0x8003: V6->programBank[0] = data; break;
	case 0x9000:
		V6->pulse1.volume = data & 0x0f;
		V6->pulse1.duty = data >> 4 & 7;
		V6->pulse1.mode = data >> 7 & 1;
		break;
	case 0x9001: V6->pulse1.frequency = (uint16_t)((V6->pulse1.frequency & 0xf00) | data); break;
	case 0x9002:
		V6->pulse1.frequency = (uint16_t)((V6->pulse1.frequency & 0x0ff) | (data & 0x0f) << 8);
		V6->pulse1.enable = data >> 7 & 1;
		break;
	case 0xa000:
		V6->pulse2.volume = data & 0x0f;
		V6->pulse2.duty = data >> 4 & 7;
		V6->pulse2.mode = data >> 7 & 1;
		break;
	case 0xa001: V6->pulse2.frequency = (uint16_t)((V6->pulse2.frequency & 0xf00) | data); break;
	case 0xa002:
		V6->pulse2.frequency = (uint16_t)((V6->pulse2.frequency & 0x0ff) | (data & 0x0f) << 8);
		V6->pulse2.enable = data >> 7 & 1;
		break;
	case 0xb000: V6->sawtooth.rate = data & 0x3f; break;
	case 0xb001: V6->sawtooth.frequency = (uint16_t)((V6->sawtooth.frequency & 0xf00) | data); break;
	case 0xb002:
		V6->sawtooth.frequency = (uint16_t)((V6->sawtooth.frequency & 0x0ff) | (data & 0x0f) << 8);
		V6->sawtooth.enable = data >> 7 & 1;
		break;
	case 0xb003: V6->mirror = data >> 2 & 3; break;
	case 0xc000: case 0xc001: case 0xc002: case 0xc003: V6->programBank[1] = data; break;
	case 0xd000: case 0xd001: case 0xd002: case 0xd003:
		V6->characterBank[address & 3] = data;
		break;
	case 0xe000: case 0xe001: case 0xe002: case 0xe003:
		V6->characterBank[4 + (address & 3)] = data;
		break;
	case 0xf000: V6->irq.latch = data; break;
	case 0xf001: vrc_irq_control(&V6->irq, data); break;
	case 0xf002: vrc_irq_acknowledge(&V6->irq); break;
	}
}

static uint8_t vrc6_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(vrc_ciram(V6->mirror, address));
	return cart_chr_read(vrc_chr(V6->characterBank, address), data);
}

static void vrc6_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) { ciram_write(vrc_ciram(V6->mirror, address), data); return; }
	cart_chr_write(vrc_chr(V6->characterBank, address), data);
}

static void vrc6_power(void)
{
	V6->pulse1.divider = 1;
	V6->pulse2.divider = 1;
	V6->sawtooth.divider = 1;
}

static const NesBoardType vrc6 = {
	"VRC6", vrc6_power, vrc6_main, vrc6_read_prg, vrc6_write_prg, vrc6_read_chr, vrc6_write_chr, NULL, NULL,
	vrc6_prg_offset, NULL,
};

// ---- the YM2413 (OPLL) of the VRC7 (ares/component/audio/ym2413/, by Talarubi) ----

enum { YM_TRIGGER, YM_ATTACK, YM_DECAY, YM_SUSTAIN, YM_RELEASE };

typedef struct
{
	uint8_t slot;                   // 1-18
	uint8_t keyOn, sustainOn;
	uint8_t multiple;               // 4 bits
	uint8_t scaleRate, sustainable, vibrato, tremolo;
	uint8_t scaleLevel;             // 2 bits
	uint8_t waveform;
	uint8_t attack, decay, sustain, release;    // 4 bits
	uint8_t totalLevel;             // 6 bits
	uint8_t audible;
	// the envelope generator
	uint8_t state;                  // 3 bits
	uint8_t rate;                   // 7 bits
	uint8_t divider;                // 4 bits
	uint64_t sequence;
	uint8_t envelope;               // 7 bits
	uint8_t level;                  // 7 bits
	// the phase generator
	uint16_t fnumber;               // 9 bits
	uint8_t block;                  // 3 bits
	uint32_t pitch[8];              // 19 bits
	uint32_t phase;                 // 19 bits
	// the output
	int16_t output, prior;          // 12 bits, signed
} YmOperator;

typedef struct
{
	uint8_t tone;                   // 4 bits
	uint16_t fnumber;               // 9 bits
	uint8_t block;                  // 3 bits
	uint8_t level;                  // 4 bits
	uint8_t feedback;               // 3 bits
	YmOperator modulator, carrier;
} YmVoice;

typedef struct
{
	uint8_t melodicTones[15][8];
	uint8_t rhythmTones[3][8];
	uint8_t customTone[8];
	YmVoice voices[9];
	uint32_t clock;
	uint8_t address;
	uint8_t rhythmMode;
	uint32_t noise;                 // 23 bits
	uint8_t isVRC7;
} Ym2413;

static const int8_t ymLevelScaling[16] = {
	// -6 dB/octave, -6 dB/8 units (by fnumber's bits 5-8)
	0, 24, 32, 37, 40, 43, 45, 47, 48, 50, 51, 52, 53, 54, 55, 56,
};

static const uint64_t ymEnvelopeSteps[17][2] = {
	// { the attack sequence, the decay sequence }
	{ 0x0101010101010101, 0x0101010101010101 },     // 4..44
	{ 0x0101110101011101, 0x0101110101011101 },     // 5..45
	{ 0x0111011101110111, 0x0111011101110111 },     // 6..46
	{ 0x0111111101111111, 0x0111111101111111 },     // 7..47
	{ 0x1111111111111111, 0x0101010101010101 },     // 48
	{ 0x1121112111211121, 0x0101110101011101 },     // 49
	{ 0x1212121212121212, 0x0111011101110111 },     // 50
	{ 0x1222122212221222, 0x0111111101111111 },     // 51
	{ 0x2222222222222222, 0x0101010101010101 },     // 52
	{ 0x2242224222422242, 0x0101010111110101 },     // 53
	{ 0x2424242424242424, 0x0101111101011111 },     // 54
	{ 0x2444244424442444, 0x0101111111111111 },     // 55
	{ 0x4444444444444444, 0x1111111111111111 },     // 56
	{ 0x4484448444844484, 0x1111111122221111 },     // 57
	{ 0x4848484848484848, 0x1111222211112222 },     // 58
	{ 0x4888488848884888, 0x1111222222222222 },     // 59
	{ 0x0000000000000000, 0x2222222222222222 },     // 60+
};

static const uint8_t ymMelodicTonesOPLL[15][8] = {
	{ 0x71, 0x61, 0x1e, 0x17, 0xd0, 0x78, 0x00, 0x17 },
	{ 0x13, 0x41, 0x1a, 0x0d, 0xd8, 0xf7, 0x23, 0x13 },
	{ 0x13, 0x01, 0x99, 0x00, 0xf2, 0xc4, 0x11, 0x23 },
	{ 0x31, 0x61, 0x0e, 0x07, 0xa8, 0x64, 0x70, 0x27 },
	{ 0x32, 0x21, 0x1e, 0x06, 0xe0, 0x76, 0x00, 0x28 },
	{ 0x31, 0x22, 0x16, 0x05, 0xe0, 0x71, 0x00, 0x18 },
	{ 0x21, 0x61, 0x1d, 0x07, 0x82, 0x81, 0x10, 0x07 },
	{ 0x23, 0x21, 0x2d, 0x14, 0xa2, 0x72, 0x00, 0x07 },
	{ 0x61, 0x61, 0x1b, 0x06, 0x64, 0x65, 0x10, 0x17 },
	{ 0x41, 0x61, 0x0b, 0x18, 0x85, 0xf7, 0x71, 0x07 },
	{ 0x13, 0x01, 0x83, 0x11, 0xfa, 0xe4, 0x10, 0x04 },
	{ 0x17, 0xc1, 0x24, 0x07, 0xf8, 0xf8, 0x22, 0x12 },
	{ 0x61, 0x50, 0x0c, 0x05, 0xc2, 0xf5, 0x20, 0x42 },
	{ 0x01, 0x01, 0x55, 0x03, 0xc9, 0x95, 0x03, 0x02 },
	{ 0x61, 0x41, 0x89, 0x03, 0xf1, 0xe4, 0x40, 0x13 },
};

static const uint8_t ymRhythmTonesOPLL[3][8] = {
	{ 0x01, 0x01, 0x18, 0x0f, 0xdf, 0xf8, 0x6a, 0x6d },
	{ 0x01, 0x01, 0x00, 0x00, 0xc8, 0xd8, 0xa7, 0x48 },
	{ 0x05, 0x01, 0x00, 0x00, 0xf8, 0xaa, 0x59, 0x55 },
};

static const uint8_t ymMelodicTonesVRC7[15][8] = {
	{ 0x03, 0x21, 0x05, 0x06, 0xe8, 0x81, 0x42, 0x27 },     // 1: violin
	{ 0x13, 0x41, 0x14, 0x0d, 0xd8, 0xf6, 0x23, 0x12 },     // 2: guitar
	{ 0x11, 0x11, 0x08, 0x08, 0xfa, 0xb2, 0x20, 0x12 },     // 3: piano
	{ 0x31, 0x61, 0x0c, 0x07, 0xa8, 0x64, 0x61, 0x27 },     // 4: flute
	{ 0x32, 0x21, 0x1e, 0x06, 0xe1, 0x76, 0x01, 0x28 },     // 5: clarinet
	{ 0x02, 0x01, 0x06, 0x00, 0xa3, 0xe2, 0xf4, 0xf4 },     // 6: oboe
	{ 0x21, 0x61, 0x1d, 0x07, 0x82, 0x81, 0x11, 0x07 },     // 7: trumpet
	{ 0x23, 0x21, 0x22, 0x17, 0xa2, 0x72, 0x01, 0x17 },     // 8: organ
	{ 0x35, 0x11, 0x25, 0x00, 0x40, 0x73, 0x72, 0x01 },     // 9: horn
	{ 0xb5, 0x01, 0x0f, 0x0f, 0xa8, 0xa5, 0x51, 0x02 },     // a: synthesizer
	{ 0x17, 0xc1, 0x24, 0x07, 0xf8, 0xf8, 0x22, 0x12 },     // b: harpsichord
	{ 0x71, 0x23, 0x11, 0x06, 0x65, 0x74, 0x18, 0x16 },     // c: vibraphone
	{ 0x01, 0x02, 0xd3, 0x05, 0xc9, 0x95, 0x03, 0x02 },     // d: synthesizer bass
	{ 0x61, 0x63, 0x0c, 0x00, 0x94, 0xc0, 0x33, 0xf6 },     // e: acoustic bass
	{ 0x21, 0x72, 0x0d, 0x00, 0xc1, 0xd5, 0x56, 0x06 },     // f: electric guitar
};

static const uint8_t ymRhythmTonesVRC7[3][8] = {
	{ 0x01, 0x01, 0x18, 0x0f, 0xdf, 0xf8, 0x6a, 0x6d },     // 7, 13/16: bass drum
	{ 0x01, 0x01, 0x00, 0x00, 0xc8, 0xd8, 0xa7, 0x48 },     // 8, 14/17: hihat, snare drum
	{ 0x05, 0x01, 0x00, 0x00, 0xf8, 0xaa, 0x59, 0x55 },     // 9, 15/18: tomtom, top cymbal
};

static uint16_t ymSinTable[1 << 10];   // 13 bits
static int16_t ymExpTable[1 << 9];     // 12 bits, signed

// ares's i12: the low 12 bits, sign-extended
static int16_t ym_i12(int64_t value)
{
	value &= 0xfff;
	return (int16_t)(value >= 0x800 ? value - 0x1000 : value);
}

static uint8_t ym_release_rate(const YmOperator *o)
{
	if (o->state == YM_TRIGGER) return 13;
	if (o->state == YM_ATTACK) return o->attack;
	if (o->state == YM_DECAY) return o->decay;
	if (o->state == YM_SUSTAIN) return o->sustainable ? 0 : o->release;
	// the release state
	if (!o->audible) return 0;      // (should never happen)
	if (o->sustainOn) return 5;     // (carriers only)
	return o->sustainable ? o->release : 7;
}

// ares's Operator::update (state: the new state, or -1 for none)
static void ym_operator_update(YmOperator *o, int state)
{
	if (state >= 0) o->state = (uint8_t)(state & 7);

	const int baseRate = ym_release_rate(o);
	const int ksr = (2 * o->block + (o->fnumber >> 8 & 1)) >> (o->scaleRate ? 0 : 2);

	const int rate = baseRate ? 4 * baseRate + ksr : 0;
	o->rate = (uint8_t)((60 < rate ? 60 : rate) & 0x7f);
	const int low = o->state == YM_ATTACK ? 2 : 0, high = 13 - o->rate / 4;
	o->divider = (uint8_t)((low > high ? low : high) & 0xf);
	o->sequence = ymEnvelopeSteps[o->rate < 48 ? o->rate % 4 : o->rate - 44][o->state == YM_ATTACK ? 0 : 1];

	const int ksl = ymLevelScaling[o->fnumber >> 5 & 15] + 8 * o->block - 56;
	const int scaled = o->scaleLevel ? ksl : 0;
	o->level = o->totalLevel;
	o->level = (uint8_t)((o->level + ((0 > scaled ? 0 : scaled) >> (3 - o->scaleLevel))) & 0x7f);
	const int f = o->fnumber >> 6 & 7;
	int64_t m = o->multiple;
	const int64_t lfo[8] = { 0, -f / 2, -f, -f / 2, 0, +f / 2, +f, +f / 2 };

	m += (m == 14) - (m == 13 || m == 11);  // (unimplemented: maps to 15, 12 or 10)
	m = 1 > 2 * m ? 1 : (int)(2 * m);      // (0 => 1/2, which truncates fnumber's bit 0)

	for (int n = 0; n < 8; n++)
		o->pitch[n] = (uint32_t)((((int64_t)o->fnumber + lfo[n]) * m / 2) << o->block) & 0x7ffff;
}

// ares's Operator::synchronize (modulator: NULL for none)
static void ym_operator_synchronize(YmOperator *o, bool hard, YmOperator *modulator)
{
	if (o->state == YM_TRIGGER && (o->envelope >> 2 & 31) == 31)
	{
		ym_operator_update(o, YM_ATTACK);
		if (o->rate >= 60) { ym_operator_update(o, YM_DECAY); o->envelope = 0; }
		if (hard) o->phase = 0;
		if (modulator)
		{
			ym_operator_update(modulator, YM_ATTACK);
			if (modulator->rate >= 60) { ym_operator_update(modulator, YM_DECAY); modulator->envelope = 0; }
			if (hard) modulator->phase = 0;
		}
	}
	if (o->state == YM_ATTACK && o->envelope == 0x00) ym_operator_update(o, YM_DECAY);
	if (o->state == YM_DECAY && o->envelope >= o->sustain << 3) ym_operator_update(o, YM_SUSTAIN);
	if (modulator) ym_operator_synchronize(modulator, hard, NULL);
}

// (only carriers, never modulators, call trigger)
static void ym_operator_trigger(YmOperator *o, uint8_t key, uint8_t sustain)
{
	o->sustainOn = sustain;
	if (o->keyOn == key) return;
	o->keyOn = key;
	ym_operator_update(o, o->keyOn ? YM_TRIGGER : YM_RELEASE);
}

static int16_t ym_operator_clock(YmOperator *o, uint64_t clock, int64_t offset, int64_t modulation)
{
	uint32_t y = ymSinTable[(uint64_t)(offset + modulation) & 0x3ff];     // 14 bits
	if (o->waveform & ~(int)(y & 1)) y = ymSinTable[0];
	const uint64_t w = clock / 64 % 210 * o->tremolo;
	const uint64_t lfo = (w < 105 ? w : 210 - w) >> 3;
	y = (y + ((uint32_t)o->envelope << 5)) & 0x3fff;
	y = (y + ((uint32_t)o->level << 6)) & 0x3fff;
	y = (uint32_t)((y + (lfo << 5)) & 0x3fff);
	o->prior = o->output;
	o->output = ym_i12((int64_t)ymExpTable[y & 0x1ff] >> (y >> 9 & 31));
	o->phase = (o->phase + o->pitch[clock / 1024 % 8 * o->vibrato]) & 0x7ffff;
	const int lsbs = o->divider ? (int)(clock & ((1ull << o->divider) - 1)) : 0;
	if (o->rate && (o->state == YM_ATTACK ? lsbs & -4 : lsbs) == 0)
	{
		const uint64_t msbs = (clock >> o->divider) & 0xf;
		int64_t step = (int64_t)(o->sequence << (4 * msbs) >> 60 & 0xf);
		if (o->state == YM_ATTACK) step = ~(int)o->envelope * step >> 4;
		const int64_t sum = o->envelope + step;
		const int low = 0x7f < sum ? 0x7f : (int)sum;
		o->envelope = (uint8_t)((0x00 > low ? 0x00 : low) & 0x7f);
	}
	return o->output;
}

// ares's Voice::update (data: a tone's 8 bytes, or NULL)
static void ym_voice_update(YmVoice *v, const uint8_t *data)
{
	YmOperator *modulator = &v->modulator, *carrier = &v->carrier;
	if (data)
	{
		modulator->multiple = data[0] & 0x0f;
		modulator->scaleRate = data[0] >> 4 & 1;
		modulator->sustainable = data[0] >> 5 & 1;
		modulator->vibrato = data[0] >> 6 & 1;
		modulator->tremolo = data[0] >> 7 & 1;

		carrier->multiple = data[1] & 0x0f;
		carrier->scaleRate = data[1] >> 4 & 1;
		carrier->sustainable = data[1] >> 5 & 1;
		carrier->vibrato = data[1] >> 6 & 1;
		carrier->tremolo = data[1] >> 7 & 1;

		modulator->totalLevel = data[2] & 0x3f;
		modulator->scaleLevel = (uint8_t)((data[2] >> 6 & 1) << 1 | (data[2] >> 7 & 1));   // (bits swapped)

		v->feedback = data[3] & 7;
		modulator->waveform = data[3] >> 3 & 1;
		carrier->waveform = data[3] >> 4 & 1;
		carrier->scaleLevel = (uint8_t)((data[3] >> 6 & 1) << 1 | (data[3] >> 7 & 1));     // (bits swapped)

		modulator->decay = data[4] & 0x0f;
		modulator->attack = data[4] >> 4;
		carrier->decay = data[5] & 0x0f;
		carrier->attack = data[5] >> 4;
		modulator->release = data[6] & 0x0f;
		modulator->sustain = data[6] >> 4;
		carrier->release = data[7] & 0x0f;
		carrier->sustain = data[7] >> 4;
	}

	modulator->block = v->block;
	modulator->fnumber = v->fnumber;
	if (modulator->audible) modulator->totalLevel = (uint8_t)((v->tone << 2) & 0x3f);
	ym_operator_update(modulator, -1);

	carrier->block = v->block;
	carrier->fnumber = v->fnumber;
	carrier->totalLevel = (uint8_t)((v->level << 2) & 0x3f);
	ym_operator_update(carrier, -1);
}

static void ym_reload(Ym2413 *ym, unsigned index)
{
	YmVoice *v = &ym->voices[index];
	v->modulator.audible = ym->rhythmMode && index > 6;
	v->carrier.audible = 1;
	if (ym->rhythmMode && index >= 6) ym_voice_update(v, ym->rhythmTones[index - 6]);
	else if (v->tone) ym_voice_update(v, ym->melodicTones[v->tone - 1]);
	else ym_voice_update(v, ym->customTone);
}

static void ym_power(Ym2413 *ym, bool isVRC7)
{
	memcpy(ym->melodicTones, isVRC7 ? ymMelodicTonesVRC7 : ymMelodicTonesOPLL, sizeof ym->melodicTones);
	memcpy(ym->rhythmTones, isVRC7 ? ymRhythmTonesVRC7 : ymRhythmTonesOPLL, sizeof ym->rhythmTones);
	memset(ym->customTone, 0x00, sizeof ym->customTone);

	if (!ymSinTable[0] || !ymExpTable[0])
		for (unsigned x = 0; x < 0x100; x++)
		{
			const double pi = 3.14159265358979323846;
			// 10.9 fixed-point phases
			const double y = sin((2 * x + 1) * pi / 1024.0);           // 0x400 units to 2 pi radians
			const double z = -(1 << 8) * log(y) / log(2);               // to -6 dB/256 units
			const double s = (1 << 10) * pow(2, (uint8_t)~x / 256.0);   // 0x7fa .. 0x400

			ymSinTable[0x000 + x] = ymSinTable[0x1ff - x] = (uint16_t)(((uint32_t)(z + 0.5) * 2 + 1) & 0x1fff);
			ymSinTable[0x200 + x] = ymSinTable[0x3ff - x] = (uint16_t)(((uint32_t)(z + 0.5) * 2 + 0) & 0x1fff);

			ymExpTable[x * 2 + 1] = ym_i12(+(uint32_t)(s + 0.5));
			ymExpTable[x * 2 + 0] = ym_i12(~(uint32_t)(s + 0.5));
		}

	ym->clock = 0;
	ym->address = 0;
	ym->rhythmMode = 0;
	ym->noise = 1;
	ym->isVRC7 = isVRC7;
	for (unsigned n = 0; n < 9; n++)
	{
		memset(&ym->voices[n], 0, sizeof ym->voices[n]);
		ym->voices[n].modulator.state = ym->voices[n].carrier.state = YM_RELEASE;
		ym->voices[n].modulator.envelope = ym->voices[n].carrier.envelope = 0x7f;
		ym_reload(ym, n);
	}

	for (unsigned n = 0; n < 3; n++)
	{
		ym->voices[3 * n + 0].modulator.slot = (uint8_t)(1 + 6 * n);
		ym->voices[3 * n + 1].modulator.slot = (uint8_t)(2 + 6 * n);
		ym->voices[3 * n + 2].modulator.slot = (uint8_t)(3 + 6 * n);
		ym->voices[3 * n + 0].carrier.slot = (uint8_t)(4 + 6 * n);
		ym->voices[3 * n + 1].carrier.slot = (uint8_t)(5 + 6 * n);
		ym->voices[3 * n + 2].carrier.slot = (uint8_t)(6 + 6 * n);
	}
}

static void ym_address(Ym2413 *ym, uint8_t data) { ym->address = data; }

static void ym_write(Ym2413 *ym, uint8_t data)
{
	const unsigned index = (ym->address & 0x0f) % 9;
	YmVoice *voice = &ym->voices[index];

	if (ym->address <= 0x07)
	{
		ym->customTone[ym->address] = data;
		for (unsigned n = 0; n < 9; n++)
			if (ym->voices[n].tone == 0) ym_reload(ym, n);
		return;
	}

	if (ym->address == 0x0e)
	{
		if (ym->isVRC7) return;
		if (ym->rhythmMode != (data >> 5 & 1))
		{
			ym->rhythmMode = data >> 5 & 1;
			for (unsigned n = 0; n < 9; n++) ym_reload(ym, n);
		}
		if (ym->rhythmMode)
		{
			ym_operator_trigger(&ym->voices[7].modulator, data >> 0 & 1, 0);  // hihat
			ym_operator_trigger(&ym->voices[8].carrier, data >> 1 & 1, 0);    // cymbal
			ym_operator_trigger(&ym->voices[8].modulator, data >> 2 & 1, 0);  // tomtom
			ym_operator_trigger(&ym->voices[7].carrier, data >> 3 & 1, 0);    // snare
			ym_operator_trigger(&ym->voices[6].carrier, data >> 4 & 1, 0);    // bass
		}
		return;
	}

	if (ym->address == 0x0f)
		return;     // (the test register is not emulated)

	if (ym->address >= 0x10 && ym->address <= 0x1f)    // ($19+ mirror $10+)
	{
		if (ym->isVRC7 && index >= 6) return;
		voice->fnumber = (uint16_t)((voice->fnumber & 0x100) | data);
		ym_voice_update(voice, NULL);
		return;
	}

	if (ym->address >= 0x20 && ym->address <= 0x2f)    // ($29+ mirror $20+)
	{
		if (ym->isVRC7 && index >= 6) return;
		voice->fnumber = (uint16_t)((voice->fnumber & 0x0ff) | (data & 1) << 8);
		voice->block = data >> 1 & 7;
		const uint8_t keyOn = data >> 4 & 1;
		const uint8_t sustainOn = data >> 5 & 1;
		ym_voice_update(voice, NULL);
		ym_operator_trigger(&voice->carrier, keyOn, sustainOn);
		return;
	}

	if (ym->address >= 0x30 && ym->address <= 0x3f)    // ($39+ mirror $30+)
	{
		if (ym->isVRC7 && index >= 6) return;
		voice->level = data & 0x0f;
		voice->tone = data >> 4;
		if (ym->rhythmMode && index >= 6) ym_voice_update(voice, NULL);
		else if (voice->tone) ym_voice_update(voice, ym->melodicTones[voice->tone - 1]);
		else ym_voice_update(voice, ym->customTone);
		return;
	}
}

static uint32_t ym_metallic(uint32_t a, uint32_t b)
{
	return ((a >> 16 & 1) ^ (a >> 11 & 1)) | (a >> 12 & 1) | (b >> 14 & 1) | (b >> 12 & 1);
}

static void ym_clock_melodic(Ym2413 *ym, YmVoice *voice, int *sum)
{
	const int mask = -(1 << (12 - 9));
	const int input = (voice->modulator.output + voice->modulator.prior) >> (8 - voice->feedback);
	ym_operator_clock(&voice->modulator, ym->clock, voice->modulator.phase >> 9, voice->feedback ? input : 0);
	ym_operator_clock(&voice->carrier, ym->clock, voice->carrier.phase >> 9, voice->modulator.output * 2);
	ym_operator_synchronize(&voice->carrier, true, &voice->modulator);
	*sum += mask & voice->carrier.output;
}

static double ym_clock(Ym2413 *ym)
{
	int melody = 0;
	int rhythm = 0;
	const int mask = -(1 << (12 - 9));

	for (unsigned index = 0; index < (ym->rhythmMode ? 6u : 9u); index++)
		ym_clock_melodic(ym, &ym->voices[index], &melody);

	if (ym->rhythmMode)
	{
		YmOperator *hihat = &ym->voices[7].modulator, *snare = &ym->voices[7].carrier;
		YmOperator *tomtom = &ym->voices[8].modulator, *cymbal = &ym->voices[8].carrier;
		const uint32_t noise = ym->noise & 1;
		const uint32_t m = ym_metallic(hihat->phase, cymbal->phase);
		ym_clock_melodic(ym, &ym->voices[6], &rhythm);   // the bass drum
		rhythm += mask & ym_operator_clock(hihat, ym->clock, m << 9 | ((m ^ noise) ? 52 : 208), 0);
		rhythm += mask & ym_operator_clock(tomtom, ym->clock, tomtom->phase >> 9, 0);
		rhythm += mask & ym_operator_clock(snare, ym->clock, (1 << ((snare->phase >> 17 & 1) + 8)) ^ noise << 8, 0);
		rhythm += mask & ym_operator_clock(cymbal, ym->clock, m << 9 | 256, 0);
		ym_operator_synchronize(hihat, false, NULL);
		ym_operator_synchronize(snare, true, NULL);
		ym_operator_synchronize(tomtom, true, NULL);
		ym_operator_synchronize(cymbal, false, NULL);
	}

	const int mix = melody + 2 * rhythm;
	ym->noise = ((ym->noise >> 1) ^ (ym->noise & 1) * (1u << 22 | 1u << 8 | 1u << 7 | 1u << 0)) & 0x7fffff;
	if (++ym->clock == 210u << 12) ym->clock -= 210u << 12;
	return mix / 32768.0 * 4.0;
}

// ---- VRC7 (konami-vrc7.cpp) ----

typedef struct
{
	uint8_t programBank[3];
	uint8_t characterBank[8];
	uint8_t mirror;                 // 2 bits
	uint8_t disableFM, ramEnable;
	VrcIrq irq;
	uint8_t divider;                // 6 bits
	Ym2413 ym2413;
} Vrc7;
BOARD_STATE_CHECK(Vrc7);
#define V7 BOARD_STATE(Vrc7)

static void vrc7_main(void)
{
	vrc_irq_main(&V7->irq);
	if (++V7->divider == 36)
	{
		V7->divider = 0;
		double sample = 0.0;
		if (!V7->disableFM) sample = ym_clock(&V7->ym2413);
		C.audio = (int32_t)(sample * 32768.0);
	}
}

static int32_t vrc7_prg_offset(uint16_t address)
{
	uint32_t bank;
	switch (address & 0xe000)
	{
	case 0x8000: bank = V7->programBank[0]; break;
	case 0xa000: bank = V7->programBank[1]; break;
	case 0xc000: bank = V7->programBank[2]; break;
	default: bank = 0xff; break;
	}
	return (int32_t)(bank << 13 | (address & 0x1fff));
}

static uint8_t vrc7_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return data;
	if (address < 0x8000 && (!cart_has_prg_ram() || !V7->ramEnable)) return data;
	if (address < 0x8000) return cart_prg_ram_read(address, data);
	return cart_prg_rom((uint32_t)vrc7_prg_offset(address));
}

static void vrc7_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return;
	if (address < 0x8000 && (!cart_has_prg_ram() || !V7->ramEnable)) return;
	if (address < 0x8000) { cart_prg_ram_write(address, data); return; }

	const bool a0 = (address & (uint8_t)(1u << C.pinoutA0)) != 0;
	address = (uint16_t)((address & 0xf020) | a0);
	switch (address)
	{
	case 0x8000: V7->programBank[0] = data; break;
	case 0x8001: V7->programBank[1] = data; break;
	case 0x9000: V7->programBank[2] = data; break;
	case 0x9001: ym_address(&V7->ym2413, data); break;
	case 0x9021: ym_write(&V7->ym2413, data); break;
	case 0xa000: V7->characterBank[0] = data; break;
	case 0xa001: V7->characterBank[1] = data; break;
	case 0xb000: V7->characterBank[2] = data; break;
	case 0xb001: V7->characterBank[3] = data; break;
	case 0xc000: V7->characterBank[4] = data; break;
	case 0xc001: V7->characterBank[5] = data; break;
	case 0xd000: V7->characterBank[6] = data; break;
	case 0xd001: V7->characterBank[7] = data; break;
	case 0xe000:
		if (V7->disableFM && !(data >> 6 & 1)) ym_power(&V7->ym2413, true);
		V7->mirror = data & 3;
		V7->disableFM = data >> 6 & 1;
		V7->ramEnable = data >> 7 & 1;
		break;
	case 0xe001: V7->irq.latch = data; break;
	case 0xf000: vrc_irq_control(&V7->irq, data); break;
	case 0xf001: vrc_irq_acknowledge(&V7->irq); break;
	}
}

static uint8_t vrc7_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(vrc_ciram(V7->mirror, address));
	return cart_chr_read(vrc_chr(V7->characterBank, address), data);
}

static void vrc7_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) { ciram_write(vrc_ciram(V7->mirror, address), data); return; }
	cart_chr_write(vrc_chr(V7->characterBank, address), data);
}

static void vrc7_power(void)
{
	ym_power(&V7->ym2413, true);
	V7->disableFM = 1;
	V7->ramEnable = 1;
}

static const NesBoardType vrc7 = {
	"VRC7", vrc7_power, vrc7_main, vrc7_read_prg, vrc7_write_prg, vrc7_read_chr, vrc7_write_chr, NULL, NULL,
	vrc7_prg_offset, NULL,
};

// ---- the names ----

bool boards_konami_create(const char *id)
{
	static const struct { const char *id; const NesBoardType *type; int revision; } names[] = {
		{ "KONAMI-VRC-1", &vrc1, 0 },
		{ "KONAMI-VRC-2", &vrc2, VRC2 }, { "KONAMI-VRC-2A", &vrc2, VRC2A },
		{ "KONAMI-VRC-3", &vrc3, 0 },
		{ "KONAMI-VRC-4", &vrc4, 0 },
		{ "KONAMI-VRC-5", &vrc5, 0 },
		{ "KONAMI-VRC-6", &vrc6, 0 },
		{ "KONAMI-VRC-7", &vrc7, 0 },
	};
	for (size_t i = 0; i < sizeof names / sizeof names[0]; i++)
		if (!strcmp(names[i].id, id))
		{
			C.type = names[i].type;
			C.board = BOARD_OTHER;
			C.revision = names[i].revision;
			return true;
		}
	return false;
}
