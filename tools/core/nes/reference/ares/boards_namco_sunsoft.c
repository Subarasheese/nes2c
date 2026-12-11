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
 * Namco's and Sunsoft's boards, and Tengen's RAMBO-1. Ported from ares/fc/cartridge/board/namco-118.cpp (NAMCO-118,
 * NAMCO-3425, NAMCO-3433, NAMCO-3446, NAMCO-3453), namco-163.cpp (NAMCO-163, with its wavetable sound),
 * namco-340.cpp (NAMCO-175, NAMCO-340), sunsoft-1.cpp, sunsoft-2.cpp, sunsoft-3.cpp, sunsoft-4.cpp,
 * sunsoft-5b.cpp (SUNSOFT-5B: FME-7 and the 5B's sound) with ares/component/audio/ym2149/ym2149.cpp and
 * ym2149.hpp (the 5B's sound chip, as static code here), and tengen-80003x.cpp (TENGEN-800032, TENGEN-800037).
 *
 * What differs from ares:
 * - The expansion sound is not a stream of its own: nes.cart.audio holds ares's stream value times 32768 (the
 *   N163's truncated toward zero; the 5B's is already a whole number, sclamp<16>), updated where ares frames its
 *   stream (every 15 CPU cycles for the N163, every 16 for the 5B) and held in between.
 * - Namco 118's "character.ram" (its extra nametable RAM) is the cartridge's CHR-RAM (nes.cart.chrRam).
 * - Reads of memories a board does not have give the open bus (board.h's helpers), where ares's unallocated
 *   Memory::Readable would read nothing defined.
 */
#include <math.h>

#include "board.h"

// ---- NAMCO-118 (namco-118.cpp) ----

enum { N118, N3425, N3433, N3446, N3453 };

typedef struct
{
	uint8_t mirror;                 // 1 bit
	uint8_t bankSelect;             // 3 bits
	uint8_t programBank[2];         // 4 bits
	uint8_t characterBank[6];       // 6 bits
	uint8_t nametableBank;          // 1 bit
} Namco118;
BOARD_STATE_CHECK(Namco118);
#define N1 BOARD_STATE(Namco118)

static void namco118_power(void) { N1->mirror = C.vertical; }

static int32_t namco118_prg_offset(uint16_t address)
{
	uint32_t bank;
	switch (address >> 13 & 3)
	{
	case 0: bank = N1->programBank[0]; break;
	case 1: bank = N1->programBank[1]; break;
	case 2: bank = 0x0e; break;
	default: bank = 0x0f; break;
	}
	return (int32_t)(bank << 13 | (address & 0x1fff));
}

static uint8_t namco118_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return data;
	return cart_prg_rom((uint32_t)namco118_prg_offset(address));
}

static void namco118_write_prg(uint16_t address, uint8_t data)
{
	if (address >= 0x8000) N1->nametableBank = data >> 6 & 1;
	switch (address & 0xe001)
	{
	case 0x8000:
		N1->bankSelect = data & 7;
		break;
	case 0x8001:
		switch (N1->bankSelect)
		{
		case 0: N1->characterBank[0] = (data >> 1) & 0x3f; break;
		case 1: N1->characterBank[1] = (data >> 1) & 0x3f; break;
		case 2: N1->characterBank[2] = data & 0x3f; break;
		case 3: N1->characterBank[3] = data & 0x3f; break;
		case 4: N1->characterBank[4] = data & 0x3f; break;
		case 5: N1->characterBank[5] = data & 0x3f; break;
		case 6: N1->programBank[0] = data & 0x0f; break;
		case 7: N1->programBank[1] = data & 0x0f; break;
		}
		break;
	}
}

static uint32_t namco118_address_chr(uint32_t address)
{
	uint32_t chrAddress = 0;
	const uint8_t *cb = N1->characterBank;
	if (C.revision == N3446)
	{
		if (address <= 0x07ff) chrAddress = (uint32_t)cb[2] << 11 | (address & 0x7ff);
		else if (address <= 0x0fff) chrAddress = (uint32_t)cb[3] << 11 | (address & 0x7ff);
		else if (address <= 0x17ff) chrAddress = (uint32_t)cb[4] << 11 | (address & 0x7ff);
		else if (address <= 0xffff) chrAddress = (uint32_t)cb[5] << 11 | (address & 0x7ff);
	}
	else
	{
		if (address <= 0x07ff) chrAddress = (uint32_t)cb[0] << 11 | (address & 0x7ff);
		else if (address <= 0x0fff) chrAddress = (uint32_t)cb[1] << 11 | (address & 0x7ff);
		else if (address <= 0x13ff) chrAddress = (uint32_t)cb[2] << 10 | (address & 0x3ff);
		else if (address <= 0x17ff) chrAddress = (uint32_t)cb[3] << 10 | (address & 0x3ff);
		else if (address <= 0x1bff) chrAddress = (uint32_t)cb[4] << 10 | (address & 0x3ff);
		else if (address <= 0x1fff) chrAddress = (uint32_t)cb[5] << 10 | (address & 0x3ff);
		chrAddress |= (address & 0x1000) << 4;
	}
	return chrAddress;
}

static uint32_t namco118_address_ciram(uint32_t address)
{
	if (C.revision == N3425)
	{
		const uint8_t bank = N1->characterBank[address >> 11 & 1];
		return (uint32_t)(bank >> 4 & 1) << 10 | (address & 0x3ff);
	}
	if (C.revision == N3453)
		return (uint32_t)N1->nametableBank << 10 | (address & 0x3ff);
	return (address >> !N1->mirror & 0x0400) | (address & 0x3ff);
}

static uint8_t namco118_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000)
	{
		if (!cart_has_chr_ram()) return ciram_read(namco118_address_ciram(address));
		if (address & 0x0800) return cart_chr_ram_read(address & 0x7ff, data);
		return ciram_read(address & 0x7ff);
	}
	return cart_chr_rom_read(namco118_address_chr(address), data);
}

static void namco118_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000)
	{
		if (!cart_has_chr_ram()) { ciram_write(namco118_address_ciram(address), data); return; }
		if (address & 0x0800) { cart_chr_ram_write(address & 0x7ff, data); return; }
		ciram_write(address & 0x7ff, data);
	}
}

static const NesBoardType namco118 = {
	"Namco 118", namco118_power, NULL, namco118_read_prg, namco118_write_prg, namco118_read_chr,
	namco118_write_chr, NULL, NULL, namco118_prg_offset, NULL,
};

// ---- NAMCO-163 (namco-163.cpp) ----

typedef struct
{
	uint8_t ramEnable[4];           // 1 bit each
	uint8_t ciramEnable[2];         // 1 bit each
	uint8_t programBank[3];         // 6 bits
	uint8_t characterBank[12];
	int16_t soundOutput[8];
	uint8_t soundAddress;           // 7 bits
	uint8_t soundIncrement, soundEnable;
	uint8_t soundChannel;           // 3 bits
	uint8_t soundDivider;           // 4 bits
	uint16_t irqCounter;            // 15 bits
	uint8_t irqEnable, irqLine;
	uint8_t soundRAM[128];
} Namco163;
BOARD_STATE_CHECK(Namco163);
#define N163 BOARD_STATE(Namco163)

// (ares: soundRAM.allocate(128), filled with $FF)
static void namco163_power(void) { memset(N163->soundRAM, 0xff, sizeof N163->soundRAM); }

static double namco163_clock_sound(void)
{
	if (!N163->soundEnable) return 0;

	uint8_t *ram = N163->soundRAM;
	const uint32_t address = (0x40 | (uint32_t)(7 - N163->soundChannel) << 3) & 0x7f;
	uint32_t phase = ((uint32_t)ram[address + 5] << 16 | (uint32_t)ram[address + 3] << 8 | ram[address + 1])
		& 0xffffff;
	const uint32_t freq = ((uint32_t)ram[address + 4] << 16 | (uint32_t)ram[address + 2] << 8 | ram[address + 0])
		& 0x3ffff;
	const uint8_t length = (uint8_t)(256 - (ram[address + 4] & 0xfc));
	uint8_t offset = ram[address + 6];
	const uint8_t volume = ram[address + 7] & 0x0f;

	phase = length ? ((phase + freq) % ((uint32_t)length << 16)) & 0xffffff : 0;
	offset = (uint8_t)((phase >> 16) + offset);
	const uint8_t sample = (ram[offset >> 1] >> ((offset & 1) ? 4 : 0)) & 0x0f;

	N163->soundOutput[N163->soundChannel] = (int16_t)((sample - 8) * volume);
	ram[address + 1] = (uint8_t)(phase >> 0);
	ram[address + 3] = (uint8_t)(phase >> 8);
	ram[address + 5] = (uint8_t)(phase >> 16);

	const uint32_t channels = ((ram[0x7f] >> 4 & 7) + 1) & 0x0f;
	N163->soundChannel = (N163->soundChannel + 1) & 7;
	if (N163->soundChannel == channels) N163->soundChannel = 0;

	double output = 0;
	for (uint32_t i = 0; i < channels; i++) output += N163->soundOutput[i];
	return output / channels;
}

static void namco163_main(void)
{
	nes_irq_line(N163->irqLine);
	if (N163->irqEnable)
	{
		if (N163->irqCounter != 0x7fff && (N163->irqCounter = (N163->irqCounter + 1) & 0x7fff) == 0x7fff)
			N163->irqLine = 1;
	}

	if (++N163->soundDivider == 15)
	{
		N163->soundDivider = 0;
		const double output = namco163_clock_sound();
		C.audio = (int32_t)(output / 255.0 * 0.5 * 32768.0);
	}
}

static int32_t namco163_prg_offset(uint16_t address)
{
	uint32_t bank;
	switch (address >> 13 & 3)
	{
	case 0: bank = N163->programBank[0]; break;
	case 1: bank = N163->programBank[1]; break;
	case 2: bank = N163->programBank[2]; break;
	default: bank = 0x3f; break;
	}
	return (int32_t)(bank << 13 | (address & 0x1fff));
}

static uint8_t namco163_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x4800) return data;
	if (address < 0x5000)
	{
		data = N163->soundRAM[N163->soundAddress];
		if (N163->soundIncrement) N163->soundAddress = (N163->soundAddress + 1) & 0x7f;
		return data;
	}

	if (address < 0x6000)
	{
		if (address < 0x5800) return (uint8_t)(N163->irqCounter & 0xff);
		return (uint8_t)((N163->irqCounter >> 8 & 0x7f) | N163->irqEnable << 7);
	}

	if (address < 0x8000)
	{
		if (!cart_has_prg_ram()) return data;
		return cart_prg_ram_read(address & 0x1fff, data);
	}

	return cart_prg_rom((uint32_t)namco163_prg_offset(address));
}

static void namco163_write_prg(uint16_t address, uint8_t data)
{
	if (address >= 0x6000 && address < 0x8000)
	{
		if (!cart_has_prg_ram()) return;
		if (!N163->ramEnable[address >> 11 & 3]) return;
		cart_prg_ram_write(address & 0x1fff, data);
		return;
	}

	switch (address & 0xf800)
	{
	case 0x4800:
		N163->soundRAM[N163->soundAddress] = data;
		if (N163->soundIncrement) N163->soundAddress = (N163->soundAddress + 1) & 0x7f;
		break;
	case 0x5000:
		N163->irqCounter = (uint16_t)((N163->irqCounter & 0x7f00) | data);
		N163->irqLine = 0;
		break;
	case 0x5800:
		N163->irqCounter = (uint16_t)((N163->irqCounter & 0x00ff) | (data & 0x7f) << 8);
		N163->irqEnable = data >> 7 & 1;
		N163->irqLine = 0;
		break;
	case 0x8000: N163->characterBank[0] = data; break;
	case 0x8800: N163->characterBank[1] = data; break;
	case 0x9000: N163->characterBank[2] = data; break;
	case 0x9800: N163->characterBank[3] = data; break;
	case 0xa000: N163->characterBank[4] = data; break;
	case 0xa800: N163->characterBank[5] = data; break;
	case 0xb000: N163->characterBank[6] = data; break;
	case 0xb800: N163->characterBank[7] = data; break;
	case 0xc000: N163->characterBank[8] = data; break;
	case 0xc800: N163->characterBank[9] = data; break;
	case 0xd000: N163->characterBank[10] = data; break;
	case 0xd800: N163->characterBank[11] = data; break;
	case 0xe000:
		N163->programBank[0] = data & 0x3f;
		N163->soundEnable = !(data >> 6 & 1);
		break;
	case 0xe800:
		N163->programBank[1] = data & 0x3f;
		N163->ciramEnable[0] = !(data >> 6 & 1);
		N163->ciramEnable[1] = !(data >> 7 & 1);
		break;
	case 0xf000:
		N163->programBank[2] = data & 0x3f;
		break;
	case 0xf800:
		N163->ramEnable[0] = (data >> 4) == 4 && !(data & 1);
		N163->ramEnable[1] = (data >> 4) == 4 && !(data & 2);
		N163->ramEnable[2] = (data >> 4) == 4 && !(data & 4);
		N163->ramEnable[3] = (data >> 4) == 4 && !(data & 8);
		N163->soundAddress = data & 0x7f;
		N163->soundIncrement = data >> 7 & 1;
		break;
	}
}

static uint8_t namco163_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) address &= ~0x1000;
	const bool ciramSelect = (address & 0x2000) || N163->ciramEnable[address >> 12 & 1];
	const uint8_t bank = N163->characterBank[address >> 10];
	if (bank >= 0xe0 && ciramSelect)
		return ciram_read((uint32_t)(bank & 1) << 10 | (address & 0x3ff));
	return cart_chr_rom_read((uint32_t)bank << 10 | (address & 0x3ff), data);
}

static void namco163_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) address &= ~0x1000;
	const bool ciramSelect = (address & 0x2000) || N163->ciramEnable[address >> 12 & 1];
	const uint8_t bank = N163->characterBank[address >> 10];
	if (bank >= 0xe0 && ciramSelect)
		ciram_write((uint32_t)(bank & 1) << 10 | (address & 0x3ff), data);
}

// the sound RAM's port and the IRQ counter ($4800-$5FFF) are read and written; the banks and the sound enable
static bool namco163_is_register(uint16_t address, bool write)
{
	return (address >= 0x4800 && address < 0x6000) || (write && address >= 0x8000);
}

static const NesBoardType namco163 = {
	"Namco 163", namco163_power, namco163_main, namco163_read_prg, namco163_write_prg, namco163_read_chr,
	namco163_write_chr, NULL, NULL, namco163_prg_offset, namco163_is_register,
};

// ---- NAMCO-175, NAMCO-340 (namco-340.cpp) ----

enum { N175, N340 };

typedef struct
{
	uint8_t mirror;                 // 2 bits
	uint8_t staticMirror;           // 1 bit
	uint8_t ramEnable;              // 1 bit
	uint8_t programBank[3];         // 6 bits
	uint8_t characterBank[8];
} Namco340;
BOARD_STATE_CHECK(Namco340);
#define N340S BOARD_STATE(Namco340)

static void namco340_power(void) { N340S->staticMirror = C.vertical; }

static int32_t namco340_prg_offset(uint16_t address)
{
	uint32_t bank;
	switch (address >> 13 & 3)
	{
	case 0: bank = N340S->programBank[0]; break;
	case 1: bank = N340S->programBank[1]; break;
	case 2: bank = N340S->programBank[2]; break;
	default: bank = 0x3f; break;
	}
	return (int32_t)(bank << 13 | (address & 0x1fff));
}

static uint8_t namco340_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return data;
	if (address < 0x8000)
	{
		if (!N340S->ramEnable || !cart_has_prg_ram()) return data;
		return cart_prg_ram_read(address & 0x1fff, data);
	}
	return cart_prg_rom((uint32_t)namco340_prg_offset(address));
}

static void namco340_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return;
	if (address < 0x8000)
	{
		if (!N340S->ramEnable || !cart_has_prg_ram()) return;
		cart_prg_ram_write(address & 0x1fff, data);
		return;
	}

	switch (address & 0xf800)
	{
	case 0x8000: N340S->characterBank[0] = data; break;
	case 0x8800: N340S->characterBank[1] = data; break;
	case 0x9000: N340S->characterBank[2] = data; break;
	case 0x9800: N340S->characterBank[3] = data; break;
	case 0xa000: N340S->characterBank[4] = data; break;
	case 0xa800: N340S->characterBank[5] = data; break;
	case 0xb000: N340S->characterBank[6] = data; break;
	case 0xb800: N340S->characterBank[7] = data; break;
	case 0xc000: N340S->ramEnable = data & 1; break;
	case 0xe000: N340S->programBank[0] = data & 0x3f; N340S->mirror = data >> 6 & 3; break;
	case 0xe800: N340S->programBank[1] = data & 0x3f; break;
	case 0xf000: N340S->programBank[2] = data & 0x3f; break;
	}
}

static uint32_t namco340_address_ciram(uint32_t address)
{
	if (C.revision == N175)
		return (address >> !N340S->staticMirror & 0x0400) | (address & 0x3ff);

	switch (N340S->mirror)
	{
	case 0: return 0x0000 | (address & 0x3ff);
	case 1: return (address >> 0 & 0x0400) | (address & 0x3ff);
	case 2: return 0x0400 | (address & 0x3ff);
	default: return (address >> 1 & 0x0400) | (address & 0x3ff);
	}
}

static uint8_t namco340_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(namco340_address_ciram(address));
	const uint8_t bank = N340S->characterBank[address >> 10 & 7];
	return cart_chr_rom_read((uint32_t)bank << 10 | (address & 0x3ff), data);
}

static void namco340_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) ciram_write(namco340_address_ciram(address), data);
}

static const NesBoardType namco340 = {
	"Namco 340", namco340_power, NULL, namco340_read_prg, namco340_write_prg, namco340_read_chr,
	namco340_write_chr, NULL, NULL, namco340_prg_offset, NULL,
};

// ---- SUNSOFT-1 (sunsoft-1.cpp) ----

typedef struct
{
	uint8_t characterBank[2];       // 3 bits
	uint8_t mirror;                 // 1 bit
} Sunsoft1;
BOARD_STATE_CHECK(Sunsoft1);
#define S1 BOARD_STATE(Sunsoft1)

static void sunsoft1_power(void)
{
	S1->mirror = C.vertical;
	S1->characterBank[0] = 0;
	S1->characterBank[1] = 4;
}

static int32_t sunsoft1_prg_offset(uint16_t address) { return address; }

static uint8_t sunsoft1_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return data;
	return cart_prg_rom((uint32_t)sunsoft1_prg_offset(address));
}

static void sunsoft1_write_prg(uint16_t address, uint8_t data)
{
	if (address >= 0x6000 && address <= 0x7fff)
	{
		S1->characterBank[0] = data & 7;
		S1->characterBank[1] = ((data >> 4 & 3) | 4) & 7;
	}
}

static uint8_t sunsoft1_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000)
		return ciram_read((address >> !S1->mirror & 0x0400) | (address & 0x03ff));
	const uint32_t bank = S1->characterBank[(address & 0x1000) ? 1 : 0];
	if (cart_has_chr_rom()) return cart_chr_rom_read(bank << 12 | (address & 0xfff), data);
	if (cart_has_chr_ram()) return cart_chr_ram_read(bank << 12 | (address & 0xfff), data);
	return data;
}

static void sunsoft1_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000)
	{
		ciram_write((address >> !S1->mirror & 0x0400) | (address & 0x03ff), data);
		return;
	}
	const uint32_t bank = S1->characterBank[(address & 0x1000) ? 1 : 0];
	cart_chr_ram_write(bank << 12 | (address & 0xfff), data);
}

// the CHR banks are at $6000-$7FFF
static bool sunsoft1_is_register(uint16_t address, bool write)
{
	return write && address >= 0x6000 && address <= 0x7fff;
}

static const NesBoardType sunsoft1 = {
	"Sunsoft-1", sunsoft1_power, NULL, sunsoft1_read_prg, sunsoft1_write_prg, sunsoft1_read_chr,
	sunsoft1_write_chr, NULL, NULL, sunsoft1_prg_offset, sunsoft1_is_register,
};

// ---- SUNSOFT-2 (sunsoft-2.cpp) ----

typedef struct
{
	uint8_t programBank;            // 3 bits
	uint8_t characterBank;          // 4 bits
	uint8_t mirror;                 // 1 bit
	uint8_t staticMirror;           // 1 bit
} Sunsoft2;
BOARD_STATE_CHECK(Sunsoft2);
#define S2 BOARD_STATE(Sunsoft2)

static void sunsoft2_power(void) { S2->staticMirror = C.vertical; }

static int32_t sunsoft2_prg_offset(uint16_t address)
{
	const uint32_t bank = (address & 0x4000) ? 7 : S2->programBank;
	return (int32_t)(bank << 14 | (address & 0x3fff));
}

static uint8_t sunsoft2_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return data;
	return cart_prg_rom((uint32_t)sunsoft2_prg_offset(address));
}

static void sunsoft2_write_prg(uint16_t address, uint8_t data)
{
	if (address & 0x8000)
	{
		S2->characterBank = (uint8_t)((S2->characterBank & 8) | (data & 7));
		S2->mirror = data >> 3 & 1;
		S2->programBank = data >> 4 & 7;
		S2->characterBank = (uint8_t)((S2->characterBank & 7) | (data >> 7 & 1) << 3);
	}
}

static uint32_t sunsoft2_address_ciram(uint32_t address)
{
	if (cart_has_chr_rom()) return (uint32_t)S2->mirror << 10 | (address & 0x3ff);
	if (cart_has_chr_ram()) return (address >> !S2->staticMirror & 0x0400) | (address & 0x03ff);
	return 0;
}

static uint8_t sunsoft2_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(sunsoft2_address_ciram(address));
	const uint32_t a = (uint32_t)S2->characterBank << 13 | (address & 0x1fff);
	if (cart_has_chr_rom()) return cart_chr_rom_read(a, data);
	if (cart_has_chr_ram()) return cart_chr_ram_read(a, data);
	return data;
}

static void sunsoft2_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) { ciram_write(sunsoft2_address_ciram(address), data); return; }
	cart_chr_ram_write((uint32_t)S2->characterBank << 13 | (address & 0x1fff), data);
}

static const NesBoardType sunsoft2 = {
	"Sunsoft-2", sunsoft2_power, NULL, sunsoft2_read_prg, sunsoft2_write_prg, sunsoft2_read_chr,
	sunsoft2_write_chr, NULL, NULL, sunsoft2_prg_offset, NULL,
};

// ---- SUNSOFT-3 (sunsoft-3.cpp) ----

typedef struct
{
	uint8_t programBank;            // 5 bits
	uint8_t characterBank[4];       // 6 bits
	uint8_t mirror;                 // 2 bits
	uint8_t irqEnable, irqToggle;   // 1 bit
	uint16_t irqCounter;
} Sunsoft3;
BOARD_STATE_CHECK(Sunsoft3);
#define S3 BOARD_STATE(Sunsoft3)

static void sunsoft3_main(void)
{
	if (S3->irqEnable && !S3->irqCounter--)
	{
		S3->irqEnable = 0;
		nes_irq_line(1);
	}
}

static int32_t sunsoft3_prg_offset(uint16_t address)
{
	const uint32_t bank = (address & 0x4000) ? 0x0f : (S3->programBank & 0x0f);
	return (int32_t)(bank << 14 | (address & 0x3fff));
}

static uint8_t sunsoft3_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return data;
	if (address < 0x8000)
	{
		if (!cart_has_prg_ram()) return data;
		return cart_prg_ram_read(address, data);
	}
	return cart_prg_rom((uint32_t)sunsoft3_prg_offset(address));
}

static void sunsoft3_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return;
	if (address < 0x8000)
	{
		if (!cart_has_prg_ram()) return;
		cart_prg_ram_write(address, data);
		return;
	}

	if ((address & 0x8800) == 0x8000)
	{
		nes_irq_line(0);
		return;
	}

	switch (address & 0xf800)
	{
	case 0x8800: S3->characterBank[0] = data & 0x3f; break;
	case 0x9800: S3->characterBank[1] = data & 0x3f; break;
	case 0xa800: S3->characterBank[2] = data & 0x3f; break;
	case 0xb800: S3->characterBank[3] = data & 0x3f; break;
	case 0xc800:
		if (S3->irqToggle == 0) S3->irqCounter = (uint16_t)((S3->irqCounter & 0x00ff) | data << 8);
		if (S3->irqToggle == 1) S3->irqCounter = (uint16_t)((S3->irqCounter & 0xff00) | data);
		S3->irqToggle = !S3->irqToggle;
		break;
	case 0xd800: S3->irqEnable = data >> 4 & 1; S3->irqToggle = 0; break;
	case 0xe800: S3->mirror = data & 3; break;
	case 0xf800: S3->programBank = data & 0x1f; break;
	}
}

// mirror: 0 vertical, 1 horizontal, 2 first, 3 second (Sunsoft-3, -4 and the 5B)
static uint32_t sunsoft_ciram(uint8_t mirror, uint32_t address)
{
	switch (mirror)
	{
	case 0: return (address >> 0 & 0x0400) | (address & 0x03ff);
	case 1: return (address >> 1 & 0x0400) | (address & 0x03ff);
	case 2: return 0x0000 | (address & 0x03ff);
	default: return 0x0400 | (address & 0x03ff);
	}
}

static uint32_t sunsoft3_address_chr(uint32_t address)
{
	const uint32_t bank = S3->characterBank[address >> 11 & 3];
	return bank << 11 | (address & 0x7ff);
}

static uint8_t sunsoft3_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(sunsoft_ciram(S3->mirror, address));
	if (cart_has_chr_rom()) return cart_chr_rom_read(sunsoft3_address_chr(address), data);
	if (cart_has_chr_ram()) return cart_chr_ram_read(sunsoft3_address_chr(address), data);
	return data;
}

static void sunsoft3_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) { ciram_write(sunsoft_ciram(S3->mirror, address), data); return; }
	cart_chr_ram_write(sunsoft3_address_chr(address), data);
}

static const NesBoardType sunsoft3 = {
	"Sunsoft-3", NULL, sunsoft3_main, sunsoft3_read_prg, sunsoft3_write_prg, sunsoft3_read_chr,
	sunsoft3_write_chr, NULL, NULL, sunsoft3_prg_offset, NULL,
};

// ---- SUNSOFT-4 (sunsoft-4.cpp) ----

typedef struct
{
	uint32_t optionTimer;
	uint8_t characterBank[4];
	uint8_t nametableBank[2];
	uint8_t programBank;            // 4 bits
	uint8_t optionDisable, ramEnable, nametableEnable;   // 1 bit
	uint8_t mirror;                 // 2 bits
} Sunsoft4;
BOARD_STATE_CHECK(Sunsoft4);
#define S4 BOARD_STATE(Sunsoft4)

static void sunsoft4_main(void)
{
	if (S4->optionTimer) S4->optionTimer--;
}

static bool sunsoft4_option_mapped(uint16_t address)
{
	return address >= 0x8000 && address < 0xc000 && C.option && !S4->optionDisable;
}

static int32_t sunsoft4_prg_offset(uint16_t address)
{
	if (sunsoft4_option_mapped(address)) return -1;
	const uint32_t bank = (address & 0x4000) ? 7 : (S4->programBank & 7);
	return (int32_t)(bank << 14 | (address & 0x3fff));
}

static uint8_t sunsoft4_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return data;
	if (address < 0x8000)
	{
		if (!S4->ramEnable) return data;
		if (!cart_has_prg_ram()) return data;
		return cart_prg_ram_read(address, data);
	}
	if (sunsoft4_option_mapped(address))
	{
		if (!S4->optionTimer) return data;
		return C.option[(address & 0x3fff) & (C.optionSize - 1)];
	}
	return cart_prg_rom((uint32_t)sunsoft4_prg_offset(address));
}

static void sunsoft4_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return;
	if (address < 0x8000)
	{
		if (!S4->ramEnable)
		{
			S4->optionTimer = 1024 * 105;
			return;
		}
		if (!cart_has_prg_ram()) return;
		cart_prg_ram_write(address, data);
		return;
	}

	switch (address & 0xf000)
	{
	case 0x8000: S4->characterBank[0] = data; break;
	case 0x9000: S4->characterBank[1] = data; break;
	case 0xa000: S4->characterBank[2] = data; break;
	case 0xb000: S4->characterBank[3] = data; break;
	case 0xc000: S4->nametableBank[0] = data | 0x80; break;
	case 0xd000: S4->nametableBank[1] = data | 0x80; break;
	case 0xe000: S4->mirror = data & 3; S4->nametableEnable = data >> 4 & 1; break;
	case 0xf000:
		S4->programBank = data & 7;
		S4->optionDisable = data >> 3 & 1;
		S4->ramEnable = data >> 4 & 1;
		break;
	}
}

static uint8_t sunsoft4_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000)
	{
		const uint32_t a = sunsoft_ciram(S4->mirror, address);
		if (S4->nametableEnable)
		{
			const uint32_t bank = S4->nametableBank[a >> 10 & 1];
			return cart_chr_rom_read(bank << 10 | (a & 0x3ff), data);
		}
		return ciram_read(a);
	}
	const uint32_t bank = S4->characterBank[address >> 11 & 3];
	return cart_chr_rom_read(bank << 11 | (address & 0x7ff), data);
}

static void sunsoft4_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000)
	{
		if (S4->nametableEnable) return;
		ciram_write(sunsoft_ciram(S4->mirror, address), data);
	}
}

static void sunsoft4_power(void)
{
	S4->nametableBank[0] = 0x80;
	S4->nametableBank[1] = 0x81;
	S4->optionDisable = 1;
}

// a write to $6000-$7FFF with the RAM disabled starts the option ROM's timer, which the option ROM's reads see
static bool sunsoft4_is_register(uint16_t address, bool write)
{
	if (write) return address >= 0x6000;
	return sunsoft4_option_mapped(address);
}

static const NesBoardType sunsoft4 = {
	"Sunsoft-4", sunsoft4_power, sunsoft4_main, sunsoft4_read_prg, sunsoft4_write_prg, sunsoft4_read_chr,
	sunsoft4_write_chr, NULL, NULL, sunsoft4_prg_offset, sunsoft4_is_register,
};

// ---- YM2149 (ares/component/audio/ym2149: the 5B's sound) ----

typedef struct
{
	uint16_t counter, period;       // 12 bits
	uint8_t unused;                 // 4 bits
	uint8_t output;                 // 1 bit
} Ym2149Tone;

typedef struct
{
	uint8_t counter, period;        // 5 bits
	uint8_t unused;                 // 3 bits
	uint8_t flip;                   // 1 bit
	uint32_t lfsr;                  // 17 bits
	uint8_t output;                 // 1 bit
} Ym2149Noise;

typedef struct
{
	uint16_t counter, period;
	uint8_t holding, attacking, hold, alternate, attack, repeat;   // 1 bit
	uint8_t unused;                 // 4 bits
	uint8_t output;                 // 5 bits
} Ym2149Envelope;

typedef struct
{
	uint8_t tone, noise, envelope;  // 1 bit (0: enable, 0: enable, 0: fixed volume)
	uint8_t volume;                 // 4 bits
	uint8_t unused;                 // 3 bits
} Ym2149Channel;

typedef struct
{
	uint8_t direction;
	uint8_t data;
} Ym2149Port;

typedef struct
{
	Ym2149Tone toneA, toneB, toneC;
	Ym2149Noise noise;
	Ym2149Envelope envelope;
	Ym2149Channel channelA, channelB, channelC;
	Ym2149Port portA, portB;
	uint8_t reg;                    // io.register, 4 bits
} Ym2149;

static void ym2149_tone_clock(Ym2149Tone *t)
{
	t->counter = (t->counter + 1) & 0xfff;
	if (t->counter >= t->period)
	{
		t->counter = 0;
		t->output ^= 1;
	}
}

static void ym2149_noise_clock(Ym2149Noise *n)
{
	n->counter = (n->counter + 1) & 0x1f;
	if (n->counter >= n->period)
	{
		n->counter = 0;
		if ((n->flip ^= 1))
		{
			n->output = !(n->lfsr & 1);
			n->lfsr = (((n->lfsr & 1) ^ (n->lfsr >> 3 & 1)) << 16 | n->lfsr >> 1) & 0x1ffff;
		}
	}
}

static void ym2149_envelope_clock(Ym2149Envelope *e)
{
	if (e->holding) return;
	e->counter = (uint16_t)(e->counter + 2);
	if (e->counter >= e->period)
	{
		e->counter = 0;
		if (!e->attacking)
		{
			if (e->output != 0) { e->output--; return; }
		}
		else
		{
			if (e->output != 31) { e->output++; return; }
		}

		if (!e->repeat)
		{
			e->output = 0;
			e->holding = 1;
		}
		else if (e->hold)
		{
			if (e->alternate) e->output ^= 31;
			e->holding = 1;
		}
		else if (e->alternate)
			e->attacking ^= 1;
		else
			e->output = !e->attacking ? 31 : 0;
	}
}

static void ym2149_clock(Ym2149 *y, uint8_t output[3])
{
	ym2149_tone_clock(&y->toneA);
	ym2149_tone_clock(&y->toneB);
	ym2149_tone_clock(&y->toneC);
	ym2149_noise_clock(&y->noise);
	ym2149_envelope_clock(&y->envelope);

	output[0] = output[1] = output[2] = 0;
	if ((y->toneA.output | y->channelA.tone) & (y->noise.output | y->channelA.noise))
		output[0] = y->channelA.envelope ? y->envelope.output : (uint8_t)((y->channelA.volume << 1 | 1) & 0x1f);
	if ((y->toneB.output | y->channelB.tone) & (y->noise.output | y->channelB.noise))
		output[1] = y->channelB.envelope ? y->envelope.output : (uint8_t)((y->channelB.volume << 1 | 1) & 0x1f);
	if ((y->toneC.output | y->channelC.tone) & (y->noise.output | y->channelC.noise))
		output[2] = y->channelC.envelope ? y->envelope.output : (uint8_t)((y->channelC.volume << 1 | 1) & 0x1f);
}

static void ym2149_write(Ym2149 *y, uint8_t data)
{
	switch (y->reg)
	{
	case 0: y->toneA.period = (uint16_t)((y->toneA.period & 0xf00) | data); break;
	case 1: y->toneA.period = (uint16_t)((y->toneA.period & 0x0ff) | (data & 15) << 8); y->toneA.unused = data >> 4; break;
	case 2: y->toneB.period = (uint16_t)((y->toneB.period & 0xf00) | data); break;
	case 3: y->toneB.period = (uint16_t)((y->toneB.period & 0x0ff) | (data & 15) << 8); y->toneB.unused = data >> 4; break;
	case 4: y->toneC.period = (uint16_t)((y->toneC.period & 0xf00) | data); break;
	case 5: y->toneC.period = (uint16_t)((y->toneC.period & 0x0ff) | (data & 15) << 8); y->toneC.unused = data >> 4; break;
	case 6:
		y->noise.period = data & 0x1f;
		y->noise.unused = data >> 5;
		break;
	case 7:
		y->channelA.tone = data >> 0 & 1;
		y->channelB.tone = data >> 1 & 1;
		y->channelC.tone = data >> 2 & 1;
		y->channelA.noise = data >> 3 & 1;
		y->channelB.noise = data >> 4 & 1;
		y->channelC.noise = data >> 5 & 1;
		y->portA.direction = data >> 6 & 1;
		y->portB.direction = data >> 7 & 1;
		break;
	case 8:
		y->channelA.volume = data & 15;
		y->channelA.envelope = data >> 4 & 1;
		y->channelA.unused = data >> 5;
		break;
	case 9:
		y->channelB.volume = data & 15;
		y->channelB.envelope = data >> 4 & 1;
		y->channelB.unused = data >> 5;
		break;
	case 10:
		y->channelC.volume = data & 15;
		y->channelC.envelope = data >> 4 & 1;
		y->channelC.unused = data >> 5;
		break;
	case 11: y->envelope.period = (uint16_t)((y->envelope.period & 0xff00) | data); break;
	case 12: y->envelope.period = (uint16_t)((y->envelope.period & 0x00ff) | data << 8); break;
	case 13:
		y->envelope.hold = data >> 0 & 1;
		y->envelope.alternate = data >> 1 & 1;
		y->envelope.attack = data >> 2 & 1;
		y->envelope.repeat = data >> 3 & 1;
		y->envelope.unused = data >> 4;
		y->envelope.holding = 0;
		y->envelope.attacking = y->envelope.attack;
		y->envelope.output = !y->envelope.attacking ? 31 : 0;
		break;
	case 14: y->portA.data = data; break;      // (writeIO: nothing on the 5B)
	case 15: y->portB.data = data; break;
	}
}

static void ym2149_select(Ym2149 *y, uint8_t data) { y->reg = data & 15; }

static void ym2149_power(Ym2149 *y)
{
	memset(y, 0, sizeof *y);
	y->noise.lfsr = 1;
}

// ---- SUNSOFT-5B: FME-7 and the 5B (sunsoft-5b.cpp) ----

typedef struct
{
	Ym2149 ym2149;
	uint8_t port;                   // 4 bits
	uint8_t programBank[4];
	uint8_t characterBank[8];
	uint8_t mirror;                 // 2 bits
	uint8_t irqEnable, irqCounterEnable;   // 1 bit
	uint16_t irqCounter;
	uint8_t divider;                // 4 bits
} Sunsoft5B;
BOARD_STATE_CHECK(Sunsoft5B);
#define S5 BOARD_STATE(Sunsoft5B)

static double sunsoft5b_volume[32];     // (ares: unserialized, set at power)

static void sunsoft5b_main(void)
{
	if (S5->irqCounterEnable)
	{
		if (--S5->irqCounter == 0xffff)
			nes_irq_line(S5->irqEnable);
	}

	S5->divider = (S5->divider + 1) & 15;
	if (!S5->divider)
	{
		uint8_t channels[3];
		ym2149_clock(&S5->ym2149, channels);
		double output = 0.0;
		output += sunsoft5b_volume[channels[0]];
		output += sunsoft5b_volume[channels[1]];
		output += sunsoft5b_volume[channels[2]];
		int64_t sample = (int64_t)(output * 1.5 * 32768.0);         // sclamp<16>
		if (sample > 32767) sample = 32767;
		if (sample < -32768) sample = -32768;
		C.audio = (int32_t)sample;
	}
}

// the 8 KB bank at an address of $6000-$FFFF (bit 6: RAM, bit 7: RAM enabled)
static uint8_t sunsoft5b_bank(uint16_t address)
{
	switch (address & 0xe000)
	{
	case 0x6000: return S5->programBank[0];
	case 0x8000: return S5->programBank[1];
	case 0xa000: return S5->programBank[2];
	case 0xc000: return S5->programBank[3];
	case 0xe000: return 0x3f;
	}
	return 0;
}

static int32_t sunsoft5b_prg_offset(uint16_t address)
{
	const uint8_t bank = sunsoft5b_bank(address);
	if (bank & 0x40) return -1;
	return (int32_t)((uint32_t)(bank & 0x3f) << 13 | (address & 0x1fff));
}

static uint8_t sunsoft5b_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return data;
	const uint8_t bank = sunsoft5b_bank(address);
	const bool ramSelect = bank >> 6 & 1;
	const bool ramEnable = bank >> 7 & 1;
	if (ramSelect)
	{
		if (!ramEnable || !cart_has_prg_ram()) return data;
		return cart_prg_ram_read(address & 0x1fff, data);
	}
	return cart_prg_rom((uint32_t)sunsoft5b_prg_offset(address));
}

static void sunsoft5b_write_prg(uint16_t address, uint8_t data)
{
	if ((address & 0xe000) == 0x6000)
		cart_prg_ram_write(address & 0x1fff, data);

	if (address == 0x8000)
		S5->port = data & 15;

	if (address == 0xa000)
	{
		switch (S5->port)
		{
		case 0x0: case 0x1: case 0x2: case 0x3: case 0x4: case 0x5: case 0x6: case 0x7:
			S5->characterBank[S5->port] = data;
			break;
		case 0x8: S5->programBank[0] = data; break;
		case 0x9: S5->programBank[1] = data; break;
		case 0xa: S5->programBank[2] = data; break;
		case 0xb: S5->programBank[3] = data; break;
		case 0xc: S5->mirror = data & 3; break;
		case 0xd:
			S5->irqCounterEnable = data & 1;
			S5->irqEnable = data >> 7 & 1;
			if (S5->irqEnable == 0) nes_irq_line(0);
			break;
		case 0xe: S5->irqCounter = (uint16_t)((S5->irqCounter & 0xff00) | data); break;
		case 0xf: S5->irqCounter = (uint16_t)((S5->irqCounter & 0x00ff) | data << 8); break;
		}
	}

	if (address == 0xc000)
		ym2149_select(&S5->ym2149, data);

	if (address == 0xe000)
		ym2149_write(&S5->ym2149, data);
}

static uint32_t sunsoft5b_address_chr(uint32_t address)
{
	return (uint32_t)S5->characterBank[address >> 10 & 7] << 10 | (address & 0x3ff);
}

static uint8_t sunsoft5b_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(sunsoft_ciram(S5->mirror, address));
	if (cart_has_chr_rom()) return cart_chr_rom_read(sunsoft5b_address_chr(address), data);
	if (cart_has_chr_ram()) return cart_chr_ram_read(sunsoft5b_address_chr(address), data);
	return data;
}

static void sunsoft5b_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) { ciram_write(sunsoft_ciram(S5->mirror, address), data); return; }
	cart_chr_ram_write(sunsoft5b_address_chr(address), data);
}

static void sunsoft5b_power(void)
{
	ym2149_power(&S5->ym2149);
	for (uint32_t level = 0; level < 32; level++)
		sunsoft5b_volume[level] = 1.0 / pow(2, 1.0 / 2 * (31 - level));
}

static const NesBoardType sunsoft5b = {
	"Sunsoft 5B", sunsoft5b_power, sunsoft5b_main, sunsoft5b_read_prg, sunsoft5b_write_prg, sunsoft5b_read_chr,
	sunsoft5b_write_chr, NULL, NULL, sunsoft5b_prg_offset, NULL,
};

// ---- TENGEN-800032, TENGEN-800037: RAMBO-1 (tengen-80003x.cpp) ----

enum { TENGEN_800032, TENGEN_800037 };

typedef struct
{
	uint8_t characterMode, characterInvert, programMode;   // 1 bit
	uint8_t bankSelect;             // 4 bits
	uint8_t programBank[3];         // 5 bits
	uint8_t characterBank[8];
	uint8_t mirror;                 // 1 bit
	uint8_t irqLatch, irqCounter;
	uint8_t irqEnable;              // 1 bit
	uint8_t irqDelay, irqLineDelay;
	uint8_t irqLine, irqCycleMode;  // 1 bit
	uint8_t irqCycleCounter;        // 2 bits
	uint16_t characterAddress;
} Tengen80003x;
BOARD_STATE_CHECK(Tengen80003x);
#define TG BOARD_STATE(Tengen80003x)

static void tengen_irq_test(uint8_t delay)
{
	if (TG->irqCounter == 0)
		TG->irqCounter = (uint8_t)(TG->irqLatch + 1);
	if (--TG->irqCounter == 0)
		if (TG->irqEnable) TG->irqLineDelay = delay;
}

static void tengen_main(void)
{
	if (TG->irqDelay) TG->irqDelay--;
	if (TG->irqLineDelay && --TG->irqLineDelay == 0) TG->irqLine = 1;
	nes_irq_line(TG->irqLine);

	TG->irqCycleCounter = (TG->irqCycleCounter + 1) & 3;
	if (TG->irqCycleCounter == 0)
		if (TG->irqCycleMode) tengen_irq_test(1);
}

static int32_t tengen_prg_offset(uint16_t address)
{
	uint32_t bank;
	switch (address >> 13 & 3)
	{
	case 0: bank = TG->programBank[TG->programMode == 0 ? 0 : 2]; break;
	case 1: bank = TG->programBank[1]; break;
	case 2: bank = TG->programBank[TG->programMode == 0 ? 2 : 0]; break;
	default: bank = 0x1f; break;
	}
	return (int32_t)(bank << 13 | (address & 0x1fff));
}

static uint8_t tengen_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return data;
	return cart_prg_rom((uint32_t)tengen_prg_offset(address));
}

static void tengen_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return;

	switch (address & 0xe001)
	{
	case 0x8000:
		TG->bankSelect = data & 15;
		TG->characterMode = data >> 5 & 1;
		TG->programMode = data >> 6 & 1;
		TG->characterInvert = data >> 7 & 1;
		break;
	case 0x8001:
		switch (TG->bankSelect)
		{
		case 0: TG->characterBank[0] = data; break;
		case 1: TG->characterBank[1] = data; break;
		case 2: TG->characterBank[2] = data; break;
		case 3: TG->characterBank[3] = data; break;
		case 4: TG->characterBank[4] = data; break;
		case 5: TG->characterBank[5] = data; break;
		case 6: TG->programBank[0] = data & 0x1f; break;
		case 7: TG->programBank[1] = data & 0x1f; break;
		case 8: TG->characterBank[6] = data; break;
		case 9: TG->characterBank[7] = data; break;
		case 15: TG->programBank[2] = data & 0x1f; break;
		}
		break;
	case 0xa000:
		TG->mirror = data & 1;
		break;
	case 0xc000:
		TG->irqLatch = data;
		break;
	case 0xc001:
		TG->irqCounter = 0;
		TG->irqCycleCounter = 0;
		TG->irqCycleMode = data & 1;
		break;
	case 0xe000:
		TG->irqEnable = 0;
		TG->irqLine = 0;
		break;
	case 0xe001:
		TG->irqEnable = 1;
		break;
	}
}

static uint32_t tengen_address_chr(uint32_t address)
{
	const uint8_t *cb = TG->characterBank;
	address ^= (uint32_t)TG->characterInvert << 12;
	if (TG->characterMode == 0)
	{
		if (address <= 0x07ff) return (uint32_t)(cb[0] & ~1) << 10 | (address & 0x7ff);
		if (address <= 0x0fff) return (uint32_t)(cb[1] & ~1) << 10 | (address & 0x7ff);
	}
	else
	{
		if (address <= 0x03ff) return (uint32_t)cb[0] << 10 | (address & 0x3ff);
		if (address <= 0x07ff) return (uint32_t)cb[6] << 10 | (address & 0x3ff);
		if (address <= 0x0bff) return (uint32_t)cb[1] << 10 | (address & 0x3ff);
		if (address <= 0x0fff) return (uint32_t)cb[7] << 10 | (address & 0x3ff);
	}
	if (address <= 0x13ff) return (uint32_t)cb[2] << 10 | (address & 0x3ff);
	if (address <= 0x17ff) return (uint32_t)cb[3] << 10 | (address & 0x3ff);
	if (address <= 0x1bff) return (uint32_t)cb[4] << 10 | (address & 0x3ff);
	return (uint32_t)cb[5] << 10 | (address & 0x3ff);
}

static uint32_t tengen_address_ciram(uint32_t address)
{
	if (C.revision == TENGEN_800037)
	{
		const uint8_t *cb = TG->characterBank;
		address = (address & ~0x1000u) | (uint32_t)TG->characterInvert << 12;
		if (TG->characterMode == 0)
		{
			if (address <= 0x27ff) return (uint32_t)(cb[0] >> 7) << 10 | (address & 0x3ff);
			if (address <= 0x2fff) return (uint32_t)(cb[1] >> 7) << 10 | (address & 0x3ff);
		}
		else
		{
			if (address <= 0x23ff) return (uint32_t)(cb[0] >> 7) << 10 | (address & 0x3ff);
			if (address <= 0x27ff) return (uint32_t)(cb[6] >> 7) << 10 | (address & 0x3ff);
			if (address <= 0x2bff) return (uint32_t)(cb[1] >> 7) << 10 | (address & 0x3ff);
			if (address <= 0x2fff) return (uint32_t)(cb[7] >> 7) << 10 | (address & 0x3ff);
		}
		if (address <= 0x33ff) return (uint32_t)(cb[2] >> 7) << 10 | (address & 0x3ff);
		if (address <= 0x37ff) return (uint32_t)(cb[3] >> 7) << 10 | (address & 0x3ff);
		if (address <= 0x3bff) return (uint32_t)(cb[4] >> 7) << 10 | (address & 0x3ff);
		return (uint32_t)(cb[5] >> 7) << 10 | (address & 0x3ff);
	}
	return (address >> TG->mirror & 0x0400) | (address & 0x3ff);
}

static uint8_t tengen_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(tengen_address_ciram(address));
	return cart_chr_rom_read(tengen_address_chr(address), data);
}

static void tengen_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) ciram_write(tengen_address_ciram(address), data);
}

static void tengen_ppu_address_bus(uint16_t address)
{
	if (!(TG->characterAddress & 0x1000) && (address & 0x1000))
	{
		if (TG->irqDelay == 0)
			if (!TG->irqCycleMode) tengen_irq_test(3);
		TG->irqDelay = 6;
	}
	TG->characterAddress = address & 0x3fff;
}

static const NesBoardType tengen80003x = {
	"RAMBO-1", NULL, tengen_main, tengen_read_prg, tengen_write_prg, tengen_read_chr, tengen_write_chr,
	tengen_ppu_address_bus, NULL, tengen_prg_offset, NULL,
};

// ---- the names ----

bool boards_namco_sunsoft_create(const char *id)
{
	static const struct { const char *id; const NesBoardType *type; int revision; } names[] = {
		{ "NAMCO-118", &namco118, N118 }, { "NAMCO-3425", &namco118, N3425 },
		{ "NAMCO-3433", &namco118, N3433 }, { "NAMCO-3446", &namco118, N3446 },
		{ "NAMCO-3453", &namco118, N3453 },
		{ "NAMCO-163", &namco163, 0 },
		{ "NAMCO-175", &namco340, N175 }, { "NAMCO-340", &namco340, N340 },
		{ "SUNSOFT-1", &sunsoft1, 0 }, { "SUNSOFT-2", &sunsoft2, 0 }, { "SUNSOFT-3", &sunsoft3, 0 },
		{ "SUNSOFT-4", &sunsoft4, 0 }, { "SUNSOFT-5B", &sunsoft5b, 0 },
		{ "TENGEN-800032", &tengen80003x, TENGEN_800032 }, { "TENGEN-800037", &tengen80003x, TENGEN_800037 },
	};
	for (size_t i = 0; i < sizeof names / sizeof names[0]; i++)
		if (!strcmp(names[i].id, id))
		{
			C.type = names[i].type;
			C.revision = names[i].revision;
			return true;
		}
	return false;
}
