/*
 * Cartridge boards for nesref, ported to C from ares (commit 99a40a4), ares/fc/cartridge/board/: jaleco-jf05.cpp
 * (JF-05/06/07/08/10), jaleco-jf11.cpp (JF-11/13/14), jaleco-jf16.cpp (JF-16, IREM-IF-12), jaleco-jf17.cpp (JF-17,
 * JF-19), jaleco-jf23.cpp (SS88006: JF-23A/24A/25/27B/29A/37/40), irem-g101.cpp (G101, G101A), irem-h3001.cpp,
 * irem-lrog017.cpp, irem-tam-s1.cpp, taito-tc0190.cpp, taito-tc0690.cpp, taito-x1-005.cpp (X1-005, X1-005A),
 * taito-x1-017.cpp, bandai-74161.cpp (74161, 74161A), bandai-fcg.cpp, bandai-lz93d50.cpp, bandai-datach.cpp,
 * bandai-karaoke.cpp, bandai-oeka.cpp, and the serial EEPROM they use, ares/component/eeprom/m24c/m24c.cpp (the
 * X24C01 and M24C02 only: the two types the Bandai boards load). See board.h for how a board of ares's becomes
 * C, and nes.h for ares's licence.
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
 * - None of these boards has a sound chip ares emulates (the uPD7756 ADPCM of JF-13/JF-17/JF-23 is a "todo" in
 *   ares; the karaoke microphone ADC is not there either): nes.cart.audio stays 0.
 * - Datach: ares does not emulate the barcode reader either (its bit 3 reads 0, the idle signal), so the board is
 *   ported whole; the external X24C01 EEPROM is there when the manifest's EEPROM size has the 0x80 bit
 *   (board.c's encoding of mia's "external" EEPROM: 256 + 0x80).
 * - The EEPROMs' contents live in the board's state, which nesref zeroes at each power-on: they start filled
 *   with $FF (as mia's new save file) at every power-on rather than being loaded from and saved to a file.
 * - A memory the board does not have reads the open bus (ares would read through a null pointer).
 */
#include "board.h"

/* the nametable address in CIRAM: A10 or A11 of the address as CIRAM's A10 (ares's "address >> n & 0x0400") */
static uint32_t ciram_shift(uint32_t address, unsigned shift) { return (address >> shift & 0x0400) | (address & 0x03ff); }

// ---- JALECO-JF-05 (jaleco-jf05.cpp) ----

typedef struct { uint8_t characterBank; } Jf05;      // 2 bits
BOARD_STATE_CHECK(Jf05);
#define JF05 BOARD_STATE(Jf05)

static int32_t jf05_prg_offset(uint16_t address) { return address < 0x8000 ? -1 : (int32_t)address; }

static uint8_t jf05_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return data;
	return cart_prg_rom(address);
}

static void jf05_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000 || address > 0x7fff) return;
	JF05->characterBank = (uint8_t)((data & 1) << 1 | (data >> 1 & 1));
}

static uint8_t jf05_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(ciram_soldered(address, C.vertical));
	return cart_chr_rom_read((uint32_t)JF05->characterBank << 13 | (address & 0x1fff), data);
}

static void soldered_write_ciram(uint16_t address, uint8_t data)
{
	if (address & 0x2000) ciram_write(ciram_soldered(address, C.vertical), data);
}

// the registers at $6000-$7FFF
static bool writes_6000_7fff(uint16_t address, bool write) { return write && address >= 0x6000 && address < 0x8000; }

static const NesBoardType jf05 = {
	"JALECO-JF-05", NULL, NULL, jf05_read_prg, jf05_write_prg, jf05_read_chr, soldered_write_ciram, NULL, NULL,
	jf05_prg_offset, writes_6000_7fff,
};

// ---- JALECO-JF-11 (jaleco-jf11.cpp) ----

enum { JF11, JF13, JF14 };
typedef struct
{
	uint8_t programBank;            // 2 bits
	uint8_t characterBank;          // 4 bits
} Jf11;
BOARD_STATE_CHECK(Jf11);
#define JF11S BOARD_STATE(Jf11)

static int32_t jf11_prg_offset(uint16_t address)
{
	if (address < 0x8000) return -1;
	return (int32_t)((uint32_t)JF11S->programBank << 15 | (address & 0x7fff));
}

static uint8_t jf11_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return data;
	return cart_prg_rom((uint32_t)jf11_prg_offset(address));
}

static void jf11_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000 || address > 0x7fff) return;
	if (C.revision == JF13 && address > 0x6fff) return;
	JF11S->programBank = data >> 4 & 3;
	if (C.revision == JF13)
		JF11S->characterBank = (uint8_t)((data >> 6 & 1) << 2 | (data & 3));
	else
		JF11S->characterBank = data & 0x0f;
}

static uint8_t jf11_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(ciram_soldered(address, C.vertical));
	return cart_chr_rom_read((uint32_t)JF11S->characterBank << 13 | (address & 0x1fff), data);
}

static const NesBoardType jf11 = {
	"JALECO-JF-11", NULL, NULL, jf11_read_prg, jf11_write_prg, jf11_read_chr, soldered_write_ciram, NULL, NULL,
	jf11_prg_offset, writes_6000_7fff,
};

// ---- JALECO-JF-16, IREM-IF-12 (jaleco-jf16.cpp) ----

enum { JF16, IF12 };
typedef struct
{
	uint8_t mirror;                 // 1 bit
	uint8_t programBank;            // 3 bits
	uint8_t characterBank;          // 4 bits
} Jf16;
BOARD_STATE_CHECK(Jf16);
#define JF16S BOARD_STATE(Jf16)

static int32_t jf16_prg_offset(uint16_t address)
{
	if (address < 0x8000) return -1;
	const uint32_t bank = (address >> 14 & 1) ? 7 : JF16S->programBank;
	return (int32_t)(bank << 14 | (address & 0x3fff));
}

static uint8_t jf16_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return data;
	return cart_prg_rom((uint32_t)jf16_prg_offset(address));
}

static void jf16_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return;
	JF16S->programBank = data & 7;
	JF16S->mirror = data >> 3 & 1;
	JF16S->characterBank = data >> 4;
}

static uint32_t jf16_ciram(uint32_t address)
{
	if (C.revision == IF12) return ciram_shift(address, !JF16S->mirror);
	return (uint32_t)JF16S->mirror << 10 | (address & 0x3ff);
}

static uint8_t jf16_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(jf16_ciram(address));
	return cart_chr_rom_read((uint32_t)JF16S->characterBank << 13 | (address & 0x1fff), data);
}

static void jf16_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) ciram_write(jf16_ciram(address), data);
}

static const NesBoardType jf16 = {
	"JALECO-JF-16", NULL, NULL, jf16_read_prg, jf16_write_prg, jf16_read_chr, jf16_write_chr, NULL, NULL,
	jf16_prg_offset, NULL,
};

// ---- JALECO-JF-17, JF-19 (jaleco-jf17.cpp) ----

enum { JF17, JF19 };
typedef struct
{
	uint8_t programSelect, programBank;         // 1 bit, 4 bits
	uint8_t characterSelect, characterBank;     // 1 bit, 4 bits
} Jf17;
BOARD_STATE_CHECK(Jf17);
#define JF17S BOARD_STATE(Jf17)

static int32_t jf17_prg_offset(uint16_t address)
{
	if (address < 0x8000) return -1;
	uint32_t bank;
	if (!(address >> 14 & 1))
		bank = C.revision == JF17 ? JF17S->programBank : 0x0;
	else
		bank = C.revision == JF19 ? JF17S->programBank : 0xf;
	return (int32_t)(bank << 14 | (address & 0x3fff));
}

static uint8_t jf17_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return data;
	return cart_prg_rom((uint32_t)jf17_prg_offset(address));
}

static void jf17_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return;
	if (!JF17S->programSelect && (data & 0x80)) JF17S->programBank = data & 0x0f;
	if (!JF17S->characterSelect && (data & 0x40)) JF17S->characterBank = data & 0x0f;
	JF17S->programSelect = data >> 7 & 1;
	JF17S->characterSelect = data >> 6 & 1;
}

static uint8_t jf17_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(ciram_soldered(address, C.vertical));
	return cart_chr_rom_read((uint32_t)JF17S->characterBank << 13 | (address & 0x1fff), data);
}

static const NesBoardType jf17 = {
	"JALECO-JF-17", NULL, NULL, jf17_read_prg, jf17_write_prg, jf17_read_chr, soldered_write_ciram, NULL, NULL,
	jf17_prg_offset, NULL,
};

// ---- JALECO-JF-23 and the other SS88006 boards (jaleco-jf23.cpp) ----

typedef struct
{
	uint8_t programBank[3];         // 6 bits
	uint8_t characterBank[8];
	uint8_t irqLine, irqEnable;
	uint16_t irqCounter, irqReload;
	uint8_t irqMode;                // 3 bits
	uint8_t mirror;                 // 2 bits
} Jf23;
BOARD_STATE_CHECK(Jf23);
#define JF23 BOARD_STATE(Jf23)

static void jf23_main(void)
{
	if (JF23->irqEnable)
	{
		if (!JF23->irqCounter--)
		{
			JF23->irqLine = 1;
			switch (JF23->irqMode)
			{
			case 0: JF23->irqCounter = JF23->irqReload; break;
			case 1: JF23->irqCounter = JF23->irqReload & 0x0fff; break;
			case 2: JF23->irqCounter = JF23->irqReload & 0x00ff; break;
			case 3: JF23->irqCounter = JF23->irqReload & 0x000f; break;
			}
		}
	}
	nes_irq_line(JF23->irqLine);
}

static int32_t jf23_prg_offset(uint16_t address)
{
	if (address < 0x8000) return -1;
	const uint32_t banks = (uint32_t)(C.prgRomSize >> 13);
	uint32_t bank;
	switch (address & 0xe000)
	{
	case 0x8000: bank = JF23->programBank[0]; break;
	case 0xa000: bank = JF23->programBank[1]; break;
	case 0xc000: bank = JF23->programBank[2]; break;
	default: bank = (banks - 1) & 0x3f; break;
	}
	return (int32_t)(bank << 13 | (address & 0x1fff));
}

static uint8_t jf23_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return data;
	if (address < 0x8000)
	{
		if (!cart_has_prg_ram()) return data;
		return cart_prg_ram_read(address & 0x1fff, data);
	}
	return cart_prg_rom((uint32_t)jf23_prg_offset(address));
}

static void jf23_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return;
	if (address < 0x8000)
	{
		cart_prg_ram_write(address & 0x1fff, data);
		return;
	}
	// a register's low nibble (bits 0-3) or high bits (4-5 of a PRG bank, 4-7 of a CHR bank, a nibble of the reload)
	const uint8_t lo = data & 0x0f;
	switch (address & 0xf003)
	{
	case 0x8000: JF23->programBank[0] = (uint8_t)((JF23->programBank[0] & 0x30) | lo); break;
	case 0x8001: JF23->programBank[0] = (uint8_t)((JF23->programBank[0] & 0x0f) | (data & 3) << 4); break;
	case 0x8002: JF23->programBank[1] = (uint8_t)((JF23->programBank[1] & 0x30) | lo); break;
	case 0x8003: JF23->programBank[1] = (uint8_t)((JF23->programBank[1] & 0x0f) | (data & 3) << 4); break;
	case 0x9000: JF23->programBank[2] = (uint8_t)((JF23->programBank[2] & 0x30) | lo); break;
	case 0x9001: JF23->programBank[2] = (uint8_t)((JF23->programBank[2] & 0x0f) | (data & 3) << 4); break;
	case 0xa000: case 0xa002: case 0xb000: case 0xb002:
	case 0xc000: case 0xc002: case 0xd000: case 0xd002:
	{
		uint8_t *bank = &JF23->characterBank[((address - 0xa000) >> 12) * 2 + (address >> 1 & 1)];
		*bank = (uint8_t)((*bank & 0xf0) | lo);
		break;
	}
	case 0xa001: case 0xa003: case 0xb001: case 0xb003:
	case 0xc001: case 0xc003: case 0xd001: case 0xd003:
	{
		uint8_t *bank = &JF23->characterBank[((address - 0xa000) >> 12) * 2 + (address >> 1 & 1)];
		*bank = (uint8_t)((*bank & 0x0f) | lo << 4);
		break;
	}
	case 0xe000: JF23->irqReload = (uint16_t)((JF23->irqReload & 0xfff0) | lo); break;
	case 0xe001: JF23->irqReload = (uint16_t)((JF23->irqReload & 0xff0f) | lo << 4); break;
	case 0xe002: JF23->irqReload = (uint16_t)((JF23->irqReload & 0xf0ff) | lo << 8); break;
	case 0xe003: JF23->irqReload = (uint16_t)((JF23->irqReload & 0x0fff) | lo << 12); break;
	case 0xf000: JF23->irqCounter = JF23->irqReload; JF23->irqLine = 0; break;
	case 0xf001:
		JF23->irqEnable = data & 1;
		JF23->irqMode = data >> 1 & 7;
		JF23->irqLine = 0;
		break;
	case 0xf002: JF23->mirror = data & 3; break;
	case 0xf003: break;     // uPD7756 ADPCM
	}
}

static uint32_t mirror4_ciram(uint8_t mode, uint32_t address)
{
	switch (mode)
	{
	case 0: return ciram_shift(address, 1);             // horizontal
	case 1: return ciram_shift(address, 0);             // vertical
	case 2: return 0x0000 | (address & 0x03ff);         // one-screen (first)
	default: return 0x0400 | (address & 0x03ff);        // one-screen (second)
	}
}

static uint8_t jf23_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(mirror4_ciram(JF23->mirror, address));
	return cart_chr_rom_read((uint32_t)JF23->characterBank[address >> 10 & 7] << 10 | (address & 0x3ff), data);
}

static void jf23_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) ciram_write(mirror4_ciram(JF23->mirror, address), data);
}

static void jf23_power(void)
{
	for (int n = 0; n < 3; n++) JF23->programBank[n] = (uint8_t)n;
	for (int n = 0; n < 8; n++) JF23->characterBank[n] = (uint8_t)n;
}

static const NesBoardType jf23 = {
	"SS88006", jf23_power, jf23_main, jf23_read_prg, jf23_write_prg, jf23_read_chr, jf23_write_chr, NULL, NULL,
	jf23_prg_offset, NULL,
};

// ---- IREM-G101, G101A (irem-g101.cpp) ----

enum { G101, G101A };
typedef struct
{
	uint8_t programBank[2];         // 5 bits
	uint8_t characterBank[8];
	uint8_t programMode, mirror;    // 1 bit each
} G101s;
BOARD_STATE_CHECK(G101s);
#define G1 BOARD_STATE(G101s)

static int32_t g101_prg_offset(uint16_t address)
{
	if (address < 0x8000) return -1;
	uint32_t bank;
	switch (address >> 13 & 3)
	{
	case 0: bank = G1->programMode == 0 ? G1->programBank[0] : 0x1e; break;
	case 1: bank = G1->programBank[1]; break;
	case 2: bank = G1->programMode == 1 ? G1->programBank[0] : 0x1e; break;
	default: bank = 0x1f; break;
	}
	return (int32_t)(bank << 13 | (address & 0x1fff));
}

static uint8_t g101_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return data;
	if (address < 0x8000 && !cart_has_prg_ram()) return data;
	if (address < 0x8000) return cart_prg_ram_read(address & 0x1fff, data);
	return cart_prg_rom((uint32_t)g101_prg_offset(address));
}

static void g101_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return;
	if (address < 0x8000) { cart_prg_ram_write(address & 0x1fff, data); return; }
	switch (address & 0xf000)
	{
	case 0x8000: G1->programBank[0] = data & 0x1f; break;
	case 0xa000: G1->programBank[1] = data & 0x1f; break;
	case 0xb000: G1->characterBank[address & 7] = data; break;
	case 0x9000:
		if (C.revision == G101)
		{
			G1->mirror = data & 1;
			G1->programMode = data >> 1 & 1;
		}
		break;
	}
}

static uint32_t g101_ciram(uint32_t address)
{
	if (C.revision == G101A) return address & 0x3ff;
	return ciram_shift(address, G1->mirror);
}

static uint8_t g101_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(g101_ciram(address));
	return cart_chr_rom_read((uint32_t)G1->characterBank[address >> 10 & 7] << 10 | (address & 0x3ff), data);
}

static void g101_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) ciram_write(g101_ciram(address), data);
}

static const NesBoardType g101 = {
	"G101", NULL, NULL, g101_read_prg, g101_write_prg, g101_read_chr, g101_write_chr, NULL, NULL, g101_prg_offset,
	NULL,
};

// ---- IREM-H3001 (irem-h3001.cpp) ----

typedef struct
{
	uint8_t programBank[2];         // 6 bits
	uint8_t characterBank[8];
	uint8_t programMode;            // 1 bit
	uint8_t mirror;                 // 2 bits
	uint16_t irqLatch, irqCounter;
	uint8_t irqEnable, irqLine;
} H3001;
BOARD_STATE_CHECK(H3001);
#define H3 BOARD_STATE(H3001)

static void h3001_main(void)
{
	if (H3->irqEnable)
		if (H3->irqCounter && --H3->irqCounter == 0) H3->irqLine = 1;
	nes_irq_line(H3->irqLine);
}

static int32_t h3001_prg_offset(uint16_t address)
{
	if (address < 0x8000) return -1;
	uint32_t bank;
	switch (address >> 13 & 3)
	{
	case 0: bank = H3->programMode == 0 ? H3->programBank[0] : 0x3e; break;
	case 1: bank = H3->programBank[1]; break;
	case 2: bank = H3->programMode == 1 ? H3->programBank[0] : 0x3e; break;
	default: bank = 0x3f; break;
	}
	return (int32_t)(bank << 13 | (address & 0x1fff));
}

static uint8_t h3001_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return data;
	return cart_prg_rom((uint32_t)h3001_prg_offset(address));
}

static void h3001_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return;
	switch (address)
	{
	case 0x8000: H3->programBank[0] = data & 0x3f; break;
	case 0xa000: H3->programBank[1] = data & 0x3f; break;
	case 0xb000: case 0xb001: case 0xb002: case 0xb003:
	case 0xb004: case 0xb005: case 0xb006: case 0xb007:
		H3->characterBank[address & 7] = data;
		break;
	case 0x9000: H3->programMode = data >> 7 & 1; break;
	case 0x9001: H3->mirror = data >> 6 & 3; break;
	case 0x9003:
		H3->irqEnable = data >> 7 & 1;
		H3->irqLine = 0;
		break;
	case 0x9004:
		H3->irqCounter = H3->irqLatch;
		H3->irqLine = 0;
		break;
	case 0x9005: H3->irqLatch = (uint16_t)((H3->irqLatch & 0x00ff) | data << 8); break;
	case 0x9006: H3->irqLatch = (uint16_t)((H3->irqLatch & 0xff00) | data); break;
	}
}

static uint32_t h3001_ciram(uint32_t address)
{
	switch (H3->mirror)
	{
	case 0: return ciram_shift(address, 0);
	case 1: return address & 0x3ff;
	case 2: return ciram_shift(address, 1);
	default: return address & 0x3ff;
	}
}

static uint8_t h3001_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(h3001_ciram(address));
	return cart_chr_rom_read((uint32_t)H3->characterBank[address >> 10 & 7] << 10 | (address & 0x3ff), data);
}

static void h3001_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) ciram_write(h3001_ciram(address), data);
}

static const NesBoardType h3001 = {
	"H3001", NULL, h3001_main, h3001_read_prg, h3001_write_prg, h3001_read_chr, h3001_write_chr, NULL, NULL,
	h3001_prg_offset, NULL,
};

// ---- IREM-LROG017 (irem-lrog017.cpp) ----

typedef struct { uint8_t programBank, characterBank; } Lrog017;      // 4 bits each
BOARD_STATE_CHECK(Lrog017);
#define LR BOARD_STATE(Lrog017)

static int32_t lrog017_prg_offset(uint16_t address)
{
	if (address < 0x8000) return -1;
	return (int32_t)((uint32_t)LR->programBank << 15 | (address & 0x7fff));
}

static uint8_t lrog017_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return data;
	return cart_prg_rom((uint32_t)lrog017_prg_offset(address));
}

static void lrog017_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return;
	LR->programBank = data & 0x0f;
	LR->characterBank = data >> 4;
}

static uint32_t lrog017_chr(uint32_t address)
{
	if (address < 0x1000) return 1 << 11 | (address & 0x7ff);
	if (address < 0x1800) return 2 << 11 | (address & 0x7ff);
	if (address < 0x2000) return 3 << 11 | (address & 0x7ff);
	return 0 << 11 | (address & 0x7ff);                 // $2000-$27FF
}

static uint8_t lrog017_read_chr(uint16_t address, uint8_t data)
{
	if (address < 0x0800) return cart_chr_rom_read((uint32_t)LR->characterBank << 11 | (address & 0x7ff), data);
	if (address < 0x2800) return cart_chr_ram_read(lrog017_chr(address), data);
	if (address < 0x3000) return ciram_read(address & 0x7ff);
	return data;
}

static void lrog017_write_chr(uint16_t address, uint8_t data)
{
	if (address < 0x0800) return;
	if (address < 0x2800) { cart_chr_ram_write(lrog017_chr(address), data); return; }
	if (address < 0x3000) ciram_write(address & 0x7ff, data);
}

static const NesBoardType lrog017 = {
	"IREM-LROG017", NULL, NULL, lrog017_read_prg, lrog017_write_prg, lrog017_read_chr, lrog017_write_chr, NULL,
	NULL, lrog017_prg_offset, NULL,
};

// ---- IREM-TAM-S1 (irem-tam-s1.cpp) ----

typedef struct
{
	uint8_t programBank;            // 6 bits
	uint8_t mirror;                 // 2 bits
} TamS1;
BOARD_STATE_CHECK(TamS1);
#define TAM BOARD_STATE(TamS1)

static int32_t tams1_prg_offset(uint16_t address)
{
	if (address < 0x8000) return -1;
	const uint32_t banks = (uint32_t)(C.prgRomSize >> 14);
	const uint32_t bank = (address & 0xc000) == 0x8000 ? (banks - 1) & 0x3f : TAM->programBank;
	return (int32_t)(bank << 14 | (address & 0x3fff));
}

static uint8_t tams1_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return data;
	return cart_prg_rom((uint32_t)tams1_prg_offset(address));
}

static void tams1_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return;
	TAM->programBank = data & 0x3f;
	TAM->mirror = data >> 6 & 3;
}

static uint32_t tams1_ciram(uint32_t address)
{
	switch (TAM->mirror)
	{
	case 0: return 0x0000 | (address & 0x03ff);         // one-screen (first)
	case 1: return ciram_shift(address, 1);             // horizontal
	case 2: return ciram_shift(address, 0);             // vertical
	default: return 0x0400 | (address & 0x03ff);        // one-screen (second)
	}
}

static uint8_t tams1_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(tams1_ciram(address));
	return cart_chr_read(address, data);
}

static void tams1_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) { ciram_write(tams1_ciram(address), data); return; }
	cart_chr_write(address, data);
}

static const NesBoardType tams1 = {
	"IREM-TAM-S1", NULL, NULL, tams1_read_prg, tams1_write_prg, tams1_read_chr, tams1_write_chr, NULL, NULL,
	tams1_prg_offset, NULL,
};

// ---- TAITO-TC0190 (taito-tc0190.cpp) and TAITO-TC0690 (taito-tc0690.cpp) ----

// the CHR banks of the TC0190, TC0690 and X1 chips: two of 2 KB, four of 1 KB
static uint32_t taito_chr(const uint8_t *characterBank, uint32_t address)
{
	if (address <= 0x07ff) return (uint32_t)characterBank[0] << 11 | (address & 0x7ff);
	if (address <= 0x0fff) return (uint32_t)characterBank[1] << 11 | (address & 0x7ff);
	if (address <= 0x13ff) return (uint32_t)characterBank[2] << 10 | (address & 0x3ff);
	if (address <= 0x17ff) return (uint32_t)characterBank[3] << 10 | (address & 0x3ff);
	if (address <= 0x1bff) return (uint32_t)characterBank[4] << 10 | (address & 0x3ff);
	return (uint32_t)characterBank[5] << 10 | (address & 0x3ff);
}

typedef struct
{
	uint8_t mirror;                 // 1 bit
	uint8_t programBank[2];         // 6 bits
	uint8_t characterBank[6];
} Tc0190;
BOARD_STATE_CHECK(Tc0190);
#define TC1 BOARD_STATE(Tc0190)

static int32_t tc0190_prg_offset(uint16_t address)
{
	if (address < 0x8000) return -1;
	uint32_t bank;
	switch (address >> 13 & 3)
	{
	case 0: bank = TC1->programBank[0]; break;
	case 1: bank = TC1->programBank[1]; break;
	case 2: bank = 0x3e; break;
	default: bank = 0x3f; break;
	}
	return (int32_t)(bank << 13 | (address & 0x1fff));
}

static uint8_t tc0190_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return data;
	return cart_prg_rom((uint32_t)tc0190_prg_offset(address));
}

static void tc0190_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return;
	switch (address & 0xa003)
	{
	case 0x8000:
		TC1->programBank[0] = data & 0x3f;
		TC1->mirror = data >> 6 & 1;
		break;
	case 0x8001: TC1->programBank[1] = data & 0x3f; break;
	case 0x8002: TC1->characterBank[0] = data; break;
	case 0x8003: TC1->characterBank[1] = data; break;
	case 0xa000: TC1->characterBank[2] = data; break;
	case 0xa001: TC1->characterBank[3] = data; break;
	case 0xa002: TC1->characterBank[4] = data; break;
	case 0xa003: TC1->characterBank[5] = data; break;
	}
}

static uint8_t tc0190_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(ciram_shift(address, TC1->mirror));
	return cart_chr_rom_read(taito_chr(TC1->characterBank, address), data);
}

static void tc0190_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) ciram_write(ciram_shift(address, TC1->mirror), data);
}

static const NesBoardType tc0190 = {
	"TC0190", NULL, NULL, tc0190_read_prg, tc0190_write_prg, tc0190_read_chr, tc0190_write_chr, NULL, NULL,
	tc0190_prg_offset, NULL,
};

typedef struct
{
	uint8_t mirror;                 // 1 bit
	uint8_t programBank[2];         // 6 bits
	uint8_t characterBank[6];
	uint8_t irqLatch, irqCounter, irqEnable, irqDelay, irqLineDelay, irqLine;
	uint16_t characterAddress;
} Tc0690;
BOARD_STATE_CHECK(Tc0690);
#define TC6 BOARD_STATE(Tc0690)

static void tc0690_main(void)
{
	if (TC6->irqDelay) TC6->irqDelay--;
	if (TC6->irqLineDelay && --TC6->irqLineDelay == 0) TC6->irqLine = 1;
	nes_irq_line(TC6->irqLine);
}

static void tc0690_irq_test(uint16_t address)
{
	if (!(TC6->characterAddress & 0x1000) && (address & 0x1000))
	{
		if (TC6->irqDelay == 0)
		{
			if (TC6->irqCounter == 0)
				TC6->irqCounter = (uint8_t)(TC6->irqLatch + 1);
			if (--TC6->irqCounter == 0)
				if (TC6->irqEnable) TC6->irqLineDelay = 6;
		}
		TC6->irqDelay = 6;
	}
	TC6->characterAddress = address;
}

static int32_t tc0690_prg_offset(uint16_t address)
{
	if (address < 0x8000) return -1;
	uint32_t bank;
	switch (address >> 13 & 3)
	{
	case 0: bank = TC6->programBank[0]; break;
	case 1: bank = TC6->programBank[1]; break;
	case 2: bank = 0x3e; break;
	default: bank = 0x3f; break;
	}
	return (int32_t)(bank << 13 | (address & 0x1fff));
}

static uint8_t tc0690_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return data;
	return cart_prg_rom((uint32_t)tc0690_prg_offset(address));
}

static void tc0690_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return;
	switch (address & 0xe003)
	{
	case 0x8000: case 0x8001: TC6->programBank[address & 1] = data & 0x3f; break;
	case 0x8002: TC6->characterBank[0] = data; break;
	case 0x8003: TC6->characterBank[1] = data; break;
	case 0xa000: TC6->characterBank[2] = data; break;
	case 0xa001: TC6->characterBank[3] = data; break;
	case 0xa002: TC6->characterBank[4] = data; break;
	case 0xa003: TC6->characterBank[5] = data; break;
	case 0xc000: TC6->irqLatch = (uint8_t)~data; break;
	case 0xc001: TC6->irqCounter = 0; break;
	case 0xc002: TC6->irqEnable = 1; break;
	case 0xc003: TC6->irqEnable = 0; TC6->irqLine = 0; break;
	case 0xe000: TC6->mirror = data >> 6 & 1; break;
	}
}

static uint8_t tc0690_read_chr(uint16_t address, uint8_t data)
{
	tc0690_irq_test(address);
	if (address & 0x2000) return ciram_read(ciram_shift(address, TC6->mirror));
	return cart_chr_rom_read(taito_chr(TC6->characterBank, address), data);
}

static void tc0690_write_chr(uint16_t address, uint8_t data)
{
	tc0690_irq_test(address);
	if (address & 0x2000) ciram_write(ciram_shift(address, TC6->mirror), data);
}

static const NesBoardType tc0690 = {
	"TC0690", NULL, tc0690_main, tc0690_read_prg, tc0690_write_prg, tc0690_read_chr, tc0690_write_chr, NULL, NULL,
	tc0690_prg_offset, NULL,
};

// ---- TAITO-X1-005, X1-005A (taito-x1-005.cpp) ----

enum { X1005, X1005A };
typedef struct
{
	uint8_t mirror, ramEnable;      // 1 bit each
	uint8_t programBank[3];         // 6 bits
	uint8_t characterBank[6];
	uint8_t nametableBank[2];       // 1 bit
} X1005s;
BOARD_STATE_CHECK(X1005s);
#define X5 BOARD_STATE(X1005s)

static int32_t x1005_prg_offset(uint16_t address)
{
	if (address < 0x8000) return -1;
	uint32_t bank;
	switch (address >> 13 & 3)
	{
	case 0: bank = X5->programBank[0]; break;
	case 1: bank = X5->programBank[1]; break;
	case 2: bank = X5->programBank[2]; break;
	default: bank = 0x3f; break;
	}
	return (int32_t)(bank << 13 | (address & 0x1fff));
}

static uint8_t x1005_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x7f00) return data;
	if (address < 0x8000)
	{
		if (!X5->ramEnable) return data;
		return cart_prg_ram_read(address & 0x7f, data);
	}
	return cart_prg_rom((uint32_t)x1005_prg_offset(address));
}

static void x1005_write_prg(uint16_t address, uint8_t data)
{
	if (address >= 0x7f00 && address < 0x8000)
	{
		if (!X5->ramEnable) return;
		cart_prg_ram_write(address & 0x7f, data);
		return;
	}
	switch (address)
	{
	case 0x7ef0: case 0x7ef1:
		X5->characterBank[address & 1] = data >> 1;
		X5->nametableBank[address & 1] = data >> 7 & 1;
		break;
	case 0x7ef2: X5->characterBank[2] = data; break;
	case 0x7ef3: X5->characterBank[3] = data; break;
	case 0x7ef4: X5->characterBank[4] = data; break;
	case 0x7ef5: X5->characterBank[5] = data; break;
	case 0x7ef6: case 0x7ef7: X5->mirror = data & 1; break;
	case 0x7ef8: case 0x7ef9: X5->ramEnable = data == 0xa3; break;
	case 0x7efa: case 0x7efb: X5->programBank[0] = data & 0x3f; break;
	case 0x7efc: case 0x7efd: X5->programBank[1] = data & 0x3f; break;
	case 0x7efe: case 0x7eff: X5->programBank[2] = data & 0x3f; break;
	}
}

static uint32_t x1005_ciram(uint32_t address)
{
	if (C.revision == X1005A) return (uint32_t)X5->nametableBank[address >> 12 & 1] << 10 | (address & 0x3ff);
	return ciram_shift(address, !X5->mirror);
}

static uint8_t x1005_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(x1005_ciram(address));
	return cart_chr_rom_read(taito_chr(X5->characterBank, address), data);
}

static void x1005_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) ciram_write(x1005_ciram(address), data);
}

// the registers ($7EF0-$7EFF) and the RAM behind its enable ($7F00-$7FFF)
static bool x1005_is_register(uint16_t address, bool write)
{
	return address >= 0x7ef0 && address < 0x8000 && (write || address >= 0x7f00);
}

static const NesBoardType x1005 = {
	"X1-005", NULL, NULL, x1005_read_prg, x1005_write_prg, x1005_read_chr, x1005_write_chr, NULL, NULL,
	x1005_prg_offset, x1005_is_register,
};

// ---- TAITO-X1-017 (taito-x1-017.cpp) ----

typedef struct
{
	uint8_t mirror;                 // 1 bit
	uint8_t ramEnable[3];           // 1 bit
	uint8_t programBank[3];         // 6 bits
	uint8_t characterBank[6];
	uint8_t characterMode;          // 1 bit
} X1017;
BOARD_STATE_CHECK(X1017);
#define X7 BOARD_STATE(X1017)

static int32_t x1017_prg_offset(uint16_t address)
{
	if (address < 0x8000) return -1;
	uint32_t bank;
	switch (address >> 13 & 3)
	{
	case 0: bank = X7->programBank[0]; break;
	case 1: bank = X7->programBank[1]; break;
	case 2: bank = X7->programBank[2]; break;
	default: bank = 0x3f; break;
	}
	return (int32_t)(bank << 13 | (address & 0x1fff));
}

static uint8_t x1017_read_prg(uint16_t address, uint8_t data)
{
	if (address >= 0x6000 && address < 0x7400)
	{
		if (!X7->ramEnable[address >> 11 & 3]) return data;
		return cart_prg_ram_read(address & 0x1fff, data);
	}
	if (address < 0x8000) return data;
	return cart_prg_rom((uint32_t)x1017_prg_offset(address));
}

static void x1017_write_prg(uint16_t address, uint8_t data)
{
	if (address >= 0x6000 && address < 0x7400)
	{
		if (!X7->ramEnable[address >> 11 & 3]) return;
		cart_prg_ram_write(address & 0x1fff, data);
		return;
	}
	switch (address)
	{
	case 0x7ef0: X7->characterBank[0] = data >> 1; break;
	case 0x7ef1: X7->characterBank[1] = data >> 1; break;
	case 0x7ef2: X7->characterBank[2] = data; break;
	case 0x7ef3: X7->characterBank[3] = data; break;
	case 0x7ef4: X7->characterBank[4] = data; break;
	case 0x7ef5: X7->characterBank[5] = data; break;
	case 0x7ef6:
		X7->mirror = data & 1;
		X7->characterMode = data >> 1 & 1;
		break;
	case 0x7ef7: X7->ramEnable[0] = data == 0xca; break;
	case 0x7ef8: X7->ramEnable[1] = data == 0x69; break;
	case 0x7ef9: X7->ramEnable[2] = data == 0x84; break;
	case 0x7efa: X7->programBank[0] = data >> 2; break;
	case 0x7efb: X7->programBank[1] = data >> 2; break;
	case 0x7efc: X7->programBank[2] = data >> 2; break;
	}
}

static uint8_t x1017_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(ciram_shift(address, !X7->mirror));
	return cart_chr_rom_read(taito_chr(X7->characterBank, X7->characterMode ? address ^ 0x1000u : address), data);
}

static void x1017_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) ciram_write(ciram_shift(address, !X7->mirror), data);
}

// the RAM behind its enables ($6000-$73FF) and the registers ($7EF0-$7EFC)
static bool x1017_is_register(uint16_t address, bool write)
{
	return (address >= 0x6000 && address < 0x7400) || (write && address >= 0x7ef0 && address <= 0x7efc);
}

static const NesBoardType x1017 = {
	"X1-017", NULL, NULL, x1017_read_prg, x1017_write_prg, x1017_read_chr, x1017_write_chr, NULL, NULL,
	x1017_prg_offset, x1017_is_register,
};

// ---- BANDAI-74161, 74161A (bandai-74161.cpp) ----

enum { B74161, B74161A };
typedef struct
{
	uint8_t programBank;            // 3 bits
	uint8_t characterBank;          // 4 bits
	uint8_t nametableBank;          // 1 bit
} B74161s;
BOARD_STATE_CHECK(B74161s);
#define B74 BOARD_STATE(B74161s)

static int32_t b74161_prg_offset(uint16_t address)
{
	if (address < 0x8000) return -1;
	const uint32_t bank = address < 0xc000 ? B74->programBank : 0x7;
	return (int32_t)(bank << 14 | (address & 0x3fff));
}

static uint8_t b74161_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return data;
	return cart_prg_rom((uint32_t)b74161_prg_offset(address));
}

static void b74161_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return;
	B74->characterBank = data & 0x0f;
	B74->programBank = data >> 4 & 7;
	B74->nametableBank = data >> 7 & 1;
}

static uint32_t b74161_ciram(uint32_t address)
{
	if (C.revision == B74161A) return (uint32_t)B74->nametableBank << 10 | (address & 0x3ff);
	return ciram_soldered(address, C.vertical);
}

static uint8_t b74161_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(b74161_ciram(address));
	return cart_chr_rom_read((uint32_t)B74->characterBank << 13 | (address & 0x1fff), data);
}

static void b74161_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) ciram_write(b74161_ciram(address), data);
}

static const NesBoardType b74161 = {
	"BANDAI-74161", NULL, NULL, b74161_read_prg, b74161_write_prg, b74161_read_chr, b74161_write_chr, NULL, NULL,
	b74161_prg_offset, NULL,
};

// ---- BANDAI-FCG (bandai-fcg.cpp) ----

typedef struct
{
	uint8_t characterBank[8];
	uint8_t programBank;            // 4 bits
	uint8_t mirror;                 // 2 bits
	uint8_t irqEnable;              // 1 bit
	uint16_t irqCounter;
} Fcg;
BOARD_STATE_CHECK(Fcg);
#define FCG BOARD_STATE(Fcg)

static void fcg_main(void)
{
	if (FCG->irqEnable)
	{
		if (--FCG->irqCounter == 0xffff)
		{
			nes_irq_line(1);
			FCG->irqEnable = 0;
		}
	}
}

static int32_t fcg_prg_offset(uint16_t address)
{
	if (address < 0x8000) return -1;
	const uint32_t bank = address < 0xc000 ? FCG->programBank : 0x0f;
	return (int32_t)(bank << 14 | (address & 0x3fff));
}

static uint8_t fcg_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return data;
	return cart_prg_rom((uint32_t)fcg_prg_offset(address));
}

static void fcg_write_prg(uint16_t address, uint8_t data)
{
	switch (address & 0xe00f)
	{
	case 0x6000: case 0x6001: case 0x6002: case 0x6003:
	case 0x6004: case 0x6005: case 0x6006: case 0x6007:
		FCG->characterBank[address & 7] = data;
		break;
	case 0x6008: FCG->programBank = data & 0x0f; break;
	case 0x6009: FCG->mirror = data & 3; break;
	case 0x600a:
		FCG->irqEnable = data & 1;
		nes_irq_line(0);
		break;
	case 0x600b: FCG->irqCounter = (uint16_t)((FCG->irqCounter & 0xff00) | data); break;
	case 0x600c: FCG->irqCounter = (uint16_t)((FCG->irqCounter & 0x00ff) | data << 8); break;
	}
}

// the mirroring of the FCG and LZ93D50: vertical, horizontal, one-screen
static uint32_t bandai_ciram(uint8_t mirror, uint32_t address)
{
	switch (mirror)
	{
	case 0: return ciram_shift(address, 0);
	case 1: return ciram_shift(address, 1);
	case 2: return 0x0000 | (address & 0x3ff);
	default: return 0x0400 | (address & 0x3ff);
	}
}

static uint8_t fcg_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(bandai_ciram(FCG->mirror, address));
	return cart_chr_rom_read((uint32_t)FCG->characterBank[address >> 10 & 7] << 10 | (address & 0x3ff), data);
}

static void fcg_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) ciram_write(bandai_ciram(FCG->mirror, address), data);
}

static const NesBoardType fcg = {
	"BANDAI-FCG", NULL, fcg_main, fcg_read_prg, fcg_write_prg, fcg_read_chr, fcg_write_chr, NULL, NULL,
	fcg_prg_offset, writes_6000_7fff,
};

// ---- the serial EEPROM (ares/component/eeprom/m24c/m24c.cpp): the X24C01 and M24C02 ----

enum { M24C_NONE, M24C_X24C01, M24C_M24C02 };
enum { M24C_STANDBY, M24C_DEVICE, M24C_BANK, M24C_ADDRESS, M24C_READ, M24C_WRITE };
enum { M24C_MEMORY = 0xa, M24C_IDPAGE = 0xb };
enum { M24C_ACKNOWLEDGE = 0 };

typedef struct { uint8_t latch, value; } M24cLine;         // 1 bit each

typedef struct
{
	M24cLine clock, data;           // SCL, SDA
	uint8_t writable;               // !WP
	uint8_t memory[256];
	uint8_t type, mode;
	uint8_t counter, device, bank, address, input, output, response;
	uint8_t page[4];
	uint8_t pending;                // 4 bits
} M24c;

static void line_set(M24cLine *line, bool value)
{
	line->latch = line->value;
	line->value = value;
}
static bool line_hi(const M24cLine *line) { return line->latch && line->value; }
static bool line_fall(const M24cLine *line) { return line->latch && !line->value; }
static bool line_rise(const M24cLine *line) { return !line->latch && line->value; }

static uint32_t m24c_size(const M24c *e) { return e->type == M24C_X24C01 ? 128 : e->type == M24C_M24C02 ? 256 : 0; }

// M24C::load(type): the type, the memory erased ($FF, as mia's new file)
static void m24c_load(M24c *e, uint8_t type)
{
	e->type = type;
	memset(e->memory, 0xff, sizeof e->memory);
	e->pending = 0;
	memset(e->page, 0, sizeof e->page);
}

static void m24c_power(M24c *e)
{
	e->mode = M24C_STANDBY;
	e->clock.latch = e->clock.value = 1;
	e->data.latch = e->data.value = 1;
	e->counter = 0;
	e->device = M24C_MEMORY << 4;
	e->bank = 0;
	e->address = 0;
	e->input = 0;
	e->output = 0;
	e->response = M24C_ACKNOWLEDGE;
	e->writable = 1;
	e->pending = 0;
	memset(e->page, 0, sizeof e->page);
}

static bool m24c_read(const M24c *e)
{
	if (e->mode == M24C_STANDBY) return e->data.value;
	return e->response;
}

// (types up to the M24C16: no ID page)
static bool m24c_select(const M24c *e) { return (e->device >> 4) == M24C_MEMORY ? M24C_ACKNOWLEDGE : !M24C_ACKNOWLEDGE; }

static uint32_t m24c_offset(const M24c *e)
{
	if (e->type == M24C_X24C01) return e->address >> 1;
	return (uint32_t)(e->device >> 1) << 8 | e->address;
}

static bool m24c_load_byte(M24c *e)
{
	if ((e->device >> 4) != M24C_MEMORY) return !M24C_ACKNOWLEDGE;
	e->output = e->memory[m24c_offset(e) & (m24c_size(e) - 1)];
	return M24C_ACKNOWLEDGE;
}

static bool m24c_store(M24c *e)
{
	if ((e->device >> 4) != M24C_MEMORY) return !M24C_ACKNOWLEDGE;
	if (!e->writable) return !M24C_ACKNOWLEDGE;
	if (e->type == M24C_X24C01)
	{
		const uint32_t index = m24c_offset(e) & 3;
		e->page[index] = e->input;
		e->pending |= (uint8_t)(1 << index);
		return M24C_ACKNOWLEDGE;
	}
	e->memory[m24c_offset(e) & (m24c_size(e) - 1)] = e->input;
	return M24C_ACKNOWLEDGE;
}

static void m24c_write(M24c *e)
{
	const uint8_t phase = e->mode;

	if (line_hi(&e->clock))
	{
		if (line_fall(&e->data))
		{
			e->pending = 0;
			e->counter = 0;
			e->mode = e->type == M24C_X24C01 ? M24C_ADDRESS : M24C_DEVICE;
		}
		else if (line_rise(&e->data))
		{
			if (e->type == M24C_X24C01)
			{
				// the buffered page programmed on STOP, at once
				for (uint32_t index = 0; index < 4; index++)
					if (e->pending >> index & 1) e->memory[(m24c_offset(e) & 0x7c) | index] = e->page[index];
				e->pending = 0;
			}
			e->counter = 0;
			e->mode = M24C_STANDBY;
		}
	}

	if (line_fall(&e->clock))
		if (e->counter++ > 8) e->counter = 1;

	if (line_rise(&e->clock))
		switch (phase)
		{
		case M24C_DEVICE:
			if (e->counter <= 8)
				e->device = (uint8_t)(e->device << 1 | e->data.value);
			else if (m24c_select(e) != M24C_ACKNOWLEDGE)
				e->mode = M24C_STANDBY;
			else if (e->device & 1)
			{
				e->mode = M24C_READ;
				e->response = m24c_load_byte(e);
			}
			else
			{
				e->mode = M24C_ADDRESS;         // (types up to the M24C16)
				e->response = M24C_ACKNOWLEDGE;
			}
			break;

		case M24C_BANK:
			if (e->counter <= 8)
				e->bank = (uint8_t)(e->bank << 1 | e->data.value);
			else
			{
				e->mode = M24C_ADDRESS;
				e->response = M24C_ACKNOWLEDGE;
			}
			break;

		case M24C_ADDRESS:
			if (e->counter <= 8)
				e->address = (uint8_t)(e->address << 1 | e->data.value);
			else if (e->type == M24C_X24C01 && (e->address & 1))
			{
				e->mode = M24C_READ;
				e->response = m24c_load_byte(e);
			}
			else
			{
				e->mode = M24C_WRITE;
				e->response = M24C_ACKNOWLEDGE;
			}
			break;

		case M24C_READ:
			if (e->counter <= 8)
				e->response = e->output >> (8 - e->counter) & 1;
			else if (e->data.value == M24C_ACKNOWLEDGE)
			{
				e->address = (uint8_t)(e->address + (e->type == M24C_X24C01 ? 2 : 1));
				if (!e->address) e->bank++;
				e->response = m24c_load_byte(e);
			}
			else
				e->mode = M24C_STANDBY;
			break;

		case M24C_WRITE:
			if (e->counter <= 8)
				e->input = (uint8_t)(e->input << 1 | e->data.value);
			else
			{
				e->response = m24c_store(e);
				if (e->type == M24C_X24C01)       // the address's bits 1-2 counted within the page, R/W kept
					e->address = (uint8_t)((e->address & ~6) | ((e->address + 2) & 6));
				else if (!++e->address)
					e->bank++;
			}
			break;
		}
}

// ---- BANDAI-LZ93D50 (bandai-lz93d50.cpp) and BANDAI-DATACH (bandai-datach.cpp) ----

enum { LZ93D50, DATACH };
typedef struct
{
	M24c eeprom, external;          // (DATACH: 'external', the cartridge's X24C01)
	uint8_t characterBank[8];
	uint8_t programBank;            // 4 bits
	uint8_t programOuterBank;       // 4 bits
	uint8_t mirror;                 // 2 bits
	uint8_t ramEnable, irqEnable;   // 1 bit each
	uint16_t irqCounter, irqLatch;
} Lz93d50;
BOARD_STATE_CHECK(Lz93d50);
#define LZ BOARD_STATE(Lz93d50)

static void lz93d50_power(void)
{
	// ares's load: "save.eeprom" of 128 bytes an X24C01, of 256 an M24C02; Datach's "external.eeprom" (128) an
	// X24C01 (board.c: the manifest's size plus 0x80 for it)
	uint32_t size = C.eepromSize;
	if (C.revision == DATACH && (size & 0x80) && size != 0x80)
	{
		m24c_load(&LZ->external, M24C_X24C01);
		size &= ~0x80u;
	}
	if (size == 128) m24c_load(&LZ->eeprom, M24C_X24C01);
	if (size == 256) m24c_load(&LZ->eeprom, M24C_M24C02);
	m24c_power(&LZ->eeprom);
	if (C.revision == DATACH) m24c_power(&LZ->external);
}

static void lz93d50_main(void)
{
	if (LZ->irqEnable)
	{
		if (--LZ->irqCounter == 0xffff)
		{
			nes_irq_line(1);
			LZ->irqEnable = 0;
		}
	}
}

static int32_t lz93d50_prg_offset(uint16_t address)
{
	if (address < 0x8000) return -1;
	uint32_t bank = address < 0xc000 ? LZ->programBank : 0xf;
	if (cart_has_chr_ram()) bank = (bank & 0x0f) | (LZ->programOuterBank ? 0x10 : 0);
	return (int32_t)(bank << 14 | (address & 0x3fff));
}

static uint8_t lz93d50_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return data;
	if (address < 0x8000)
	{
		if (cart_has_prg_ram() && LZ->ramEnable) return cart_prg_ram_read(address & 0x1fff, data);
		if (LZ->eeprom.type) data = (uint8_t)((data & ~0x10) | m24c_read(&LZ->eeprom) << 4);
		return data;
	}
	return cart_prg_rom((uint32_t)lz93d50_prg_offset(address));
}

static void lz93d50_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return;
	if (address < 0x8000)
	{
		if (cart_has_prg_ram() && LZ->ramEnable)
		{
			cart_prg_ram_write(address & 0x1fff, data);
			return;
		}
	}
	switch (address & 0x800f)
	{
	case 0x8000: case 0x8001: case 0x8002: case 0x8003:
		LZ->characterBank[address & 7] = data;
		LZ->programOuterBank = (uint8_t)((LZ->programOuterBank & ~(1 << (address & 3))) | (data & 1) << (address & 3));
		break;
	case 0x8004: case 0x8005: case 0x8006: case 0x8007:
		LZ->characterBank[address & 7] = data;
		break;
	case 0x8008: LZ->programBank = data & 0x0f; break;
	case 0x8009: LZ->mirror = data & 3; break;
	case 0x800a:
		LZ->irqEnable = data & 1;
		LZ->irqCounter = LZ->irqLatch;
		nes_irq_line(0);
		break;
	case 0x800b: LZ->irqLatch = (uint16_t)((LZ->irqLatch & 0xff00) | data); break;
	case 0x800c: LZ->irqLatch = (uint16_t)((LZ->irqLatch & 0x00ff) | data << 8); break;
	case 0x800d:
		if (LZ->eeprom.type)
		{
			line_set(&LZ->eeprom.clock, data >> 5 & 1);
			line_set(&LZ->eeprom.data, data >> 6 & 1);
			m24c_write(&LZ->eeprom);
		}
		LZ->ramEnable = data >> 5 & 1;
		break;
	}
}

static uint8_t lz93d50_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(bandai_ciram(LZ->mirror, address));
	if (cart_has_chr_ram()) return cart_chr_ram_read(address, data);
	return cart_chr_rom_read((uint32_t)LZ->characterBank[address >> 10 & 7] << 10 | (address & 0x3ff), data);
}

static void lz93d50_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) { ciram_write(bandai_ciram(LZ->mirror, address), data); return; }
	cart_chr_ram_write(address, data);
}

// the registers at $8000-$FFFF and $6000-$7FFF (the EEPROM's data, or the RAM behind its enable)
static bool lz93d50_is_register(uint16_t address, bool write)
{
	return (write && address >= 0x8000) || (address >= 0x6000 && address < 0x8000);
}

static const NesBoardType lz93d50 = {
	"LZ93D50", lz93d50_power, lz93d50_main, lz93d50_read_prg, lz93d50_write_prg, lz93d50_read_chr,
	lz93d50_write_chr, NULL, NULL, lz93d50_prg_offset, lz93d50_is_register,
};

// Datach: the LZ93D50 with the barcode reader's line (idle) and the cartridge's EEPROM on the bus
static uint8_t datach_read_prg(uint16_t address, uint8_t data)
{
	data = lz93d50_read_prg(address, data);
	if (address >= 0x6000 && address < 0x8000)
	{
		data &= (uint8_t)~0x08;                         // the idle barcode signal
		if (LZ->external.type)
			data = (uint8_t)((data & ~0x10) | (((data >> 4 & 1) && m24c_read(&LZ->external)) ? 0x10 : 0));
	}
	return data;
}

static void datach_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return;
	const uint32_t reg = address & 15;
	if (reg <= 7)
	{
		if (reg <= 3 && LZ->external.type)
		{
			line_set(&LZ->external.clock, data >> 3 & 1);
			line_set(&LZ->external.data, LZ->external.data.value);
			m24c_write(&LZ->external);
		}
		return;
	}
	lz93d50_write_prg(address, data);
	if (reg == 13 && LZ->external.type)
	{
		line_set(&LZ->external.clock, LZ->external.clock.value);
		line_set(&LZ->external.data, data >> 6 & 1);
		m24c_write(&LZ->external);
	}
}

static const NesBoardType datach = {
	"BANDAI-DATACH", lz93d50_power, lz93d50_main, datach_read_prg, datach_write_prg, lz93d50_read_chr,
	lz93d50_write_chr, NULL, NULL, lz93d50_prg_offset, lz93d50_is_register,
};

// ---- BANDAI-KARAOKE (bandai-karaoke.cpp) ----

typedef struct
{
	uint8_t programBank;            // 4 bits
	uint8_t optionEnable, mirror;   // 1 bit each
} Karaoke;
BOARD_STATE_CHECK(Karaoke);
#define KAR BOARD_STATE(Karaoke)

// (-1 where the option ROM is mapped)
static int32_t karaoke_prg_offset(uint16_t address)
{
	if (address < 0x8000) return -1;
	if (address < 0xc000)
	{
		if (KAR->optionEnable) return -1;
		return (int32_t)((uint32_t)KAR->programBank << 14 | (address & 0x3fff));
	}
	return (int32_t)(0xfu << 14 | (address & 0x3fff));
}

static uint8_t karaoke_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return data;
	if (address < 0x8000) return data | 0x03;            // the A and B buttons (the 1-bit ADC: not in ares)
	if (address < 0xc000 && KAR->optionEnable)
	{
		if (C.option) return C.option[((uint32_t)KAR->programBank << 14 | (address & 0x3fff)) & (C.optionSize - 1)];
		return data;
	}
	return cart_prg_rom((uint32_t)karaoke_prg_offset(address));
}

static void karaoke_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return;
	KAR->programBank = data & 0x0f;
	KAR->optionEnable = !(data >> 4 & 1);
	KAR->mirror = data >> 5 & 1;
}

static uint8_t karaoke_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(ciram_shift(address, KAR->mirror));
	return cart_chr_ram_read(address, data);
}

static void karaoke_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) { ciram_write(ciram_shift(address, KAR->mirror), data); return; }
	cart_chr_ram_write(address, data);
}

static const NesBoardType karaoke = {
	"BANDAI-KARAOKE", NULL, NULL, karaoke_read_prg, karaoke_write_prg, karaoke_read_chr, karaoke_write_chr, NULL,
	NULL, karaoke_prg_offset, NULL,
};

// ---- BANDAI-OEKA (bandai-oeka.cpp) ----

typedef struct
{
	uint8_t programBank;            // 2 bits
	uint8_t characterBank;          // 3 bits
	uint8_t characterLatch;         // 1 bit
	uint32_t characterAddress;
} Oeka;
BOARD_STATE_CHECK(Oeka);
#define OEKA BOARD_STATE(Oeka)

static void oeka_address_test(uint32_t address)
{
	if ((OEKA->characterAddress >> 12) != 2 && (address >> 12) == 2)
		OEKA->characterBank = (uint8_t)((OEKA->characterBank & 4) | (address >> 8 & 3));
	OEKA->characterAddress = address;
}

static int32_t oeka_prg_offset(uint16_t address)
{
	if (address < 0x8000) return -1;
	return (int32_t)((uint32_t)OEKA->programBank << 15 | (address & 0x7fff));
}

static uint8_t oeka_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return data;
	return cart_prg_rom((uint32_t)oeka_prg_offset(address));
}

static void oeka_write_prg(uint16_t address, uint8_t data)
{
	if (address == 0x2006 && (OEKA->characterLatch ^= 1))
		oeka_address_test((uint32_t)data << 8);
	if (address < 0x8000) return;
	OEKA->programBank = data & 3;
	OEKA->characterBank = (uint8_t)((OEKA->characterBank & 3) | (data & 4));
}

static uint32_t oeka_chr(uint32_t address)
{
	const uint32_t bank = address < 0x1000 ? OEKA->characterBank : ((OEKA->characterBank & 4) | 3);
	return bank << 12 | (address & 0xfff);
}

static uint8_t oeka_read_chr(uint16_t address, uint8_t data)
{
	oeka_address_test(address);
	if (address & 0x2000) return ciram_read(ciram_soldered(address, C.vertical));
	return cart_chr_ram_read(oeka_chr(address), data);
}

static void oeka_write_chr(uint16_t address, uint8_t data)
{
	oeka_address_test(address);
	if (address & 0x2000) { ciram_write(ciram_soldered(address, C.vertical), data); return; }
	cart_chr_ram_write(oeka_chr(address), data);
}

// the writes to $8000-$FFFF, and to PPUADDR the board snoops
static bool oeka_is_register(uint16_t address, bool write) { return write && (address >= 0x8000 || address == 0x2006); }

static const NesBoardType oeka = {
	"BANDAI-OEKA", NULL, NULL, oeka_read_prg, oeka_write_prg, oeka_read_chr, oeka_write_chr, NULL, NULL,
	oeka_prg_offset, oeka_is_register,
};

// ---- the names (each class's create) ----

bool boards_others_create(const char *id)
{
	static const struct { const char *id; const NesBoardType *type; int revision; } names[] = {
		{ "JALECO-JF-05", &jf05, 0 }, { "JALECO-JF-06", &jf05, 0 }, { "JALECO-JF-07", &jf05, 0 },
		{ "JALECO-JF-08", &jf05, 0 }, { "JALECO-JF-10", &jf05, 0 },
		{ "JALECO-JF-11", &jf11, JF11 }, { "JALECO-JF-13", &jf11, JF13 }, { "JALECO-JF-14", &jf11, JF14 },
		{ "JALECO-JF-16", &jf16, JF16 }, { "IREM-IF-12", &jf16, IF12 },
		{ "JALECO-JF-17", &jf17, JF17 }, { "JALECO-JF-19", &jf17, JF19 },
		{ "JALECO-JF-23A", &jf23, 0 }, { "JALECO-JF-24A", &jf23, 0 }, { "JALECO-JF-25", &jf23, 0 },
		{ "JALECO-JF-27B", &jf23, 0 }, { "JALECO-JF-29A", &jf23, 0 }, { "JALECO-JF-37", &jf23, 0 },
		{ "JALECO-JF-40", &jf23, 0 },
		{ "IREM-G101", &g101, G101 }, { "IREM-G101A", &g101, G101A },
		{ "IREM-H3001", &h3001, 0 },
		{ "IREM-LROG017", &lrog017, 0 },
		{ "IREM-TAM-S1", &tams1, 0 },
		{ "TAITO-TC0190", &tc0190, 0 },
		{ "TAITO-TC0690", &tc0690, 0 },
		{ "TAITO-X1-005", &x1005, X1005 }, { "TAITO-X1-005A", &x1005, X1005A },
		{ "TAITO-X1-017", &x1017, 0 },
		{ "BANDAI-74161", &b74161, B74161 }, { "BANDAI-74161A", &b74161, B74161A },
		{ "BANDAI-FCG", &fcg, 0 },
		{ "BANDAI-LZ93D50", &lz93d50, LZ93D50 },
		{ "BANDAI-DATACH", &datach, DATACH },
		{ "BANDAI-KARAOKE", &karaoke, 0 },
		{ "BANDAI-OEKA", &oeka, 0 },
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
