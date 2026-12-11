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
 * The homebrew and unlicensed boards. Ported from ares's ares/fc/cartridge/board/: unrom-512.cpp, gtrom.cpp,
 * action53.cpp, inl-nsf.cpp, camerica-bf909x.cpp, ave-nina-001.cpp, ave-nina-06.cpp, magicfloor.cpp,
 * mlt-action52.cpp, unl-bmc.cpp, unl-jy.cpp, unl-sachen-74ls374n.cpp, unl-sachen-sa0037.cpp, unl-sc127.cpp,
 * unl-txc.cpp with ic/txc05-00002-010.hpp and ic/jv001.hpp; and ares/component/flash/sst39sf0x0/ (the flash of
 * UNROM-512 and GTROM). None of these boards has expansion sound.
 *
 * What differs from ares:
 * - The flash (SST39SF0x0) is the PRG-ROM itself (nes.cart.prg): its programming and erasing change the ROM the
 *   CPU reads, as in ares; a power cycle keeps them (the ROM is only reloaded by nes_load). UNROM-512 is flashable
 *   when the iNES header's battery bit is set (mia: prgromFlash = battery); GTROM always is.
 * - GTROM's 16 KB of nametable RAM (ares's videoRAM) is kept in nes.cart.prgRam from offset $10000 (GTROM has no
 *   PRG-RAM; a copy of 'nes' then carries it), filled with $FF at power as ares fills it at load. It is not in
 *   the reference's nametable hash (nes.ppu.ciram), nor in its cartridge-RAM hash (prgRamSize).
 * - UNL-BMC-128's four 4-bit registers at $5800 power up as 0 (ares: random(), seeded from the clock).
 * - The Sachen 74LS374N's solder pad is the ares setting's default (off).
 * - Action 53's and UNROM-512's CHR-RAM writes go to the selected CHR bank, as their reads do (ares writes to
 *   the unbanked address: Holy Mapperel's 32 KB CHR-RAM Action 53 test hangs on a blank screen that way).
 * Kept as ares has them (they may differ from the hardware): the Sachen 74LS374N's mirroring mode 0 maps every
 * nametable to CIRAM page 1 (ares's "address & 0x0c00 != 0x0c00" is "address & 0"); the JY boards' "CPU write"
 * IRQ source counts the cycles on which ares's cpu.isWriting() is true, which is when the R/W line is 0 (reads);
 * no bus conflicts on any of these boards.
 */
#include "board.h"

// ---- SST39SF0x0 flash (component/flash/sst39sf0x0) ----

enum { SST_DATA, SST_ID, SST_PROGRAM, SST_ERASE, SST_ERASE_BLOCK };
enum { SST_UNLOCK0, SST_UNLOCK1, SST_UNLOCK2 };

typedef struct { uint8_t mode, unlockStep; } Sst39;

static void flash_store(uint32_t address, uint8_t data) { C.prg[address & (uint32_t)(C.prgSize - 1)] = data; }

static uint8_t sst_read(const Sst39 *f, uint32_t address)
{
	if (f->mode == SST_ID)
	{
		if (address == 0x00) return 0xbf;      // manufacturer
		if (address == 0x01)                    // device
		{
			if (C.prgRomSize <= 128 * 1024) return 0xb5;
			if (C.prgRomSize <= 256 * 1024) return 0xb6;
			return 0xb7;
		}
		return 0xff;
	}
	return cart_prg_rom(address);
}

static void sst_write(Sst39 *f, uint32_t address, uint8_t data)
{
	if (f->mode == SST_PROGRAM)
	{
		flash_store(address, data);
		f->mode = SST_DATA;
	}
	else if (f->mode == SST_ERASE_BLOCK)
	{
		address &= ~0xfffu;
		for (uint32_t i = 0; i < 4096; i++)
			flash_store(address + i, 0xff);
		f->mode = SST_DATA;
	}
	else if (f->mode == SST_ID && data == 0xf0)
	{
		f->unlockStep = SST_UNLOCK0;
		f->mode = SST_DATA;
	}
	else if (f->unlockStep == SST_UNLOCK0)
	{
		if ((address & 0x7fff) == 0x5555 && data == 0xaa) f->unlockStep = SST_UNLOCK1;
	}
	else if (f->unlockStep == SST_UNLOCK1)
	{
		f->unlockStep = SST_UNLOCK0;
		if ((address & 0x7fff) == 0x2aaa && data == 0x55) f->unlockStep = SST_UNLOCK2;
	}
	else
	{
		f->unlockStep = SST_UNLOCK0;
		if ((address & 0x7fff) == 0x5555)
		{
			switch (data)
			{
			case 0xa0: f->mode = SST_PROGRAM; break;
			case 0x80: f->mode = SST_ERASE; break;
			case 0x10:
				if (f->mode != SST_ERASE) return;
				for (uint32_t i = 0; i < C.prgRomSize; i++)
					flash_store(i, 0xff);
				break;
			case 0x30:
				if (f->mode != SST_ERASE) return;
				f->mode = SST_ERASE_BLOCK;
				break;
			case 0x90: f->mode = SST_ID; break;
			default: f->mode = SST_DATA; break;
			}
		}
	}
}

static bool no_registers(uint16_t address, bool write) { (void)address, (void)write; return false; }
static void no_write_prg(uint16_t address, uint8_t data) { (void)address, (void)data; }

// ---- UNROM-512 (unrom-512.cpp) ----

typedef struct
{
	Sst39 flash;
	bool flashable;
	uint8_t mirror;         // 2 bits: 0 horizontal, 1 vertical, 2 one-screen banked, 3 four-screen
	uint8_t programBank;    // 5 bits
	uint8_t characterBank;  // 2 bits
	uint8_t nametableBank;  // 1 bit
} Unrom512;
BOARD_STATE_CHECK(Unrom512);
#define U5 BOARD_STATE(Unrom512)

static void unrom512_power(void)
{
	// (ares's load)
	U5->flashable = C.battery;
	U5->mirror = !strcmp(C.mirror, "horizontal") ? 0 : !strcmp(C.mirror, "vertical") ? 1
		: !strcmp(C.mirror, "external") ? 3 : 2;
}

static int32_t unrom512_prg_offset(uint16_t address)
{
	if (address < 0x8000 || U5->flash.mode == SST_ID) return -1;
	const uint32_t bank = (address >> 14 & 1) ? 0x1f : U5->programBank;
	return (int32_t)(bank << 14 | (address & 0x3fff));
}

static uint8_t unrom512_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return data;
	const uint32_t bank = (address >> 14 & 1) ? 0x1f : U5->programBank;
	return sst_read(&U5->flash, bank << 14 | (address & 0x3fff));
}

static void unrom512_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return;
	if (U5->flashable && address < 0xc000)
	{
		sst_write(&U5->flash, (uint32_t)U5->programBank << 14 | (address & 0x3fff), data);
		return;
	}
	U5->programBank = data & 0x1f;
	U5->characterBank = data >> 5 & 3;
	U5->nametableBank = data >> 7 & 1;
}

static uint32_t unrom512_ciram(uint32_t address)
{
	if (U5->mirror & 2) return (uint32_t)U5->nametableBank << 10 | (address & 0x3ff);
	return (address >> !U5->mirror & 0x0400) | (address & 0x3ff);
}

static uint8_t unrom512_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000)
	{
		if (U5->mirror == 3)
		{
			if (cart_has_chr_rom()) return cart_chr_rom_read(0x6000 | (address & 0x1fff), data);
			if (cart_has_chr_ram()) return cart_chr_ram_read(0x6000 | (address & 0x1fff), data);
		}
		return ciram_read(unrom512_ciram(address));
	}
	return cart_chr_read((uint32_t)U5->characterBank << 13 | (address & 0x1fff), data);
}

static void unrom512_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000)
	{
		if (U5->mirror == 3)
		{
			if (cart_has_chr_rom()) return;     // (ares: characterROM.write, which does nothing)
			if (cart_has_chr_ram()) { cart_chr_ram_write(0x6000 | (address & 0x1fff), data); return; }
		}
		ciram_write(unrom512_ciram(address), data);
		return;
	}
	cart_chr_ram_write((uint32_t)U5->characterBank << 13 | (address & 0x1fff), data);   // (ares: no bank)
}

static const NesBoardType unrom512 = {
	"UNROM-512", unrom512_power, NULL, unrom512_read_prg, unrom512_write_prg, unrom512_read_chr,
	unrom512_write_chr, NULL, NULL, unrom512_prg_offset, NULL,
};

// ---- GTROM (gtrom.cpp) ----

typedef struct
{
	Sst39 flash;
	uint8_t programBank;    // 4 bits
	uint8_t characterBank;  // 1 bit
	uint8_t videoBank;      // 1 bit
} Gtrom;
BOARD_STATE_CHECK(Gtrom);
#define GT BOARD_STATE(Gtrom)
#define GTROM_VIDEO_RAM (C.prgRam + 0x10000)    // 16 KB (see the header)
_Static_assert(sizeof(((NesCart *)0)->prgRam) >= 0x10000 + 0x4000, "GTROM's video RAM");

static void gtrom_power(void)
{
	memset(GTROM_VIDEO_RAM, 0xff, 0x4000);
	GT->programBank = 0;
	GT->characterBank = 0;
	GT->videoBank = 0;
}

static int32_t gtrom_prg_offset(uint16_t address)
{
	if (address < 0x8000 || GT->flash.mode == SST_ID) return -1;
	return (int32_t)((uint32_t)GT->programBank << 15 | (address & 0x7fff));
}

static uint8_t gtrom_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return data;
	return sst_read(&GT->flash, (uint32_t)GT->programBank << 15 | (address & 0x7fff));
}

static void gtrom_write_prg(uint16_t address, uint8_t data)
{
	if (address >= 0x5000 && address <= 0x5fff)
	{
		GT->programBank = data & 0x0f;
		GT->characterBank = data >> 4 & 1;
		GT->videoBank = data >> 5 & 1;
		return;
	}
	if (address < 0x8000) return;
	sst_write(&GT->flash, (uint32_t)GT->programBank << 15 | (address & 0x7fff), data);
}

static uint8_t gtrom_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return GTROM_VIDEO_RAM[((uint32_t)GT->videoBank << 13 | (address & 0x1fff)) & 0x3fff];
	if (cart_has_chr_ram()) return cart_chr_ram_read((uint32_t)GT->characterBank << 13 | (address & 0x1fff), data);
	return data;
}

static void gtrom_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000)
	{
		GTROM_VIDEO_RAM[((uint32_t)GT->videoBank << 13 | (address & 0x1fff)) & 0x3fff] = data;
		return;
	}
	cart_chr_ram_write((uint32_t)GT->characterBank << 13 | (address & 0x1fff), data);
}

static bool gtrom_is_register(uint16_t address, bool write)
{
	return write && ((address >= 0x5000 && address <= 0x5fff) || address >= 0x8000);
}

static const NesBoardType gtrom = {
	"GTROM", gtrom_power, NULL, gtrom_read_prg, gtrom_write_prg, gtrom_read_chr, gtrom_write_chr, NULL, NULL,
	gtrom_prg_offset, gtrom_is_register,
};

// ---- Action 53 (action53.cpp) ----

typedef struct
{
	uint8_t currentRegister;
	uint8_t characterBank;      // 2 bits
	uint8_t programBank;        // 4 bits
	uint8_t programOuterBank;
	uint8_t nametableBank;      // 1 bit
	uint8_t mirror;             // 1 bit
	uint8_t programBankMode;    // 2 bits
	uint8_t programBankWidth;   // 2 bits
} Action53;
BOARD_STATE_CHECK(Action53);
#define A53 BOARD_STATE(Action53)

static void action53_power(void)
{
	A53->currentRegister = 0;
	A53->characterBank = 0;
	A53->programBank = 0;
	A53->programOuterBank = 0xff;
	A53->nametableBank = 0;
	A53->mirror = 0;
	A53->programBankMode = 0;
	A53->programBankWidth = 0;
}

static int32_t action53_prg_offset(uint16_t address)
{
	if (address < 0x8000) return -1;
	const uint8_t programBankMask = (uint8_t)((1 << A53->programBankWidth) - 1);
	if (A53->programBankMode < 2)
	{
		const uint8_t outerBank = A53->programOuterBank & (uint8_t)~programBankMask;
		const uint8_t innerBank = A53->programBank & programBankMask;
		return (int32_t)((uint32_t)(outerBank | innerBank) << 15 | (address & 0x7fff));
	}
	const uint32_t outerBank = (uint32_t)((A53->programOuterBank & (uint8_t)~programBankMask) << 1) & 0x1ff;
	const uint32_t innerBank = (uint32_t)(A53->programBank & ((2 << A53->programBankWidth) - 1)) & 0x1ff;
	const uint32_t offset = address >> 14 & 1;
	if (offset == (A53->programBankMode & 1u))
		return (int32_t)((uint32_t)A53->programOuterBank << 15 | (address & 0x7fff));
	return (int32_t)((outerBank | innerBank) << 14 | (address & 0x3fff));
}

static uint8_t action53_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return data;
	return cart_prg_rom((uint32_t)action53_prg_offset(address));
}

static void action53_write_prg(uint16_t address, uint8_t data)
{
	if ((address & 0xf000) == 0x5000)
	{
		A53->currentRegister = data & 0x81;     // register select
		return;
	}
	if (address < 0x8000) return;
	switch (A53->currentRegister)
	{
	case 0x00:      // CHR bank
		A53->characterBank = data & 3;
		if (!A53->mirror) A53->nametableBank = data >> 4 & 1;
		break;
	case 0x01:      // PRG bank
		A53->programBank = data & 0x0f;
		if (!A53->mirror) A53->nametableBank = data >> 4 & 1;
		break;
	case 0x80:      // mode
		A53->nametableBank = data & 1;
		A53->mirror = data >> 1 & 1;
		A53->programBankMode = data >> 2 & 3;
		A53->programBankWidth = data >> 4 & 3;
		break;
	case 0x81:      // PRG outer bank
		A53->programOuterBank = data;
		break;
	}
}

static uint32_t action53_ciram(uint32_t address)
{
	if (A53->mirror) return ((address >> A53->nametableBank) & 0x0400) | (address & 0x3ff);
	return (uint32_t)A53->nametableBank << 10 | (address & 0x3ff);
}

static uint8_t action53_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(action53_ciram(address));
	return cart_chr_read((uint32_t)A53->characterBank << 13 | (address & 0x1fff), data);
}

static void action53_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) { ciram_write(action53_ciram(address), data); return; }
	cart_chr_ram_write((uint32_t)A53->characterBank << 13 | (address & 0x1fff), data);  // (ares: no bank)
}

static bool action53_is_register(uint16_t address, bool write)
{
	return write && (address >= 0x8000 || (address & 0xf000) == 0x5000);
}

static const NesBoardType action53 = {
	"Action 53", action53_power, NULL, action53_read_prg, action53_write_prg, action53_read_chr,
	action53_write_chr, NULL, NULL, action53_prg_offset, action53_is_register,
};

// ---- INL-NSF (inl-nsf.cpp) ----

typedef struct { uint8_t banks[8]; } InlNsf;
BOARD_STATE_CHECK(InlNsf);
#define NSF BOARD_STATE(InlNsf)

static void inlnsf_power(void) { NSF->banks[7] = 0xff; }

static int32_t inlnsf_prg_offset(uint16_t address)
{
	if (address < 0x8000) return -1;
	return (int32_t)((uint32_t)NSF->banks[address >> 12 & 7] << 12 | (address & 0xfff));
}

static uint8_t inlnsf_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return data;
	return cart_prg_rom((uint32_t)inlnsf_prg_offset(address));
}

static void inlnsf_write_prg(uint16_t address, uint8_t data)
{
	if ((address & 0xf000) != 0x5000) return;
	NSF->banks[address & 7] = data;
}

static bool inlnsf_is_register(uint16_t address, bool write) { return write && (address & 0xf000) == 0x5000; }

// (soldered mirroring; CHR-ROM, else CHR-RAM, unbanked)
static uint8_t soldered_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(ciram_soldered(address, C.vertical));
	return cart_chr_read(address, data);
}

static void soldered_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) { ciram_write(ciram_soldered(address, C.vertical), data); return; }
	cart_chr_write(address, data);
}

static const NesBoardType inlnsf = {
	"INL-NSF", inlnsf_power, NULL, inlnsf_read_prg, inlnsf_write_prg, soldered_read_chr, soldered_write_chr,
	NULL, NULL, inlnsf_prg_offset, inlnsf_is_register,
};

// ---- Camerica BF909x (camerica-bf909x.cpp) ----

enum { CAMERICA_BF9093, CAMERICA_BF9096, CAMERICA_BF9096A, CAMERICA_BF9097 };

typedef struct
{
	uint8_t programBank;        // 4 bits
	uint8_t programOuterBank;   // 2 bits
	uint8_t characterBank;      // 1 bit
} Camerica;
BOARD_STATE_CHECK(Camerica);
#define CAM BOARD_STATE(Camerica)

static int32_t camerica_prg_offset(uint16_t address)
{
	if (address < 0x8000) return -1;
	uint32_t bank = address < 0xc000 ? CAM->programBank : 0x0f;
	if (C.revision == CAMERICA_BF9096 || C.revision == CAMERICA_BF9096A)
		bank = (bank & 3) | (uint32_t)CAM->programOuterBank << 2;
	return (int32_t)(bank << 14 | (address & 0x3fff));
}

static uint8_t camerica_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return data;
	return cart_prg_rom((uint32_t)camerica_prg_offset(address));
}

static void camerica_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return;
	if (address < 0xc000)
	{
		if (C.revision == CAMERICA_BF9096)
			CAM->programOuterBank = data >> 3 & 3;
		else if (C.revision == CAMERICA_BF9096A)
			CAM->programOuterBank = (uint8_t)((data >> 4 & 1) | (data >> 3 & 1) << 1);
		else if (address < 0xa000 && C.revision == CAMERICA_BF9097)
			CAM->characterBank = data >> 4 & 1;
	}
	else
		CAM->programBank = data & 0x0f;
}

static uint32_t camerica_ciram(uint32_t address)
{
	if (C.revision == CAMERICA_BF9097) return (uint32_t)CAM->characterBank << 10 | (address & 0x3ff);
	return ciram_soldered(address, C.vertical);
}

static uint8_t camerica_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(camerica_ciram(address));
	return cart_chr_ram_read(address & 0x1fff, data);
}

static void camerica_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) { ciram_write(camerica_ciram(address), data); return; }
	cart_chr_ram_write(address & 0x1fff, data);
}

static const NesBoardType camerica = {
	"Camerica BF909x", NULL, NULL, camerica_read_prg, camerica_write_prg, camerica_read_chr, camerica_write_chr,
	NULL, NULL, camerica_prg_offset, NULL,
};

// ---- AVE NINA-001 (ave-nina-001.cpp) ----

typedef struct
{
	uint8_t programBank;        // 1 bit
	uint8_t characterBank[2];   // 4 bits
} Nina001;
BOARD_STATE_CHECK(Nina001);
#define N1 BOARD_STATE(Nina001)

static void nina001_power(void)
{
	N1->programBank = 0;
	N1->characterBank[0] = 0;
	N1->characterBank[1] = 1;
}

static int32_t nina001_prg_offset(uint16_t address)
{
	if (address < 0x8000) return -1;
	return (int32_t)((uint32_t)N1->programBank << 15 | (address & 0x7fff));
}

static uint8_t nina001_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return data;
	if (address < 0x8000) return cart_prg_ram_read(address & 0x1fff, data);
	return cart_prg_rom((uint32_t)nina001_prg_offset(address));
}

static void nina001_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return;
	if (address < 0x8000)
	{
		switch (address)
		{
		case 0x7ffd: N1->programBank = data & 1; break;
		case 0x7ffe: N1->characterBank[0] = data & 0x0f; break;
		case 0x7fff: N1->characterBank[1] = data & 0x0f; break;
		}
		cart_prg_ram_write(address & 0x1fff, data);
	}
}

static uint8_t nina001_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(address & 0x7ff);
	const uint32_t bank = N1->characterBank[address >> 12 & 1];
	return cart_chr_rom_read(bank << 12 | (address & 0xfff), data);
}

static void nina001_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) ciram_write(address & 0x7ff, data);
}

static bool nina001_is_register(uint16_t address, bool write)
{
	return write && address >= 0x7ffd && address <= 0x7fff;
}

static const NesBoardType nina001 = {
	"AVE NINA-001", nina001_power, NULL, nina001_read_prg, nina001_write_prg, nina001_read_chr, nina001_write_chr,
	NULL, NULL, nina001_prg_offset, nina001_is_register,
};

// ---- AVE NINA-03/06 (ave-nina-06.cpp) ----

enum { AVE_NINA_03, AVE_NINA_06 };

typedef struct
{
	uint8_t programBank;    // 1 bit
	uint8_t characterBank;  // 4 bits
} Nina06;
BOARD_STATE_CHECK(Nina06);
#define N6 BOARD_STATE(Nina06)

static int32_t nina06_prg_offset(uint16_t address)
{
	if (address < 0x8000) return -1;
	return (int32_t)((uint32_t)N6->programBank << 15 | (address & 0x7fff));
}

static uint8_t nina06_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return data;
	return cart_prg_rom((uint32_t)nina06_prg_offset(address));
}

static void nina06_write_prg(uint16_t address, uint8_t data)
{
	if ((address & 0xe100) == 0x4100)
	{
		N6->programBank = data >> 3 & 1;
		N6->characterBank = data & 7;
	}
}

static uint8_t nina06_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(ciram_soldered(address, C.vertical));
	return cart_chr_rom_read((uint32_t)N6->characterBank << 13 | (address & 0x1fff), data);
}

static void nina06_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) ciram_write(ciram_soldered(address, C.vertical), data);
}

static bool nina06_is_register(uint16_t address, bool write) { return write && (address & 0xe100) == 0x4100; }

static const NesBoardType nina06 = {
	"AVE NINA-06", NULL, NULL, nina06_read_prg, nina06_write_prg, nina06_read_chr, nina06_write_chr, NULL, NULL,
	nina06_prg_offset, nina06_is_register,
};

// ---- Magic Floor (magicfloor.cpp) ----

static int32_t magicfloor_prg_offset(uint16_t address) { return address < 0x8000 ? -1 : (int32_t)(address & 0x7fff); }

static uint8_t magicfloor_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return data;
	return cart_prg_rom(address & 0x7fff);
}

// (the CIRAM is the CHR memory too; its A10 is the PPU's address line pinout/va10 names)
static uint32_t magicfloor_ciram(uint32_t address)
{
	const uint32_t pin = (uint32_t)(C.pinoutVa10 - 10) & 3;
	return ((address >> pin) & 0x400) | (address & 0x3ff);
}

static uint8_t magicfloor_read_chr(uint16_t address, uint8_t data)
{
	(void)data;
	return ciram_read(magicfloor_ciram(address));
}

static void magicfloor_write_chr(uint16_t address, uint8_t data) { ciram_write(magicfloor_ciram(address), data); }

static const NesBoardType magicfloor = {
	"Magic Floor", NULL, NULL, magicfloor_read_prg, no_write_prg, magicfloor_read_chr, magicfloor_write_chr, NULL,
	NULL, magicfloor_prg_offset, no_registers,
};

// ---- MLT Action 52 (mlt-action52.cpp) ----

typedef struct
{
	uint8_t characterBank;  // 6 bits
	uint8_t programMode;    // 1 bit
	uint8_t programBank;    // 5 bits
	uint8_t programChip;    // 2 bits
	uint8_t mirror;         // 1 bit
} MltAction52;
BOARD_STATE_CHECK(MltAction52);
#define A52 BOARD_STATE(MltAction52)

static int32_t action52_prg_offset(uint16_t address)
{
	if (address < 0x8000) return -1;
	uint32_t chipOffset;
	switch (A52->programChip)
	{
	case 0: chipOffset = 0; break;
	case 1: chipOffset = 1; break;
	case 2: return -1;          // no chip: open bus
	default: chipOffset = 2; break;
	}
	const uint32_t region = address >> 14 & 1;
	const uint32_t bank = (A52->programMode ? A52->programBank : ((A52->programBank & ~1u) | region)) & 0x1f;
	return (int32_t)(chipOffset << 19 | bank << 14 | (address & 0x3fff));
}

static uint8_t action52_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return data;
	const int32_t offset = action52_prg_offset(address);
	if (offset < 0) return data;
	return cart_prg_rom((uint32_t)offset);
}

static void action52_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return;
	A52->characterBank = (uint8_t)(((address & 0x0f) << 2 | (data & 3)) & 0x3f);
	A52->programMode = address >> 5 & 1;
	A52->programBank = address >> 6 & 0x1f;
	A52->programChip = address >> 11 & 3;
	A52->mirror = address >> 13 & 1;
}

static uint8_t action52_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read((address >> A52->mirror & 0x0400) | (address & 0x3ff));
	return cart_chr_rom_read((uint32_t)A52->characterBank << 13 | (address & 0x1fff), data);
}

static void action52_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) ciram_write((address >> A52->mirror & 0x0400) | (address & 0x3ff), data);
}

static const NesBoardType action52 = {
	"MLT Action 52", NULL, NULL, action52_read_prg, action52_write_prg, action52_read_chr, action52_write_chr, NULL,
	NULL, action52_prg_offset, NULL,
};

// ---- UNL-BMC (unl-bmc.cpp) ----

enum { BMC_32, BMC_128 };

typedef struct
{
	uint16_t latch;
	uint8_t mode;       // 1 bit
	uint8_t mirror;     // 1 bit
	uint8_t chrBank;    // 7 bits
	uint8_t prgBank;    // 7 bits
	uint8_t regs[4];    // 4 bits
} Bmc;
BOARD_STATE_CHECK(Bmc);
#define BMC BOARD_STATE(Bmc)

static void bmc_update(uint16_t address)
{
	BMC->latch = address;
	if (C.revision == BMC_32)
	{
		BMC->mode = (address >> 1 & 0x0f) == 0;
		BMC->chrBank = address & 0x1f;
		BMC->prgBank = address & 0x1f;
		BMC->mirror = address >> 5 & 1;
	}
	else
	{
		const uint16_t latch = BMC->latch;
		BMC->mirror = latch >> 13 & 1;
		BMC->mode = (latch >> 12 & 1) == 0;
		BMC->chrBank = (uint8_t)(((latch & 0x3f) | (latch >> 14 & 1) << 6) & 0x7f);
		BMC->prgBank = (uint8_t)(((latch >> 6 & 0x3f) | (latch >> 14 & 1) << 6) & 0x7f);
	}
	if (BMC->mode == 1)
		BMC->prgBank >>= 1;
}

static void bmc_power(void)
{
	bmc_update(0x8000);
	if (C.revision == BMC_128)
		for (int i = 0; i < 4; i++)
			BMC->regs[i] = 0;               // (ares: random())
}

static int32_t bmc_prg_offset(uint16_t address)
{
	if (address < 0x8000) return -1;
	if (BMC->mode == 1) return (int32_t)((uint32_t)BMC->prgBank << 15 | (address & 0x7fff));
	return (int32_t)((uint32_t)BMC->prgBank << 14 | (address & 0x3fff));
}

static uint8_t bmc_read_prg(uint16_t address, uint8_t data)
{
	if (address >= 0x5800 && address < 0x6000 && C.revision == BMC_128) return BMC->regs[address & 3];
	if (address < 0x8000) return data;
	return cart_prg_rom((uint32_t)bmc_prg_offset(address));
}

static void bmc_write_prg(uint16_t address, uint8_t data)
{
	if (address >= 0x5800 && address < 0x6000 && C.revision == BMC_128)
	{
		BMC->regs[address & 3] = data & 0x0f;
		return;
	}
	if (address < 0x8000) return;
	bmc_update(address);
}

static uint8_t bmc_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read((address >> BMC->mirror & 0x0400) | (address & 0x3ff));
	return cart_chr_rom_read((uint32_t)BMC->chrBank << 13 | (address & 0x1fff), data);
}

static void bmc_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) ciram_write((address >> BMC->mirror & 0x0400) | (address & 0x3ff), data);
}

static bool bmc_is_register(uint16_t address, bool write)
{
	if (address >= 0x5800 && address < 0x6000 && C.revision == BMC_128) return true;
	return write && address >= 0x8000;
}

static const NesBoardType bmc = {
	"UNL-BMC", bmc_power, NULL, bmc_read_prg, bmc_write_prg, bmc_read_chr, bmc_write_chr, NULL, NULL,
	bmc_prg_offset, bmc_is_register,
};

// ---- JY Company (unl-jy.cpp) ----

enum { JY_TYPE_A, JY_TYPE_B, JY_TYPE_C };
enum { JY_IRQ_CPU_M2_RISE, JY_IRQ_PPU_A12_RISE, JY_IRQ_PPU_READ, JY_IRQ_CPU_WRITE };

typedef struct
{
	// PRG registers
	uint8_t prgRegs[4];
	uint8_t prgMode;            // 3 bits
	uint8_t exPrgMode;          // 2 bits
	uint8_t enablePrgAt6000;    // 1 bit
	uint8_t programAt6000Bank;
	uint8_t programBanks[4];
	// CHR registers
	uint8_t chrLowRegs[8];
	uint8_t chrHighRegs[8];
	uint8_t chrLatch[2];
	uint8_t chrMode;            // 2 bits
	uint8_t chrBlockMode;       // 1 bit
	uint8_t chrBlock;           // 3 bits
	uint8_t mirrorChr;          // 1 bit
	uint16_t characterBank[8];
	// mirroring, nametables
	uint8_t mirroringReg;       // 2 bits
	uint8_t advancedNtControl;  // 1 bit
	uint8_t disableNtRam;       // 1 bit
	uint8_t ntRamSelectBit;
	uint8_t ntLowRegs[4];
	uint8_t ntHighRegs[4];
	uint8_t ntBanks[4];         // 2 bits
	// IRQ
	uint8_t irqEnabled;         // 1 bit
	uint8_t irqSource;
	uint8_t irqCountDirection;  // 2 bits
	uint8_t irqFunkyMode;       // 1 bit
	uint8_t irqFunkyModeReg;
	uint8_t irqSmallPrescaler;  // 1 bit
	uint8_t irqPrescaler;
	uint8_t irqCounter;
	uint8_t irqXorReg;
	uint8_t irqLine;            // 1 bit
	uint16_t characterAddress;
	// the multiplier
	uint8_t multiplyValue1, multiplyValue2, regRamValue;
} JyCompany;
BOARD_STATE_CHECK(JyCompany);
#define JY BOARD_STATE(JyCompany)

static uint8_t jy_invert_prg_bits(uint8_t reg) { return (uint8_t)((reg & 0x01) << 6 | (reg & 0x7e) >> 1); }

static void jy_tick_irq_counter(void)
{
	bool clockIrqCounter = false;
	const uint8_t mask = JY->irqSmallPrescaler ? 0x07 : 0xff;
	uint8_t prescaler = JY->irqPrescaler & mask;
	if (JY->irqCountDirection == 0x01)              // up
	{
		if (prescaler == mask)
		{
			clockIrqCounter = true;
			prescaler = 0;
		}
		else
			prescaler++;
	}
	else if (JY->irqCountDirection == 0x02)         // down
	{
		if (prescaler == 0)
		{
			clockIrqCounter = true;
			prescaler = mask;
		}
		else
			prescaler--;
	}
	JY->irqPrescaler = (uint8_t)((JY->irqPrescaler & ~mask) | (prescaler & mask));
	if (clockIrqCounter)
	{
		if (JY->irqCountDirection == 0x01)
		{
			if (JY->irqCounter == 0xff)
			{
				JY->irqCounter = 0;
				if (JY->irqEnabled) JY->irqLine = 1;
			}
			else
				JY->irqCounter++;
		}
		else if (JY->irqCountDirection == 0x02)
		{
			if (JY->irqCounter == 0)
			{
				JY->irqCounter = 0xff;
				if (JY->irqEnabled) JY->irqLine = 1;
			}
			else
				JY->irqCounter--;
		}
	}
}

static void jy_main(void)
{
	if (JY->irqSource == JY_IRQ_CPU_M2_RISE) jy_tick_irq_counter();
	// (ares's cpu.isWriting() is "io.rwLine == 0")
	if (JY->irqSource == JY_IRQ_CPU_WRITE && !nes.rwLine) jy_tick_irq_counter();
	nes_irq_line(JY->irqLine);
}

static void jy_update_prg_banks(void)
{
	const uint8_t exPrg = (uint8_t)(JY->exPrgMode << 6);
	const uint8_t last = (JY->prgMode & 0x04) ? JY->prgRegs[3] : 0x3f;
	uint8_t *banks = JY->programBanks;
	switch (JY->prgMode & 0x03)
	{
	case 0:     // 32 KB
		banks[0] = (uint8_t)(((last & 0x0f) | (exPrg >> 2)) << 2);
		banks[1] = (uint8_t)(banks[0] + 1);
		banks[2] = (uint8_t)(banks[0] + 2);
		banks[3] = (uint8_t)(banks[0] + 3);
		JY->programAt6000Bank = (uint8_t)((((JY->prgRegs[3] * 4) + 3) & 0x3f) | (exPrg >> 2));
		break;
	case 1:     // 16 KB
		banks[0] = (uint8_t)(((JY->prgRegs[1] & 0x1f) | (exPrg >> 1)) << 1);
		banks[1] = (uint8_t)(banks[0] + 1);
		banks[2] = (uint8_t)(((last & 0x1f) | (exPrg >> 1)) << 1);
		banks[3] = (uint8_t)(banks[2] + 1);
		JY->programAt6000Bank = (uint8_t)((((JY->prgRegs[3] * 2) + 1) & 0x1f) | (exPrg >> 1));
		break;
	case 2:     // 8 KB
		banks[0] = JY->prgRegs[0] | exPrg;
		banks[1] = JY->prgRegs[1] | exPrg;
		banks[2] = JY->prgRegs[2] | exPrg;
		banks[3] = last | exPrg;
		JY->programAt6000Bank = JY->prgRegs[3] | exPrg;
		break;
	case 3:     // 8 KB, the bits scrambled
		banks[0] = (jy_invert_prg_bits(JY->prgRegs[0]) & 0x3f) | exPrg;
		banks[1] = (jy_invert_prg_bits(JY->prgRegs[1]) & 0x3f) | exPrg;
		banks[2] = (jy_invert_prg_bits(JY->prgRegs[2]) & 0x3f) | exPrg;
		if (JY->prgMode & 0x04)
			banks[3] = (jy_invert_prg_bits(JY->prgRegs[3]) & 0x3f) | exPrg;
		else
			banks[3] = (jy_invert_prg_bits(last) & 0x3f) | exPrg;
		JY->programAt6000Bank = (jy_invert_prg_bits(JY->prgRegs[3]) & 0x3f) | exPrg;
		break;
	}
}

static uint16_t jy_chr_reg(uint32_t index)
{
	if (JY->chrMode >= 2 && JY->mirrorChr)
	{
		if (index == 2) index = 0;
		else if (index == 3) index = 1;
	}
	if (JY->chrBlockMode)
	{
		switch (JY->chrMode)
		{
		default:
		case 0: return (uint16_t)((JY->chrLowRegs[index] & 0x1f) | JY->chrBlock << 5);
		case 1: return (uint16_t)((JY->chrLowRegs[index] & 0x3f) | JY->chrBlock << 6);
		case 2: return (uint16_t)((JY->chrLowRegs[index] & 0x7f) | JY->chrBlock << 7);
		case 3: return (uint16_t)((JY->chrLowRegs[index] & 0xff) | JY->chrBlock << 8);
		}
	}
	return (uint16_t)(JY->chrLowRegs[index] | JY->chrHighRegs[index] << 8);
}

static void jy_update_chr_banks(void)
{
	uint16_t bank;
	switch (JY->chrMode)
	{
	case 0:
		bank = (uint16_t)(jy_chr_reg(0) << 3);
		for (int b = 0; b < 8; b++) JY->characterBank[0 + b] = (uint16_t)(bank + b);
		break;
	case 1:
		bank = (uint16_t)(jy_chr_reg(JY->chrLatch[0]) << 2);
		for (int b = 0; b < 4; b++) JY->characterBank[0 + b] = (uint16_t)(bank + b);
		bank = (uint16_t)(jy_chr_reg(JY->chrLatch[1]) << 2);
		for (int b = 0; b < 4; b++) JY->characterBank[4 + b] = (uint16_t)(bank + b);
		break;
	case 2:
		bank = (uint16_t)(jy_chr_reg(0) << 1);
		for (int b = 0; b < 2; b++) JY->characterBank[0 + b] = (uint16_t)(bank + b);
		bank = (uint16_t)(jy_chr_reg(2) << 1);
		for (int b = 0; b < 2; b++) JY->characterBank[2 + b] = (uint16_t)(bank + b);
		bank = (uint16_t)(jy_chr_reg(4) << 1);
		for (int b = 0; b < 2; b++) JY->characterBank[4 + b] = (uint16_t)(bank + b);
		bank = (uint16_t)(jy_chr_reg(6) << 1);
		for (int b = 0; b < 2; b++) JY->characterBank[6 + b] = (uint16_t)(bank + b);
		break;
	case 3:
		for (int i = 0; i < 8; i++) JY->characterBank[i] = jy_chr_reg((uint32_t)i);
		break;
	}
}

static bool jy_use_advanced_nt(void)
{
	// mapper 211 always uses advanced NT control, mapper 90 never, mapper 209 by the advancedNtControl flag
	if (C.revision == JY_TYPE_A) return false;
	if (C.revision == JY_TYPE_B) return true;
	return JY->advancedNtControl;
}

static void jy_update_ciram_banks(void)
{
	if (jy_use_advanced_nt())
	{
		for (int i = 0; i < 4; i++) JY->ntBanks[i] = JY->ntLowRegs[i] & 0x01;
		return;
	}
	switch (JY->mirroringReg)
	{
	case 0:
		JY->ntBanks[0] = JY->ntBanks[2] = 0;
		JY->ntBanks[1] = JY->ntBanks[3] = 1;
		break;
	case 1:
		JY->ntBanks[0] = JY->ntBanks[1] = 0;
		JY->ntBanks[2] = JY->ntBanks[3] = 1;
		break;
	case 2: JY->ntBanks[0] = JY->ntBanks[1] = JY->ntBanks[2] = JY->ntBanks[3] = 0; break;
	case 3: JY->ntBanks[0] = JY->ntBanks[1] = JY->ntBanks[2] = JY->ntBanks[3] = 1; break;
	}
}

static int32_t jy_prg_offset(uint16_t address)
{
	if (address >= 0x8000)
		return (int32_t)((uint32_t)JY->programBanks[address >> 13 & 0x03] << 13 | (address & 0x1fff));
	if (address >= 0x6000 && JY->enablePrgAt6000)
		return (int32_t)((uint32_t)JY->programAt6000Bank << 13 | (address & 0x1fff));
	return -1;
}

static uint8_t jy_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x5000) return data;
	if (address < 0x6000)      // the multiplier, at $5000-$5FFF
	{
		if (address < 0x5800) return data & 0x3f;
		switch (address & 0x07)
		{
		case 0: return (uint8_t)((JY->multiplyValue1 * JY->multiplyValue2) & 0xff);
		case 1: return (uint8_t)(((JY->multiplyValue1 * JY->multiplyValue2) >> 8) & 0xff);
		case 3: return JY->regRamValue;
		}
		return data;
	}
	if (address < 0x8000)      // an optional PRG bank at $6000-$7FFF
	{
		if (!JY->enablePrgAt6000) return data;
		return cart_prg_rom((uint32_t)jy_prg_offset(address));
	}
	return cart_prg_rom((uint32_t)jy_prg_offset(address));
}

static void jy_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x5000) return;
	if (address < 0x6000)
	{
		if (address < 0x5800) return;
		switch (address & 0x07)
		{
		case 0: JY->multiplyValue1 = data; break;
		case 1: JY->multiplyValue2 = data; break;
		case 3: JY->regRamValue = data; break;
		}
		return;
	}
	if (address < 0x8000) return;
	switch (address & 0xf007)
	{
	case 0x8000: case 0x8001: case 0x8002: case 0x8003:
	case 0x8004: case 0x8005: case 0x8006: case 0x8007:
		JY->prgRegs[address & 0x03] = data & 0x3f;
		jy_update_prg_banks();
		break;
	case 0x9000: case 0x9001: case 0x9002: case 0x9003:
	case 0x9004: case 0x9005: case 0x9006: case 0x9007:
		JY->chrLowRegs[address & 0x07] = data;
		jy_update_chr_banks();
		break;
	case 0xa000: case 0xa001: case 0xa002: case 0xa003:
	case 0xa004: case 0xa005: case 0xa006: case 0xa007:
		JY->chrHighRegs[address & 0x07] = data;
		jy_update_chr_banks();
		break;
	case 0xb000: case 0xb001: case 0xb002: case 0xb003:
		JY->ntLowRegs[address & 0x03] = data;
		jy_update_ciram_banks();
		break;
	case 0xb004: case 0xb005: case 0xb006: case 0xb007:
		JY->ntHighRegs[address & 0x03] = data;
		jy_update_ciram_banks();
		break;
	case 0xc000:
		if (data & 0x01)
			JY->irqEnabled = 1;
		else
		{
			JY->irqEnabled = 0;
			JY->irqLine = 0;
		}
		break;
	case 0xc001:
		JY->irqCountDirection = data >> 6 & 0x03;
		JY->irqFunkyMode = (data & 0x08) == 0x08;
		JY->irqSmallPrescaler = ((data >> 2) & 0x01) == 0x01;
		JY->irqSource = data & 0x03;
		break;
	case 0xc002:
		JY->irqEnabled = 0;
		JY->irqLine = 0;
		break;
	case 0xc003: JY->irqEnabled = 1; break;
	case 0xc004: JY->irqPrescaler = data ^ JY->irqXorReg; break;
	case 0xc005: JY->irqCounter = data ^ JY->irqXorReg; break;
	case 0xc006: JY->irqXorReg = data; break;
	case 0xc007: JY->irqFunkyModeReg = data; break;
	case 0xd000:
		JY->prgMode = data & 0x07;
		JY->chrMode = data >> 3 & 0x03;
		JY->advancedNtControl = (data & 0x20) == 0x20;
		JY->disableNtRam = (data & 0x40) == 0x40;
		JY->enablePrgAt6000 = (data & 0x80) == 0x80;
		jy_update_prg_banks();
		jy_update_chr_banks();
		jy_update_ciram_banks();
		break;
	case 0xd001:
		JY->mirroringReg = data & 0x03;
		jy_update_ciram_banks();
		break;
	case 0xd002:
		JY->ntRamSelectBit = data & 0x80;
		jy_update_ciram_banks();
		break;
	case 0xd003:
		JY->mirrorChr = (data & 0x80) == 0x80;
		JY->chrBlockMode = (data & 0x20) == 0x00;
		JY->chrBlock = (uint8_t)((data & 0x01) | ((data & 0x18) >> 2));
		JY->exPrgMode = (data & 0x06) >> 1;
		jy_update_prg_banks();
		jy_update_chr_banks();
		break;
	}
}

static uint32_t jy_ciram(uint32_t address)
{
	return (uint32_t)JY->ntBanks[address >> 10 & 0x03] << 10 | (address & 0x3ff);
}

static uint8_t jy_read_chr(uint16_t address, uint8_t data)
{
	if (JY->irqSource == JY_IRQ_PPU_READ && !nes.ppu.renderingRead) jy_tick_irq_counter();
	if (address & 0x2000)
	{
		if (jy_use_advanced_nt())
		{
			const uint8_t ntIndex = address >> 10 & 0x03;
			if (JY->disableNtRam || (JY->ntLowRegs[ntIndex] & 0x80) != (JY->ntRamSelectBit & 0x80))
			{
				// this only affects reads, not writes (nesdev forums, t=17198)
				const uint32_t chrPage = (uint16_t)(JY->ntLowRegs[ntIndex] | JY->ntHighRegs[ntIndex] << 8);
				return cart_chr_rom_read(chrPage << 10 | (address & 0x3ff), data);
			}
			return 0;
		}
		return ciram_read(jy_ciram(address));
	}
	return cart_chr_rom_read((uint32_t)JY->characterBank[address >> 10 & 0x07] << 10 | (address & 0x3ff), data);
}

static void jy_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) ciram_write(jy_ciram(address), data);
}

static void jy_ppu_address_bus(uint16_t address)
{
	address &= 0x3fff;
	if (JY->irqSource == JY_IRQ_PPU_A12_RISE && (address & 0x1000) && !(JY->characterAddress & 0x1000))
		jy_tick_irq_counter();
	JY->characterAddress = address;
	if (C.revision == JY_TYPE_C)
	{
		switch (address & 0x0ff0)
		{
		case 0x0fd0:
			JY->chrLatch[address >> 12 & 0x01] = address >> 10 & 0x04;
			jy_update_chr_banks();
			break;
		case 0x0fe0:
			JY->chrLatch[address >> 12 & 0x01] = (address >> 10 & 0x04) | 0x02;
			jy_update_chr_banks();
			break;
		}
	}
}

static void jy_power(void)
{
	for (int i = 0; i < 4; i++) JY->prgRegs[i] = 0;
	JY->exPrgMode = 0;
	JY->prgMode = 0;
	JY->enablePrgAt6000 = 0;
	JY->programAt6000Bank = 0;
	JY->programBanks[0] = 0;
	jy_update_prg_banks();

	for (int i = 0; i < 8; i++) JY->chrLowRegs[i] = JY->chrHighRegs[i] = 0;
	JY->chrLatch[0] = 0;
	JY->chrLatch[1] = 4;
	JY->chrMode = 0;
	JY->chrBlockMode = 0;
	JY->chrBlock = 0;
	JY->mirrorChr = 0;
	for (int i = 0; i < 8; i++) JY->characterBank[i] = 0;
	jy_update_chr_banks();

	JY->mirroringReg = 0;
	JY->advancedNtControl = 0;
	JY->disableNtRam = 0;
	JY->ntRamSelectBit = 0;
	for (int i = 0; i < 4; i++) JY->ntLowRegs[i] = JY->ntHighRegs[i] = JY->ntBanks[i] = 0;
	jy_update_ciram_banks();

	JY->irqEnabled = 0;
	JY->irqSource = JY_IRQ_CPU_M2_RISE;
	JY->irqCountDirection = 0;
	JY->irqFunkyMode = 0;
	JY->irqFunkyModeReg = 0;
	JY->irqSmallPrescaler = 0;
	JY->irqPrescaler = 0;
	JY->irqCounter = 0;
	JY->irqXorReg = 0;
	JY->irqLine = 0;
	JY->characterAddress = 0;

	JY->multiplyValue1 = 0;
	JY->multiplyValue2 = 0;
	JY->regRamValue = 0;
}

static bool jy_is_register(uint16_t address, bool write)
{
	if (address >= 0x5000 && address < 0x6000) return true;    // the multiplier
	return write && address >= 0x8000;
}

static const NesBoardType jycompany = {
	"JY Company", jy_power, jy_main, jy_read_prg, jy_write_prg, jy_read_chr, jy_write_chr, jy_ppu_address_bus,
	NULL, jy_prg_offset, jy_is_register,
};

// ---- Sachen 74LS374N (unl-sachen-74ls374n.cpp) ----

enum { SACHEN_74LS374N, SACHEN_74LS374NA };

typedef struct
{
	uint8_t regs[8];
	uint8_t select;     // 3 bits
	uint8_t mirror;     // 2 bits: 0 nametables 0 0 0 1, 1 horizontal, 2 vertical, 3 single screen
	uint8_t prgBank;    // 2 bits
	uint8_t chrBank;    // 4 bits
} Sachen74;
BOARD_STATE_CHECK(Sachen74);
#define S74 BOARD_STATE(Sachen74)

// (the solder pad: ares's setting, off by default; see the header)
static const bool sachen74_solder_pad = false;

static void sachen74_update(void)
{
	if (C.revision == SACHEN_74LS374N)
		S74->chrBank = (uint8_t)((S74->regs[4] & 1) << 2 | (S74->regs[6] & 3));
	else
		S74->chrBank = (uint8_t)(((S74->regs[2] & 1) << 3 | (S74->regs[4] & 1) << 2 | (S74->regs[6] & 3)) & 0x0f);
	S74->prgBank = S74->regs[5] & 3;
	S74->mirror = S74->regs[7] >> 1 & 3;
}

static void sachen74_power(void)
{
	for (int i = 0; i < 8; i++) S74->regs[i] = 0;
	sachen74_update();
}

static int32_t sachen74_prg_offset(uint16_t address)
{
	if (address < 0x8000) return -1;
	return (int32_t)((uint32_t)S74->prgBank << 15 | (address & 0x7fff));
}

static uint8_t sachen74_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x4100) return data;
	if (address < 0x8000)
	{
		if ((address & 0x4101) == 0x4101)
		{
			if (C.revision == SACHEN_74LS374N && sachen74_solder_pad)
				return (uint8_t)((data & ~0x07) | (S74->regs[S74->select] & 3) | 0x04);
			return (uint8_t)((data & ~0x07) | (S74->regs[S74->select] & 7));
		}
		return data;
	}
	return cart_prg_rom((uint32_t)sachen74_prg_offset(address));
}

static void sachen74_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x4100) return;
	if (address < 0x8000)
	{
		address &= 0x4101;
		if (address == 0x4100)
			S74->select = data & 7;
		else
		{
			// (ares sets the register by the solder pad, then again from D0-D2 alone)
			S74->regs[S74->select] = data & 7;
			sachen74_update();
		}
	}
}

static uint32_t sachen74_ciram(uint32_t address)
{
	switch (S74->mirror)
	{
	case 0:     // nametables 0 0 0 1 meant; ares's test is "address & 0", so always page 1
		address = 0x0400 | (address & 0x3ff);
		break;
	case 1:     // horizontal
		address = (address >> 1 & 0x0400) | (address & 0x3ff);
		break;
	case 2:     // vertical
		address = (address & 0x0400) | (address & 0x3ff);
		break;
	case 3:     // single screen
		address = address & 0x3ff;
		break;
	}
	return address;
}

static uint8_t sachen74_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(sachen74_ciram(address));
	return cart_chr_rom_read((uint32_t)S74->chrBank << 13 | (address & 0x1fff), data);
}

static void sachen74_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) ciram_write(sachen74_ciram(address), data);
}

static bool sachen74_is_register(uint16_t address, bool write)
{
	if (address < 0x4100 || address >= 0x8000) return false;
	return write || (address & 0x4101) == 0x4101;
}

static const NesBoardType sachen74 = {
	"Sachen 74LS374N", sachen74_power, NULL, sachen74_read_prg, sachen74_write_prg, sachen74_read_chr,
	sachen74_write_chr, NULL, NULL, sachen74_prg_offset, sachen74_is_register,
};

// ---- Sachen SA-0037, Tengen 800008 (unl-sachen-sa0037.cpp) ----

enum { SACHEN_SA0037, TENGEN_800008 };

typedef struct
{
	uint8_t programBank;    // 1 bit
	uint8_t characterBank;  // 3 bits
} Sa0037;
BOARD_STATE_CHECK(Sa0037);
#define SA BOARD_STATE(Sa0037)

static int32_t sa0037_prg_offset(uint16_t address)
{
	if (address < 0x8000) return -1;
	return (int32_t)((uint32_t)SA->programBank << 15 | (address & 0x7fff));
}

static uint8_t sa0037_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return data;
	return cart_prg_rom((uint32_t)sa0037_prg_offset(address));
}

static void sa0037_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return;
	SA->characterBank = data & 7;
	SA->programBank = data >> 3 & 1;
}

static uint8_t sa0037_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(ciram_soldered(address, C.vertical));
	return cart_chr_rom_read((uint32_t)SA->characterBank << 13 | (address & 0x1fff), data);
}

static void sa0037_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) ciram_write(ciram_soldered(address, C.vertical), data);
}

static const NesBoardType sa0037 = {
	"Sachen SA-0037", NULL, NULL, sa0037_read_prg, sa0037_write_prg, sa0037_read_chr, sa0037_write_chr, NULL, NULL,
	sa0037_prg_offset, NULL,
};

// ---- SC-127 (unl-sc127.cpp) ----

typedef struct
{
	uint8_t programBank[4];
	uint8_t characterBank[8];
	uint8_t mirror;         // 1 bit: 1 horizontal, 0 vertical
	uint8_t irqCounter;
	uint8_t irqEnable;      // 1 bit
	uint8_t irqDelay;
	uint8_t irqLine;        // 1 bit
	uint16_t characterAddress;
} Sc127;
BOARD_STATE_CHECK(Sc127);
#define SC BOARD_STATE(Sc127)

static void sc127_main(void)
{
	if (SC->irqDelay) SC->irqDelay--;
	nes_irq_line(SC->irqLine);
}

static int32_t sc127_prg_offset(uint16_t address)
{
	if (address < 0x8000) return -1;
	return (int32_t)((uint32_t)SC->programBank[address >> 13 & 3] << 13 | (address & 0x1fff));
}

static uint8_t sc127_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return data;
	if (address < 0x8000)
	{
		if (!cart_has_prg_ram()) return data;
		return cart_prg_ram_read(address & 0x1fff, data);
	}
	return cart_prg_rom((uint32_t)sc127_prg_offset(address));
}

static void sc127_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return;
	if (address < 0x8000)
	{
		cart_prg_ram_write(address & 0x1fff, data);
		return;
	}
	switch (address & 0xf007)
	{
	case 0x8000: case 0x8001: case 0x8002: case 0x8003:
		SC->programBank[address & 3] = data;
		break;
	case 0x9000: case 0x9001: case 0x9002: case 0x9003:
	case 0x9004: case 0x9005: case 0x9006: case 0x9007:
		SC->characterBank[address & 7] = data;
		break;
	case 0xc002:
		SC->irqEnable = 0;
		SC->irqLine = 0;
		break;
	case 0xc003: SC->irqEnable = 1; break;
	case 0xc005: SC->irqCounter = data; break;
	case 0xd001: SC->mirror = data & 1; break;
	}
}

static uint32_t sc127_ciram(uint32_t address) { return (address >> SC->mirror & 0x0400) | (address & 0x3ff); }

static uint8_t sc127_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(sc127_ciram(address));
	return cart_chr_rom_read((uint32_t)SC->characterBank[address >> 10 & 7] << 10 | (address & 0x3ff), data);
}

static void sc127_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) ciram_write(sc127_ciram(address), data);
}

// A12's rises, filtered as MMC3's (a rise within 6 CPU cycles of the last does not count)
static void sc127_ppu_address_bus(uint16_t address)
{
	address &= 0x3fff;
	if (!(SC->characterAddress & 0x1000) && (address & 0x1000))
	{
		if (SC->irqDelay == 0)
		{
			if (SC->irqEnable)
			{
				SC->irqCounter--;
				if (SC->irqCounter == 0)
				{
					SC->irqEnable = 0;
					SC->irqLine = 1;
				}
			}
		}
		SC->irqDelay = 6;
	}
	SC->characterAddress = address;
}

static void sc127_power(void)
{
	SC->programBank[3] = 0xff;
	SC->characterBank[0] = 0;
}

static const NesBoardType sc127 = {
	"SC-127", sc127_power, sc127_main, sc127_read_prg, sc127_write_prg, sc127_read_chr, sc127_write_chr,
	sc127_ppu_address_bus, NULL, sc127_prg_offset, NULL,
};

// ---- TXC 22211A/B/C (unl-txc.cpp, ic/txc05-00002-010.hpp, ic/jv001.hpp) ----

enum { TXC_22211A, TXC_22211B, TXC_22211C };

// TXC 05-00002-010 (mappers 36, 132, 173)
typedef struct
{
	bool overdown;          // io2 is an input or an output
	uint8_t i0, i1, io2, o3;    // 1 bit each
	uint8_t increment;      // 1 bit
	uint8_t invert;         // 1 bit
	uint8_t reg;            // 6 bits
	uint8_t in;             // 4 bits
	uint8_t out;            // 5 bits
} Txc05;

// JV001 (mappers 136, 172)
typedef struct
{
	uint8_t reg;            // 6 bits
	uint8_t invert;         // 1 bit
	uint8_t in;             // 4 bits
	uint8_t increment;      // 1 bit
	uint8_t out;            // 6 bits
} Jv001;

typedef struct { Txc05 txc; Jv001 jv001; } Txc;
BOARD_STATE_CHECK(Txc);
#define TXC BOARD_STATE(Txc)

static void txc05_write(Txc05 *t, uint16_t address, uint8_t data)
{
	switch (address & 0xe103)
	{
	case 0x4100:
		if (t->increment)
			t->reg = (uint8_t)((t->reg & 0x30) | ((t->reg + 1) & 0x0f));
		else
			t->reg = (uint8_t)((t->reg & 0x30) | ((t->in ^ (t->invert ? 0x0f : 0)) & 0x0f));
		return;
	case 0x4101:
		t->invert = data & 1;
		if (t->overdown)
			t->o3 = (uint8_t)((t->invert ? t->io2 : t->i0) | (data >> 5 & 1));
		else
		{
			t->io2 = t->invert ? t->i1 : t->i0;
			t->o3 = (uint8_t)(t->io2 | (data >> 5 & 1));
		}
		return;
	case 0x4102:
		t->reg = (uint8_t)((t->reg & 0x0f) | (data & 0x30));
		t->in = (uint8_t)((t->in & 0x08) | (data & 0x07));
		t->in ^= (uint8_t)(t->invert << 3);
		return;
	case 0x4103:
		t->increment = data & 1;
		return;
	default:
		t->out = (uint8_t)((t->out & 0x10) | (t->reg & 0x0f));
		t->out = (uint8_t)((t->out & 0x0f) | (((t->reg >> 4 & 1) ^ t->invert) << 4));
		return;
	}
}

static void jv001_write(Jv001 *j, uint16_t address, uint8_t data)
{
	switch (address & 0xe103)
	{
	case 0x4100:
		if (j->increment)
			j->reg = (uint8_t)((j->reg & 0x30) | ((j->reg + 1) & 0x0f));
		else
			j->reg = (uint8_t)((j->reg & 0x30) | ((j->in ^ (j->invert ? 0x0f : 0)) & 0x0f));
		return;
	case 0x4101:
		j->invert = data & 1;
		return;
	case 0x4102:
		j->reg = (uint8_t)((j->reg & 0x0f) | (data & 0x30));
		j->in = data & 0x0f;
		return;
	case 0x4103:
		j->increment = data & 1;
		return;
	default:
		j->out = (uint8_t)((j->out & 0x30) | (j->reg & 0x0f));
		j->out = (uint8_t)((j->out & 0x0f) | (((j->reg >> 4 & 3) ^ (j->invert ? 3 : 0)) << 4));
		return;
	}
}

static uint8_t reverse8(uint8_t x)
{
	x = (uint8_t)((x & 0xaa) >> 1 | (x & 0x55) << 1);
	x = (uint8_t)((x & 0xcc) >> 2 | (x & 0x33) << 2);
	return (uint8_t)((x & 0xf0) >> 4 | (x & 0x0f) << 4);
}

static bool txc_is_register(uint16_t address, bool write)
{
	return (address & 0xe100) == 0x4100 || (write && address >= 0x8000);
}

// TXC-22211A and C (TXC_22211AC)
static void txc_ac_power(void)
{
	memset(&TXC->txc, 0, sizeof TXC->txc);
	TXC->txc.overdown = false;
	TXC->txc.i0 = 1;
	TXC->txc.i1 = 0;
}

static int32_t txc_ac_prg_offset(uint16_t address)
{
	if (address < 0x8000) return -1;
	if (C.revision == TXC_22211A)
		return (int32_t)((uint32_t)(TXC->txc.out >> 2 & 1) << 15 | (address & 0x7fff));
	return address;
}

static uint8_t txc_ac_read_prg(uint16_t address, uint8_t data)
{
	if ((address & 0xe100) == 0x4100)
	{
		data &= 0xf0;
		data = (uint8_t)((data & ~0x07) | (TXC->txc.reg & 0x07));
		data = (uint8_t)((data & ~0x08) | (TXC->txc.reg >> 4 & 1) << 3);
		return data;
	}
	if (address < 0x8000) return data;
	return cart_prg_rom((uint32_t)txc_ac_prg_offset(address));
}

static void txc_ac_write_prg(uint16_t address, uint8_t data)
{
	const uint8_t value = (uint8_t)((data >> 3 & 1) << 4 | (data & 7));
	if ((address & 0xe100) == 0x4100)
		txc05_write(&TXC->txc, address, value);
	if (address < 0x8000) return;
	txc05_write(&TXC->txc, address, value);
}

static uint8_t txc_ac_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(address & 0x7ff);
	uint32_t a;
	if (C.revision == TXC_22211A)
		a = (uint32_t)(TXC->txc.out & 3) << 13 | (address & 0x1fff);
	else
		a = (uint32_t)(TXC->txc.out >> 1 & 1) << 15 | (uint32_t)TXC->txc.o3 << 14 | (uint32_t)(TXC->txc.out & 1) << 13
			| (address & 0x1fff);
	return cart_chr_rom_read(a, data);
}

static void txc_write_chr_ciram(uint16_t address, uint8_t data)
{
	if (address & 0x2000) ciram_write(address & 0x7ff, data);
}

static const NesBoardType txc_ac = {
	"TXC 22211A/C", txc_ac_power, NULL, txc_ac_read_prg, txc_ac_write_prg, txc_ac_read_chr, txc_write_chr_ciram,
	NULL, NULL, txc_ac_prg_offset, txc_is_register,
};

// TXC-22211B (JV001, its data lines reversed)
static void txc_b_power(void) { memset(&TXC->jv001, 0, sizeof TXC->jv001); }

static int32_t txc_b_prg_offset(uint16_t address) { return address < 0x8000 ? -1 : (int32_t)(address & 0x7fff); }

static uint8_t txc_b_read_prg(uint16_t address, uint8_t data)
{
	if ((address & 0xe100) == 0x4100)
	{
		uint8_t v = (uint8_t)(((TXC->jv001.reg >> 4 & 3) ^ (TXC->jv001.invert ? 3 : 0)) << 4);
		v |= TXC->jv001.reg & 0x0f;
		return (uint8_t)((data & 0xc0) | reverse8(v) >> 2);
	}
	if (address < 0x8000) return data;
	return cart_prg_rom(address & 0x7fff);
}

static void txc_b_write_prg(uint16_t address, uint8_t data)
{
	if ((address & 0xe100) == 0x4100)
	{
		jv001_write(&TXC->jv001, address, (uint8_t)(reverse8(data) >> 2));
		return;
	}
	if (address < 0x8000) return;
	jv001_write(&TXC->jv001, address, (uint8_t)(reverse8(data) >> 2));
}

static uint32_t txc_b_ciram(uint32_t address)
{
	return (address >> !TXC->jv001.invert & 0x0400) | (address & 0x3ff);
}

static uint8_t txc_b_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(txc_b_ciram(address));
	return cart_chr_rom_read((uint32_t)(TXC->jv001.out & 3) << 13 | (address & 0x1fff), data);
}

static void txc_b_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) ciram_write(txc_b_ciram(address), data);
}

static const NesBoardType txc_b = {
	"TXC 22211B", txc_b_power, NULL, txc_b_read_prg, txc_b_write_prg, txc_b_read_chr, txc_b_write_chr, NULL, NULL,
	txc_b_prg_offset, txc_is_register,
};

// ---- the names (each class's create()) ----

bool boards_homebrew_create(const char *id)
{
	static const struct { const char *id; const NesBoardType *type; int revision; } names[] = {
		{ "UNROM-512", &unrom512, 0 },
		{ "GTROM", &gtrom, 0 },
		{ "ACTION53", &action53, 0 },
		{ "INL-NSF", &inlnsf, 0 },
		{ "CAMERICA-BF9093", &camerica, CAMERICA_BF9093 }, { "CAMERICA-BF9096", &camerica, CAMERICA_BF9096 },
		{ "CAMERICA-BF9096A", &camerica, CAMERICA_BF9096A }, { "CAMERICA-BF9097", &camerica, CAMERICA_BF9097 },
		{ "AVE-NINA-001", &nina001, 0 },
		{ "AVE-NINA-03", &nina06, AVE_NINA_03 }, { "AVE-NINA-06", &nina06, AVE_NINA_06 },
		{ "MAGICFLOOR", &magicfloor, 0 },
		{ "MLT-ACTION52", &action52, 0 },
		{ "UNL-BMC-32", &bmc, BMC_32 }, { "UNL-BMC-128", &bmc, BMC_128 },
		{ "UNL-JY-COMPANY-A", &jycompany, JY_TYPE_A }, { "UNL-JY-COMPANY-B", &jycompany, JY_TYPE_B },
		{ "UNL-JY-COMPANY-C", &jycompany, JY_TYPE_C },
		{ "UNL-Sachen-74LS374N", &sachen74, SACHEN_74LS374N },
		{ "UNL-Sachen-74LS374NA", &sachen74, SACHEN_74LS374NA },
		{ "TENGEN-800008", &sa0037, TENGEN_800008 }, { "UNL-SA-0037", &sa0037, SACHEN_SA0037 },
		{ "UNL-SC-127", &sc127, 0 },
		{ "UNL-22211", &txc_ac, TXC_22211A }, { "TXC-22211A", &txc_ac, TXC_22211A },
		{ "TXC-22211B", &txc_b, TXC_22211B }, { "TXC-22211C", &txc_ac, TXC_22211C },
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
