/*
 * Cartridge boards for nesref, ported to C from ares (commit 99a40a4), ares/fc/cartridge/board/: hvc-sxrom.cpp
 * (MMC1: every SxROM, the SOROM/SUROM/SXROM PRG-RAM banks and SUROM/SXROM's 256 KB outer bank, SNROM's RAM
 * disable), hvc-cnrom.cpp (CNROM, CNROM with the security diodes, CPROM), hvc-axrom.cpp, hvc-bnrom.cpp,
 * hvc-gxrom.cpp (GNROM, MHROM), hvc-pxrom.cpp (MMC2), hvc-fxrom.cpp (MMC4) and colordreams-74x377.cpp. See board.h
 * for how a board of ares's becomes C, and nes.h for ares's licence.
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
 * What differs from ares: nothing in behaviour. (ares's PxROM and FxROM read PRG-RAM without checking it is
 * there; here a board without it reads the open bus.)
 */
#include "board.h"

static uint8_t soldered_read_chr_banked(uint32_t chrAddress, uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(ciram_soldered(address, C.vertical));
	return cart_chr_read(chrAddress, data);
}

static void soldered_write_chr_banked(uint32_t chrAddress, uint16_t address, uint8_t data)
{
	if (address & 0x2000) { ciram_write(ciram_soldered(address, C.vertical), data); return; }
	cart_chr_write(chrAddress, data);
}

// ---- SxROM: MMC1 (hvc-sxrom.cpp) ----

enum { SAROM, SBROM, SCROM, SC1ROM, SEROM, SFROM, SFEXPROM, SGROM, SHROM, SH1ROM, SIROM, SJROM, SKROM, SLROM, SL1ROM,
	SL2ROM, SL3ROM, SLRROM, SMROM, SNROM, SOROM, SUROM, SXROM };
enum { MMC1, MMC1A, MMC1B1, MMC1B2, MMC1B3, MMC1C };

typedef struct
{
	uint8_t chipRevision;
	uint8_t writeDelay, shiftCount;
	uint8_t shiftValue;             // 5 bits
	uint8_t mirrorMode;             // 2 bits
	uint8_t programMode, programSize, characterMode;
	uint8_t characterBank[2];       // 5 bits
	uint8_t programBank;            // 4 bits
	uint8_t ramDisable;
} SxRom;
BOARD_STATE_CHECK(SxRom);
#define SX BOARD_STATE(SxRom)

static void sxrom_main(void)
{
	if (SX->writeDelay) SX->writeDelay--;
}

static int32_t sxrom_prg_offset(uint16_t address)
{
	const uint8_t region = (address & 0x4000) != 0;
	uint8_t bank = (uint8_t)(((SX->programBank & ~1) | region) & 0x1f);
	if (SX->programSize == 1)
	{
		bank = region == 0 ? 0x0 : 0xf;
		if (region != SX->programMode) bank = SX->programBank;
	}
	if (C.revision == SXROM)
		bank = (uint8_t)((bank & ~0x10) | (SX->characterBank[0] & 0x10));
	return (int32_t)((uint32_t)bank << 14 | (address & 0x3fff));
}

static uint32_t sxrom_prg_ram_address(uint16_t address)
{
	uint32_t bank = 0;
	if (C.revision == SOROM) bank = SX->characterBank[0] >> 3 & 1;
	if (C.revision == SUROM) bank = SX->characterBank[0] >> 2 & 3;
	if (C.revision == SXROM) bank = SX->characterBank[0] >> 2 & 3;
	return bank << 13 | (address & 0x1fff);
}

static uint32_t sxrom_chr_address(uint16_t address)
{
	const uint8_t region = (address & 0x1000) != 0;
	uint8_t bank = SX->characterBank[region];
	if (SX->characterMode == 0) bank = (uint8_t)(((SX->characterBank[0] & ~1) | region) & 0x1f);
	return (uint32_t)bank << 12 | (address & 0x0fff);
}

static uint32_t sxrom_ciram(uint16_t address)
{
	switch (SX->mirrorMode)
	{
	case 0: return 0x0000 | (address & 0x03ff);
	case 1: return 0x0400 | (address & 0x03ff);
	case 2: return (address >> 0 & 0x0400) | (address & 0x03ff);
	default: return (address >> 1 & 0x0400) | (address & 0x03ff);
	}
}

static uint8_t sxrom_read_prg(uint16_t address, uint8_t data)
{
	if ((address & 0xe000) == 0x6000)
	{
		if (C.revision == SNROM && (SX->characterBank[0] & 0x10)) return data;
		if (!cart_has_prg_ram() || SX->ramDisable) return 0x00;
		return cart_prg_ram_read(sxrom_prg_ram_address(address), data);
	}
	if (address & 0x8000)
		return cart_prg_rom((uint32_t)sxrom_prg_offset(address));
	return data;
}

static void sxrom_write_io(uint16_t address, uint8_t data)
{
	if (SX->writeDelay) return;
	SX->writeDelay = 2;
	if (data & 0x80)
	{
		SX->shiftCount = 0;
		SX->programSize = 1;
		SX->programMode = 1;
		return;
	}
	SX->shiftValue = (uint8_t)(((data & 1) << 4 | SX->shiftValue >> 1) & 0x1f);
	if (++SX->shiftCount == 5)
	{
		SX->shiftCount = 0;
		const uint8_t v = SX->shiftValue;
		switch (address >> 13 & 3)
		{
		case 0:
			SX->mirrorMode = v & 3;
			SX->programMode = v >> 2 & 1;
			SX->programSize = v >> 3 & 1;
			SX->characterMode = v >> 4 & 1;
			break;
		case 1: SX->characterBank[0] = v & 0x1f; break;
		case 2: SX->characterBank[1] = v & 0x1f; break;
		case 3:
			SX->programBank = v & 0x0f;
			if (SX->chipRevision > MMC1A) SX->ramDisable = v >> 4 & 1;
			break;
		}
	}
}

static void sxrom_write_prg(uint16_t address, uint8_t data)
{
	if ((address & 0xe000) == 0x6000)
	{
		if (C.revision == SNROM && (SX->characterBank[0] & 0x10)) return;
		if (!cart_has_prg_ram() || SX->ramDisable) return;
		cart_prg_ram_write(sxrom_prg_ram_address(address), data);
		return;
	}
	if (address & 0x8000)
		sxrom_write_io(address, data);
}

static uint8_t sxrom_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(sxrom_ciram(address));
	return cart_chr_read(sxrom_chr_address(address), data);
}

static void sxrom_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) { ciram_write(sxrom_ciram(address), data); return; }
	cart_chr_write(sxrom_chr_address(address), data);
}

static void sxrom_power(void)
{
	uint8_t chip = MMC1B2;
	if (!strcmp(C.chip, "MMC1")) chip = MMC1;
	if (!strcmp(C.chip, "MMC1A")) chip = MMC1A;
	if (!strcmp(C.chip, "MMC1B1")) chip = MMC1B1;
	if (!strcmp(C.chip, "MMC1B3")) chip = MMC1B3;
	if (!strcmp(C.chip, "MMC1C")) chip = MMC1C;
	SX->chipRevision = chip;
	SX->programMode = 1;
	SX->programSize = 1;
	SX->characterBank[1] = 1;
}

static const NesBoardType sxrom = {
	"MMC1", sxrom_power, sxrom_main, sxrom_read_prg, sxrom_write_prg, sxrom_read_chr, sxrom_write_chr, NULL, NULL,
	sxrom_prg_offset, NULL,
};

// ---- CNROM, CNROM with the security diodes, CPROM (hvc-cnrom.cpp) ----

enum { CNROM, CNROMS, CPROM };
typedef struct { uint8_t characterBank, characterEnable; } CnRom;
BOARD_STATE_CHECK(CnRom);
#define CN BOARD_STATE(CnRom)

static int32_t cnrom_prg_offset(uint16_t address) { return address & 0x7fff; }

static uint8_t cnrom_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return data;
	if (address < 0x8000) return cart_prg_ram_read(address, data);
	return cart_prg_rom(address & 0x7fff);
}

static void cnrom_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return;
	if (address < 0x8000) { cart_prg_ram_write(address, data); return; }
	CN->characterBank = data & cart_prg_rom(address & 0x7fff) & 3;
	CN->characterEnable = data == C.chipKey;
}

static uint8_t cnrom_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read(ciram_soldered(address, C.vertical));
	if (C.revision == CPROM)
	{
		const uint32_t bank = address < 0x1000 ? 0 : CN->characterBank;
		return cart_chr_ram_read(bank << 12 | (address & 0x0fff), data);
	}
	if (C.revision == CNROMS)
	{
		if (!CN->characterEnable) return 0xff;
		return cart_chr_rom_read(address & 0x1fff, data);
	}
	return cart_chr_rom_read((uint32_t)CN->characterBank << 13 | (address & 0x1fff), data);
}

static void cnrom_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) { ciram_write(ciram_soldered(address, C.vertical), data); return; }
	if (C.revision == CPROM)
	{
		const uint32_t bank = address < 0x1000 ? 0 : CN->characterBank;
		cart_chr_ram_write(bank << 12 | (address & 0x0fff), data);
	}
}

static const NesBoardType cnrom = {
	"CNROM", NULL, NULL, cnrom_read_prg, cnrom_write_prg, cnrom_read_chr, cnrom_write_chr, NULL, NULL,
	cnrom_prg_offset, NULL,
};

// ---- AxROM (hvc-axrom.cpp) ----

typedef struct { uint8_t programBank, mirror; } AxRom;
BOARD_STATE_CHECK(AxRom);
#define AX BOARD_STATE(AxRom)

static int32_t axrom_prg_offset(uint16_t address) { return (int32_t)((uint32_t)AX->programBank << 15 | (address & 0x7fff)); }

static uint8_t axrom_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return data;
	return cart_prg_rom((uint32_t)axrom_prg_offset(address));
}

static void axrom_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return;
	AX->programBank = data & 0x0f;
	AX->mirror = data >> 4 & 1;
}

static uint8_t axrom_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read((uint32_t)AX->mirror << 10 | (address & 0x3ff));
	return cart_chr_read(address, data);
}

static void axrom_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) { ciram_write((uint32_t)AX->mirror << 10 | (address & 0x3ff), data); return; }
	cart_chr_write(address, data);
}

static void axrom_power(void) { AX->programBank = 0x0f; }

static const NesBoardType axrom = {
	"AxROM", axrom_power, NULL, axrom_read_prg, axrom_write_prg, axrom_read_chr, axrom_write_chr, NULL, NULL,
	axrom_prg_offset, NULL,
};

// ---- BNROM (hvc-bnrom.cpp) ----

typedef struct { uint8_t programBank; } BnRom;
BOARD_STATE_CHECK(BnRom);
#define BN BOARD_STATE(BnRom)

static int32_t bnrom_prg_offset(uint16_t address) { return (int32_t)((uint32_t)BN->programBank << 15 | (address & 0x7fff)); }

static uint8_t bnrom_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return data;
	return cart_prg_rom((uint32_t)bnrom_prg_offset(address));
}

static void bnrom_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return;
	BN->programBank = data;
}

static uint8_t plain_read_chr(uint16_t address, uint8_t data) { return soldered_read_chr_banked(address, address, data); }
static void plain_write_chr(uint16_t address, uint8_t data) { soldered_write_chr_banked(address, address, data); }

static const NesBoardType bnrom = {
	"BNROM", NULL, NULL, bnrom_read_prg, bnrom_write_prg, plain_read_chr, plain_write_chr, NULL, NULL,
	bnrom_prg_offset, NULL,
};

// ---- GxROM: GNROM, MHROM (hvc-gxrom.cpp); Color Dreams (colordreams-74x377.cpp) ----

typedef struct { uint8_t programBank, characterBank; } GxRom;
BOARD_STATE_CHECK(GxRom);
#define GX BOARD_STATE(GxRom)

static int32_t gxrom_prg_offset(uint16_t address) { return (int32_t)((uint32_t)GX->programBank << 15 | (address & 0x7fff)); }

static uint8_t gxrom_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return data;
	return cart_prg_rom((uint32_t)gxrom_prg_offset(address));
}

static void gxrom_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return;
	GX->characterBank = data & 3;
	GX->programBank = data >> 4 & 3;
}

static void colordreams_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x8000) return;
	GX->programBank = data & 3;
	GX->characterBank = data >> 4 & 0x0f;
}

static uint8_t gxrom_read_chr(uint16_t address, uint8_t data)
{
	return soldered_read_chr_banked((uint32_t)GX->characterBank << 13 | (address & 0x1fff), address, data);
}

static void gxrom_write_chr(uint16_t address, uint8_t data)
{
	soldered_write_chr_banked((uint32_t)GX->characterBank << 13 | (address & 0x1fff), address, data);
}

static const NesBoardType gxrom = {
	"GxROM", NULL, NULL, gxrom_read_prg, gxrom_write_prg, gxrom_read_chr, gxrom_write_chr, NULL, NULL,
	gxrom_prg_offset, NULL,
};

static const NesBoardType colordreams = {
	"Color Dreams", NULL, NULL, gxrom_read_prg, colordreams_write_prg, gxrom_read_chr, gxrom_write_chr, NULL,
	NULL, gxrom_prg_offset, NULL,
};

// ---- PxROM: MMC2 (hvc-pxrom.cpp); FxROM: MMC4 (hvc-fxrom.cpp) ----

typedef struct
{
	uint8_t programBank;            // 4 bits
	uint8_t characterBank[2][2];    // 5 bits
	uint8_t mirror;
	uint8_t latch[2];
} PxRom;
BOARD_STATE_CHECK(PxRom);
#define PX BOARD_STATE(PxRom)

static int32_t pxrom_prg_offset(uint16_t address)
{
	uint32_t bank = 0;
	switch (address & 0xe000)
	{
	case 0x8000: bank = PX->programBank; break;
	case 0xa000: bank = 0xd; break;
	case 0xc000: bank = 0xe; break;
	case 0xe000: bank = 0xf; break;
	}
	return (int32_t)(bank << 13 | (address & 0x1fff));
}

static int32_t fxrom_prg_offset(uint16_t address)
{
	const uint32_t bank = address < 0xc000 ? PX->programBank : 0xf;
	return (int32_t)(bank << 14 | (address & 0x3fff));
}

static uint8_t pxrom_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return data;
	if (address < 0x8000) return cart_prg_ram_read(address & 0x1fff, data);
	return cart_prg_rom((uint32_t)C.type->prg_offset(address));
}

static void pxrom_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return;
	if (address < 0x8000) { cart_prg_ram_write(address & 0x1fff, data); return; }
	switch (address & 0xf000)
	{
	case 0xa000: PX->programBank = data & 0x0f; break;
	case 0xb000: PX->characterBank[0][0] = data & 0x1f; break;
	case 0xc000: PX->characterBank[0][1] = data & 0x1f; break;
	case 0xd000: PX->characterBank[1][0] = data & 0x1f; break;
	case 0xe000: PX->characterBank[1][1] = data & 0x1f; break;
	case 0xf000: PX->mirror = data & 1; break;
	}
}

// the CHR bank of the half an address is in, then the latch its tile sets ($FD8-$FDF, $FE8-$FEF)
static uint32_t pxrom_chr_address(uint16_t address)
{
	const uint8_t region = (address & 0x1000) != 0;
	const uint8_t bank = PX->characterBank[region][PX->latch[region]];
	if ((address & 0x0ff8) == 0x0fd8) PX->latch[region] = 0;
	if ((address & 0x0ff8) == 0x0fe8) PX->latch[region] = 1;
	return (uint32_t)bank << 12 | (address & 0x0fff);
}

static uint8_t pxrom_read_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) return ciram_read((address >> PX->mirror & 0x0400) | (address & 0x3ff));
	return cart_chr_read(pxrom_chr_address(address), data);
}

static void pxrom_write_chr(uint16_t address, uint8_t data)
{
	if (address & 0x2000) { ciram_write((address >> PX->mirror & 0x0400) | (address & 0x3ff), data); return; }
	cart_chr_write(pxrom_chr_address(address), data);
}

static const NesBoardType pxrom = {
	"MMC2", NULL, NULL, pxrom_read_prg, pxrom_write_prg, pxrom_read_chr, pxrom_write_chr, NULL, NULL,
	pxrom_prg_offset, NULL,
};

static const NesBoardType fxrom = {
	"MMC4", NULL, NULL, pxrom_read_prg, pxrom_write_prg, pxrom_read_chr, pxrom_write_chr, NULL, NULL,
	fxrom_prg_offset, NULL,
};

// ---- the names ----

bool boards_nintendo_create(const char *id)
{
	static const struct { const char *id; const NesBoardType *type; int revision; } names[] = {
		{ "HVC-SAROM", &sxrom, SAROM }, { "HVC-SBROM", &sxrom, SBROM }, { "HVC-SCROM", &sxrom, SCROM },
		{ "HVC-SC1ROM", &sxrom, SC1ROM }, { "HVC-SEROM", &sxrom, SEROM }, { "HVC-SFROM", &sxrom, SFROM },
		{ "HVC-SFEXPROM", &sxrom, SFEXPROM }, { "HVC-SGROM", &sxrom, SGROM }, { "HVC-SHROM", &sxrom, SHROM },
		{ "HVC-SH1ROM", &sxrom, SH1ROM }, { "HVC-SIROM", &sxrom, SIROM }, { "HVC-SJROM", &sxrom, SJROM },
		{ "HVC-SKROM", &sxrom, SKROM }, { "HVC-SLROM", &sxrom, SKROM }, { "HVC-SL1ROM", &sxrom, SL1ROM },
		{ "HVC-SL2ROM", &sxrom, SL2ROM }, { "HVC-SL3ROM", &sxrom, SL3ROM }, { "HVC-SLRROM", &sxrom, SLRROM },
		{ "HVC-SMROM", &sxrom, SMROM }, { "HVC-SNROM", &sxrom, SNROM }, { "HVC-SOROM", &sxrom, SOROM },
		{ "HVC-SUROM", &sxrom, SUROM }, { "HVC-SXROM", &sxrom, SXROM },
		{ "HVC-CNROM", &cnrom, CNROM }, { "HVC-CNROM-SEC", &cnrom, CNROMS }, { "HVC-CPROM", &cnrom, CPROM },
		{ "HVC-AMROM", &axrom, 0 }, { "HVC-ANROM", &axrom, 1 }, { "HVC-AN1ROM", &axrom, 2 },
		{ "HVC-AOROM", &axrom, 3 },
		{ "HVC-BNROM", &bnrom, 0 },
		{ "HVC-GNROM", &gxrom, 0 }, { "HVC-MHROM", &gxrom, 1 },
		{ "COLORDREAMS-74*377", &colordreams, 0 },
		{ "HVC-PEEOROM", &pxrom, 0 }, { "HVC-PNROM", &pxrom, 1 },
		{ "HVC-FJROM", &fxrom, 0 }, { "HVC-FKROM", &fxrom, 1 },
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
