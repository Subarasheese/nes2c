/*
 * The NES's cartridge for nesref: choosing the board (ares's mia: the database, the iNES and NES 2.0 header), the
 * cartridge's memories, the calls to the board (ares's Cartridge), and the boards NROM, UxROM, TxROM (MMC3, all
 * its revisions) and HKROM (MMC6). Ported to C from ares (commit 99a40a4): mia/medium/famicom.cpp (analyze,
 * analyzeINES), ares/fc/cartridge/cartridge.cpp, ares/fc/cartridge/board/hvc-nrom.cpp, hvc-uxrom.cpp,
 * hvc-txrom.cpp, hvc-hkrom.cpp. The other boards are in boards_*.c (board.h). See nes.h for ares's licence.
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
 * - UxROM's bus conflict (the value a write to $8000-$FFFF puts on the bus is ANDed with the ROM's byte there, as
 *   on the UNROM and UOROM boards; ares takes the CPU's value); NES 2.0 submapper 1 (no bus conflicts) has none.
 * - The dumps of this project (rom/, headerless) are known by their SHA-1 first (the table below).
 * - An iNES 1.0 header on mapper 0, or with the battery bit on a board mia gives no PRG-RAM, gets 8 KB of it
 *   (test programs write their results at $6000); a mapper mia does not know is refused, not taken as NROM;
 *   NES 2.0's mapper 78 submapper 3 is IREM-IF-12 (Holy Diver's wiring; mia takes every 78 as JALECO-JF-16).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "board.h"

_Static_assert(sizeof(((NesCart *)0)->state) >= 4096, "board state");

// ---- SHA-1 (FIPS 180-1) and SHA-256 (FIPS 180-2), to know a dump ----

static uint32_t rol(uint32_t x, int n) { return x << n | x >> (32 - n); }
static uint32_t ror(uint32_t x, int n) { return x >> n | x << (32 - n); }

// the message's 64-byte blocks, padded (a 1 bit, zeros, the length in bits, big-endian)
static void block_words(const uint8_t *data, size_t size, size_t block, size_t total, uint32_t w[16])
{
	const uint64_t bits = (uint64_t)size * 8;
	for (int i = 0; i < 64; i++)
	{
		const size_t at = block + (size_t)i;
		uint8_t byte;
		if (at < size)
			byte = data[at];
		else if (at == size)
			byte = 0x80;
		else if (at >= total - 8)
			byte = (uint8_t)(bits >> (8 * (total - 1 - at)));
		else
			byte = 0;
		if (i % 4 == 0)
			w[i / 4] = 0;
		w[i / 4] |= (uint32_t)byte << (24 - 8 * (i % 4));
	}
}

static void sha1(const uint8_t *data, size_t size, uint8_t out[20])
{
	uint32_t h[5] = { 0x67452301, 0xefcdab89, 0x98badcfe, 0x10325476, 0xc3d2e1f0 };
	const size_t total = ((size + 8) / 64 + 1) * 64;
	for (size_t block = 0; block < total; block += 64)
	{
		uint32_t w[80];
		block_words(data, size, block, total, w);
		for (int i = 16; i < 80; i++)
			w[i] = rol(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
		uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4];
		for (int i = 0; i < 80; i++)
		{
			uint32_t f, k;
			if (i < 20) f = (b & c) | (~b & d), k = 0x5a827999;
			else if (i < 40) f = b ^ c ^ d, k = 0x6ed9eba1;
			else if (i < 60) f = (b & c) | (b & d) | (c & d), k = 0x8f1bbcdc;
			else f = b ^ c ^ d, k = 0xca62c1d6;
			const uint32_t t = rol(a, 5) + f + e + k + w[i];
			e = d, d = c, c = rol(b, 30), b = a, a = t;
		}
		h[0] += a, h[1] += b, h[2] += c, h[3] += d, h[4] += e;
	}
	for (int i = 0; i < 20; i++)
		out[i] = (uint8_t)(h[i / 4] >> (24 - 8 * (i % 4)));
}

static void sha256(const uint8_t *data, size_t size, uint8_t out[32])
{
	static const uint32_t k[64] = {
		0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
		0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
		0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
		0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
		0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
		0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
		0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
		0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
	};
	uint32_t h[8] = { 0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab,
		0x5be0cd19 };
	const size_t total = ((size + 8) / 64 + 1) * 64;
	for (size_t block = 0; block < total; block += 64)
	{
		uint32_t w[64];
		block_words(data, size, block, total, w);
		for (int i = 16; i < 64; i++)
		{
			const uint32_t s0 = ror(w[i - 15], 7) ^ ror(w[i - 15], 18) ^ (w[i - 15] >> 3);
			const uint32_t s1 = ror(w[i - 2], 17) ^ ror(w[i - 2], 19) ^ (w[i - 2] >> 10);
			w[i] = w[i - 16] + s0 + w[i - 7] + s1;
		}
		uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], hh = h[7];
		for (int i = 0; i < 64; i++)
		{
			const uint32_t t1 = hh + (ror(e, 6) ^ ror(e, 11) ^ ror(e, 25)) + ((e & f) ^ (~e & g)) + k[i] + w[i];
			const uint32_t t2 = (ror(a, 2) ^ ror(a, 13) ^ ror(a, 22)) + ((a & b) ^ (a & c) ^ (b & c));
			hh = g, g = f, f = e, e = d + t1, d = c, c = b, b = a, a = t1 + t2;
		}
		h[0] += a, h[1] += b, h[2] += c, h[3] += d, h[4] += e, h[5] += f, h[6] += g, h[7] += hh;
	}
	for (int i = 0; i < 32; i++)
		out[i] = (uint8_t)(h[i / 4] >> (24 - 8 * (i % 4)));
}

static void hex_digest(const uint8_t *digest, int bytes, char *text)
{
	for (int i = 0; i < bytes; i++)
		snprintf(text + 2 * i, 3, "%02x", digest[i]);
}

// ---- the manifest: what mia gives the board (the database's entry, or what the header says) ----

typedef struct
{
	const char *sha256, *name, *board, *chip;
	uint8_t key, a0, a1, va10;
	const char *mirror;
	uint32_t prg, chr, prgRam, chrRam;
	uint8_t battery;
	uint32_t eeprom, option;
} Manifest;

// ares's cartridge database (mia/Database/Famicom.bml), by the SHA-256 of the dump without a header
static const Manifest database[] = {
#include "famicom_db.inc"
};

// the dumps of this project (rom/, headerless), by their SHA-1: their facts checked against NesCartDB
static const struct { const char *sha1; Manifest m; } known[] = {
	{ "facee9c577a5262dbe33ac4930bb0b58c8c037f7", { "", "Super Mario Bros. (World)", "HVC-NROM-256", "", 0, 0, 0, 0,
		"vertical", 0x8000, 0x2000, 0, 0, 0, 0, 0 } },
	{ "ba8d9227a0d02b62ee6cb9e691fa5a5134c303a8", { "", "Excitebike (Japan, USA)", "HVC-NROM-128", "", 0, 0, 0, 0,
		"vertical", 0x4000, 0x2000, 0, 0, 0, 0, 0 } },
	{ "6047e52929dfe8ed4708d325766ccb8d3d583c7d", { "", "Mega Man (USA)", "HVC-UNROM", "", 0, 0, 0, 0, "vertical",
		0x20000, 0, 0, 0x2000, 0, 0, 0 } },
	{ "ee09b857c90916edd92a20c463485a610b0a76fd", { "", "Castlevania (USA)", "HVC-UNROM", "", 0, 0, 0, 0,
		"vertical", 0x20000, 0, 0, 0x2000, 0, 0, 0 } },
	{ "979494e7869ac7ab4815fdbd1dc99f893f713fbf", { "", "Contra (USA)", "HVC-UNROM", "", 0, 0, 0, 0, "vertical",
		0x20000, 0, 0, 0x2000, 0, 0, 0 } },
	{ "bb894d104c796f69ba16587eb66c0275f5c2fc02", { "", "Super Mario Bros. 3 (USA) (Rev 1)", "HVC-TSROM", "MMC3B",
		0, 0, 0, 0, "", 0x40000, 0x20000, 0x2000, 0, 0, 0, 0 } },
};

static uint32_t nes2_rom_size(uint8_t lsb, uint8_t msb, uint32_t multiplier)
{
	if (msb == 0xf)
		return (uint32_t)(1u << (lsb >> 2)) * ((lsb & 3) * 2 + 1);
	return (uint32_t)(msb << 8 | lsb) * multiplier;
}

// mia's analyzeINES: the board an iNES mapper number names. False: a mapper ares has no board for.
static bool ines_manifest(const uint8_t *data, Manifest *m, int *mapperOut, int *submapperOut)
{
	static char mirrorText[12];
	int mapper = (data[7] >> 4) << 4 | (data[6] >> 4);
	const int mirror = ((data[6] & 0x08) >> 2) | (data[6] & 0x01);
	uint32_t prgrom = data[4] * 0x4000u, chrrom = data[5] * 0x2000u;
	uint32_t prgram = 0, prgnvram = 0, chrram = chrrom == 0 ? 8192 : 0, chrnvram = 0;
	int submapper = 0;
	const bool battery = (data[6] & 0x02) != 0;
	bool eepromMapper = false, externalEEPROM = false;
	const bool iNes2 = (data[7] & 0xc) == 0x8;
	if (iNes2)
	{
		mapper |= (data[8] & 0xf) << 8;
		submapper = data[8] >> 4;
		prgrom = nes2_rom_size(data[4], data[9] & 0xf, 0x4000);
		chrrom = nes2_rom_size(data[5], data[9] >> 4, 0x2000);
		prgram = (data[10] & 0xf) ? 64u << (data[10] & 0xf) : 0;
		prgnvram = (data[10] >> 4) ? 64u << (data[10] >> 4) : 0;
		chrram = (data[11] & 0xf) ? 64u << (data[11] & 0xf) : 0;
		chrnvram = (data[11] >> 4) ? 64u << (data[11] >> 4) : 0;
	}
	*mapperOut = mapper;
	*submapperOut = submapper;
	memset(m, 0, sizeof *m);
	m->chip = "";
	snprintf(mirrorText, sizeof mirrorText, "%s", !mirror ? "horizontal" : "vertical");
	m->mirror = "";
	const char *board = NULL;
	bool soldered = false;          // the manifest gives the header's mirroring
#define BOARD(name) (board = (name))
#define CHIP(name) (m->chip = (name))
#define PINS(x, y) (m->a0 = (x), m->a1 = (y))
	switch (mapper)
	{
	case 0: BOARD("HVC-NROM-256"); soldered = true; if (!iNes2) prgram = 8192; break;
	case 1: BOARD("HVC-SXROM"); CHIP("MMC1B2"); if (!iNes2) prgram = 8192; break;
	case 2: BOARD("HVC-UOROM"); soldered = true; break;
	case 3: BOARD("HVC-CNROM"); soldered = true; break;
	case 4:
		if (submapper == 1) { BOARD("HVC-HKROM"); CHIP("MMC6"); prgram = 1024; }
		else if (submapper == 3) { BOARD("MC-ACC"); CHIP("ACCLAIM-MC-ACC"); }
		else { BOARD("HVC-TLROM"); CHIP("MMC3B"); if (!iNes2) prgram = 8192; }
		break;
	case 5:
		if (!iNes2) prgram = 32768;
		if (prgram == 0) BOARD("HVC-ELROM");
		else if (prgram == 8192) BOARD("HVC-EKROM");
		else if (prgram == 16384) BOARD("HVC-ETROM");
		else BOARD("HVC-EWROM");
		CHIP("MMC5");
		break;
	case 7: BOARD("HVC-AOROM"); break;
	case 9: BOARD("HVC-PNROM"); CHIP("MMC2"); if (!iNes2) prgram = 8192; break;
	case 10: BOARD("HVC-FKROM"); CHIP("MMC4"); if (!iNes2) prgram = 8192; break;
	case 11: BOARD("COLORDREAMS-74*377"); soldered = true; break;
	case 13: BOARD("HVC-CPROM"); soldered = true; if (!iNes2) chrram = 16384; break;
	case 16: BOARD("BANDAI-LZ93D50"); CHIP("LZ93D50"); if (!iNes2) prgnvram = 256; eepromMapper = true; break;
	case 18: BOARD("JALECO-JF-23A"); CHIP("SS88006"); break;
	case 19: BOARD("NAMCO-163"); CHIP("163"); if (!iNes2) prgram = 8192; break;
	case 21:
		BOARD("KONAMI-VRC-4"); CHIP("VRC4");
		if (submapper == 2) PINS(6, 7); else PINS(1, 2);
		if (!iNes2) prgram = 8192;
		break;
	case 22: BOARD("KONAMI-VRC-2A"); CHIP("VRC2"); PINS(1, 0); break;
	case 23:
		if (submapper == 3) { BOARD("KONAMI-VRC-2"); CHIP("VRC2"); PINS(0, 1); }
		else if (submapper == 2) { BOARD("KONAMI-VRC-4"); CHIP("VRC2"); PINS(2, 3); }
		else { BOARD("KONAMI-VRC-4"); CHIP("VRC2"); PINS(0, 1); }
		if (!iNes2) prgram = 8192;
		break;
	case 24: BOARD("KONAMI-VRC-6"); CHIP("VRC6"); PINS(0, 1); break;
	case 25:
		if (submapper == 3) { BOARD("KONAMI-VRC-2"); CHIP("VRC2"); PINS(1, 0); }
		else if (submapper == 2) { BOARD("KONAMI-VRC-4"); CHIP("VRC4"); PINS(3, 2); }
		else { BOARD("KONAMI-VRC-4"); CHIP("VRC4"); PINS(1, 0); }
		if (!iNes2) prgram = 8192;
		break;
	case 26: BOARD("KONAMI-VRC-6"); CHIP("VRC6"); PINS(1, 0); if (!iNes2) prgram = 8192; break;
	case 28: BOARD("ACTION53"); break;
	case 30:
		BOARD("UNROM-512");
		snprintf(mirrorText, sizeof mirrorText, "%s",
			mirror == 0 ? "horizontal" : mirror == 1 ? "vertical" : mirror == 2 ? "pcb" : "external");
		soldered = true;
		break;
	case 31: BOARD("INL-NSF"); soldered = true; break;
	case 32: BOARD("IREM-G101"); CHIP("G101"); if (!iNes2) prgram = 8192; break;
	case 33: BOARD("TAITO-TC0190"); CHIP("TC0190"); break;
	case 34:
		if ((submapper == 0 && chrrom != 0) || submapper == 1) { BOARD("AVE-NINA-001"); if (!iNes2) prgram = 8192; }
		else { BOARD("HVC-BNROM"); soldered = true; }
		break;
	case 35: BOARD("UNL-SC-127"); if (!iNes2) prgram = 8192; break;
	case 37: BOARD("PAL-ZZ"); CHIP("MMC3B"); break;
	case 47: BOARD("NES-QJ"); CHIP("MMC3B"); break;
	case 48: BOARD("TAITO-TC0690"); CHIP("TC0690"); break;
	case 64: BOARD("TENGEN-800032"); CHIP("RAMBO-1"); break;
	case 65: BOARD("IREM-H3001"); CHIP("H3001"); break;
	case 66: BOARD("HVC-GNROM"); soldered = true; break;
	case 67: BOARD("SUNSOFT-3"); break;
	case 68: BOARD("SUNSOFT-4"); if (!iNes2) prgram = 8192; break;
	case 69: BOARD("SUNSOFT-5B"); CHIP("5B"); if (!iNes2) prgram = 8192; break;
	case 70: BOARD("BANDAI-74161"); soldered = true; break;
	case 71:
		if (submapper == 1) BOARD("CAMERICA-BF9097");
		else { BOARD("CAMERICA-BF9093"); soldered = true; }
		break;
	case 72: BOARD("JALECO-JF-17"); soldered = true; break;
	case 73: BOARD("KONAMI-VRC-3"); CHIP("VRC3"); soldered = true; if (!iNes2) prgram = 8192; break;
	case 75: BOARD("KONAMI-VRC-1"); CHIP("VRC1"); break;
	case 76: BOARD("NAMCO-3446"); CHIP("118"); soldered = true; break;
	case 77: BOARD("IREM-LROG017"); if (!iNes2) chrram = 8192; break;
	case 78: BOARD(submapper == 3 ? "IREM-IF-12" : "JALECO-JF-16"); break;   // (submapper 3: NES 2.0's Holy Diver)
	case 79: BOARD("AVE-NINA-06"); soldered = true; break;
	case 80: BOARD("TAITO-X1-005"); CHIP("X1-005"); if (!iNes2) prgram = 128; break;
	case 82: BOARD("TAITO-X1-017"); CHIP("X1-017"); if (!iNes2) prgram = 5120; break;
	case 85:
		BOARD("KONAMI-VRC-7"); CHIP("VRC7");
		m->a0 = submapper == 1 ? 3 : 4;
		if (!iNes2) prgram = 8192;
		break;
	case 86: BOARD("JALECO-JF-13"); soldered = true; break;
	case 87: BOARD("JALECO-JF-05"); soldered = true; break;
	case 88: BOARD("NAMCO-3433"); CHIP("118"); soldered = true; break;
	case 89: BOARD("SUNSOFT-2"); break;
	case 90: BOARD("UNL-JY-COMPANY-A"); break;
	case 92: BOARD("JALECO-JF-19"); soldered = true; break;
	case 93: BOARD("SUNSOFT-2"); soldered = true; break;
	case 94: BOARD("HVC-UN1ROM"); soldered = true; break;
	case 95: BOARD("NAMCO-3425"); CHIP("118"); break;
	case 96: BOARD("BANDAI-OEKA"); soldered = true; if (!iNes2) chrram = 32768; break;
	case 97: BOARD("IREM-TAM-S1"); CHIP("TAM-S1"); break;
	case 111: BOARD("GTROM"); if (!iNes2) chrram = 16384; break;
	case 118: BOARD("HVC-TKSROM"); CHIP("MMC3B"); if (!iNes2) prgram = 8192; break;
	case 119: BOARD("HVC-TQROM"); CHIP("MMC3B"); if (!iNes2) chrram = 8192; break;
	case 132: BOARD("TXC-22211A"); break;
	case 140: BOARD("JALECO-JF-11"); soldered = true; break;
	case 148: BOARD("UNL-SA-0037"); soldered = true; break;
	case 150: BOARD("UNL-Sachen-74LS374N"); break;
	case 152: BOARD("BANDAI-74161A"); break;
	case 153: BOARD("BANDAI-LZ93D50"); CHIP("LZ93D50"); if (!iNes2) prgram = 8192; break;
	case 154: BOARD("NAMCO-3453"); CHIP("118"); break;
	case 155: BOARD("HVC-SXROM"); CHIP("MMC1A"); if (!iNes2) prgram = 8192; break;
	case 157:
		BOARD("BANDAI-DATACH"); CHIP("LZ93D50");
		externalEEPROM = iNes2 ? prgnvram == 128 : battery;
		prgnvram = 256;
		eepromMapper = true;
		break;
	case 158: BOARD("TENGEN-800037"); CHIP("RAMBO-1"); break;
	case 159: BOARD("BANDAI-LZ93D50"); CHIP("LZ93D50"); if (!iNes2) prgnvram = 128; eepromMapper = true; break;
	case 172: BOARD("TXC-22211B"); break;
	case 173: BOARD("TXC-22211C"); break;
	case 180: BOARD("HVC-UNROMA"); soldered = true; break;
	case 184: BOARD("SUNSOFT-1"); soldered = true; break;
	case 185: BOARD("HVC-CNROM-SEC"); CHIP("SECURITY"); m->key = 0x11; soldered = true; break;
	case 188: BOARD("BANDAI-KARAOKE"); break;
	case 206: BOARD("NAMCO-118"); CHIP("118"); soldered = true; break;
	case 207: BOARD("TAITO-X1-005A"); CHIP("X1-005"); if (!iNes2) prgram = 128; break;
	case 209: BOARD("UNL-JY-COMPANY-C"); break;
	case 210: BOARD("NAMCO-340"); CHIP("340"); break;
	case 211: BOARD("UNL-JY-COMPANY-B"); break;
	case 218: BOARD("MAGICFLOOR"); m->va10 = (uint8_t)(10 + (mirror < 2 ? mirror ^ 1 : mirror)); break;
	case 228: BOARD("MLT-ACTION52"); break;
	case 225: case 255: BOARD("UNL-BMC-128"); break;
	case 229: BOARD("UNL-BMC-32"); break;
	case 232: BOARD(submapper == 1 ? "CAMERICA-BF9096A" : "CAMERICA-BF9096"); soldered = true; break;
	case 243: BOARD("UNL-Sachen-74LS374NA"); break;
	default: return false;
	}
#undef BOARD
#undef CHIP
#undef PINS
	if (soldered)
		m->mirror = mirrorText;
	// (this project: PRG-RAM where the battery bit says there is some, on a board mia gives none)
	if (!iNes2 && battery && !prgram && !prgnvram && !eepromMapper)
		prgram = 8192;
	uint32_t eeprom = 0;
	if (eepromMapper)
		eeprom = prgnvram;
	else
		prgram += prgnvram;
	chrram += chrnvram;
	m->board = board;
	m->prg = prgrom;
	m->chr = chrrom;
	m->prgRam = prgram;
	m->chrRam = chrram;
	m->battery = battery;
	m->eeprom = eeprom + (externalEEPROM ? 0x80 : 0);
	return true;
}

// ---- loading ----

static size_t round_pow2(size_t n)
{
	size_t p = 1;
	while (p < n)
		p <<= 1;
	return p;
}

// nall's mirror(): where an address past a memory's size reads, for sizes not a power of two
static uint32_t mirror_address(uint32_t address, uint32_t size)
{
	if (size == 0)
		return 0;
	uint32_t base = 0, mask = 1u << 31;
	while (address >= size)
	{
		while (!(address & mask))
			mask >>= 1;
		address -= mask;
		if (size > mask)
		{
			size -= mask;
			base += mask;
		}
		mask >>= 1;
	}
	return base + address;
}

// a memory of ares's: rounded up to a power of two, the part past the data mirrored (memory.load), or filled
static uint8_t *allocate(const uint8_t *data, size_t size, size_t *rounded)
{
	*rounded = round_pow2(size);
	uint8_t *memory = malloc(*rounded);
	memset(memory, 0xff, *rounded);
	if (data)
	{
		memcpy(memory, data, size);
		for (size_t a = size; a < *rounded; a++)
			memory[a] = memory[mirror_address((uint32_t)a, (uint32_t)size)];
	}
	return memory;
}

static bool (*const creators[])(const char *id) = {
	board_core_create, boards_nintendo_create, boards_mmc5_create, boards_konami_create,
	boards_namco_sunsoft_create, boards_others_create, boards_homebrew_create,
};

bool nes_load(const uint8_t *data, size_t size, char *why, size_t whySize)
{
	free(C.prg);
	free(C.chrRom);
	free(C.chrRam);
	free(C.option);
	memset(&C, 0, sizeof C);
	C.mapper = C.submapper = -1;
	const uint8_t *body = data;
	size_t bodySize = size;
	Manifest m;
	bool found = false;
	const bool ines = size >= 16 && !memcmp(data, "NES\x1a", 4);
	if (ines)
	{
		body = data + 16;
		bodySize = size - 16;
	}
	// the dumps of this project, by SHA-1
	if (!ines)
	{
		uint8_t digest[20];
		char text[41];
		sha1(data, size, digest);
		hex_digest(digest, 20, text);
		for (size_t i = 0; i < sizeof known / sizeof known[0]; i++)
			if (!strcmp(known[i].sha1, text))
				m = known[i].m, found = true;
	}
	// ares's database, by the SHA-256 of the dump without its header (as mia, a trainer counted in)
	if (!found)
	{
		uint8_t digest[32];
		char text[65];
		sha256(body, bodySize, digest);
		hex_digest(digest, 32, text);
		size_t low = 0, high = sizeof database / sizeof database[0];
		while (low < high)
		{
			const size_t middle = (low + high) / 2;
			const int order = strcmp(database[middle].sha256, text);
			if (order == 0)
			{
				m = database[middle];
				found = true;
				break;
			}
			if (order < 0)
				low = middle + 1;
			else
				high = middle;
		}
		if (!found && !ines)
		{
			snprintf(why, whySize, "no iNES header, and SHA-1/SHA-256 %s is not a dump nesref knows", text);
			return false;
		}
	}
	if (ines)
	{
		int mapper, submapper;
		Manifest fromHeader;
		const bool mapped = ines_manifest(data, &fromHeader, &mapper, &submapper);
		C.mapper = mapper;
		C.submapper = submapper;
		if (!found && !mapped)
		{
			snprintf(why, whySize, "iNES mapper %d (submapper %d): no board of ares's has it", mapper, submapper);
			return false;
		}
		if (!found)
			m = fromHeader;
		if (data[6] & 4)
		{
			body += 512;        // the trainer (loaded nowhere, as ares)
			bodySize -= 512 < bodySize ? 512 : bodySize;
		}
	}
	if (m.prg + m.chr + m.option > bodySize || m.prg == 0)
	{
		snprintf(why, whySize, "the dump has %zu bytes, the board's PRG-ROM %u and CHR-ROM %u need more", bodySize,
			m.prg, m.chr);
		return false;
	}
	if (m.prgRam > sizeof C.prgRam)
	{
		snprintf(why, whySize, "%u bytes of PRG-RAM: nesref has room for %zu", m.prgRam, sizeof C.prgRam);
		return false;
	}
	C.name = m.name && m.name[0] ? m.name : NULL;
	snprintf(C.id, sizeof C.id, "%s", m.board);
	snprintf(C.chip, sizeof C.chip, "%s", m.chip ? m.chip : "");
	snprintf(C.mirror, sizeof C.mirror, "%s", m.mirror ? m.mirror : "");
	C.vertical = !strcmp(C.mirror, "vertical");
	C.chipKey = m.key;
	C.pinoutA0 = m.a0;
	C.pinoutA1 = m.a1;
	C.pinoutVa10 = m.va10;
	C.battery = m.battery;
	C.eepromSize = m.eeprom;
	C.prg = allocate(body, m.prg, &C.prgSize);
	C.prgRomSize = m.prg;
	if (m.option)
		C.option = allocate(body + m.prg, m.option, &C.optionSize);
	if (m.chr)
	{
		C.chrRom = allocate(body + m.prg + m.option, m.chr, &C.chrRomSize);
		C.chrRomMask = C.chrRomSize - 1;
	}
	if (m.chrRam)
	{
		C.chrRam = allocate(NULL, m.chrRam, &C.chrRamSize);
		C.chrRamMask = C.chrRamSize - 1;
	}
	if (m.prgRam)
	{
		C.prgRamSize = round_pow2(m.prgRam);
		C.prgRamMask = C.prgRamSize - 1;
	}
	C.board = BOARD_OTHER;
	for (size_t i = 0; i < sizeof creators / sizeof creators[0] && !C.type; i++)
		creators[i](C.id);
	if (!C.type)
	{
		snprintf(why, whySize, "board %s: nesref has no code for it yet", C.id);
		return false;
	}
	return true;
}

const char *nes_board_name(void)
{
	static char text[96];
	snprintf(text, sizeof text, "%s (%s)", C.type ? C.type->name : "?", C.id);
	return text;
}

// ---- the calls to the board (ares's Cartridge) ----

void cart_power(void)
{
	// (ares: the memories allocated filled with $FF; the board's members start at zero)
	memset(C.prgRam, 0xff, sizeof C.prgRam);
	if (C.chrRam)
		memset(C.chrRam, 0xff, C.chrRamSize);
	memset(C.state, 0, sizeof C.state);
	C.audio = 0;
	if (C.type->power)
		C.type->power();
}

void cart_tick(void)
{
	if (C.type->main)
		C.type->main();
}

uint8_t cart_read_prg(uint16_t address, uint8_t data) { return C.type->read_prg(address, data); }
void cart_write_prg(uint16_t address, uint8_t data) { C.type->write_prg(address, data); }
uint8_t cart_read_chr(uint16_t address) { return C.type->read_chr(address, 0x00); }
void cart_write_chr(uint16_t address, uint8_t data) { C.type->write_chr(address, data); }

void cart_ppu_address_bus(uint16_t address)
{
	if (C.type->ppu_address_bus)
		C.type->ppu_address_bus(address);
}

void cart_scanline(uint32_t y)
{
	if (C.type->scanline)
		C.type->scanline(y);
}

int nes_prg_bank(uint16_t address)
{
	if (address < 0x8000)
		return -1;
	const int32_t offset = C.type->prg_offset(address);
	return offset < 0 ? -1 : (int)(((uint32_t)offset & (uint32_t)(C.prgSize - 1)) >> 13);
}

bool cart_is_register(uint16_t address, bool write)
{
	if (C.type->is_register)
		return C.type->is_register(address, write);
	return write && address >= 0x8000;
}

// ---- NROM (hvc-nrom.cpp) ----

static int32_t nrom_prg_offset(uint16_t address) { return address & 0x7fff; }

static uint8_t nrom_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return data;
	if (address < 0x8000) return cart_prg_ram_read(address, data);
	return cart_prg_rom(address);
}

static void nrom_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return;
	if (address < 0x8000) cart_prg_ram_write(address, data);
}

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

static bool nrom_is_register(uint16_t address, bool write) { (void)address, (void)write; return false; }

static const NesBoardType nrom = {
	"NROM", NULL, NULL, nrom_read_prg, nrom_write_prg, soldered_read_chr, soldered_write_chr, NULL, NULL,
	nrom_prg_offset, nrom_is_register,
};

// ---- UxROM (hvc-uxrom.cpp), with the bus conflict ----

enum { UNROM, UNROMA, UN1ROM, UOROM };
typedef struct { uint8_t programBank; } UxRom;
BOARD_STATE_CHECK(UxRom);
#define UX BOARD_STATE(UxRom)

static int32_t uxrom_prg_offset(uint16_t address)
{
	uint8_t bank;
	if (!(address >> 14 & 1))
		bank = C.revision == UNROMA ? 0x00 : UX->programBank;
	else
		bank = C.revision == UNROMA ? UX->programBank : 0xff;
	return (int32_t)((uint32_t)bank << 14 | (address & 0x3fff));
}

static uint8_t uxrom_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return data;
	if (address < 0x8000) return cart_prg_ram_read(address, data);
	return cart_prg_rom((uint32_t)uxrom_prg_offset(address));
}

static void uxrom_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return;
	if (address < 0x8000) { cart_prg_ram_write(address, data); return; }
	if (C.submapper != 1)
		data &= cart_prg_rom((uint32_t)uxrom_prg_offset(address));     // the bus conflict
	UX->programBank = data;
	if (C.revision == UN1ROM)
		UX->programBank >>= 2;
}

static const NesBoardType uxrom = {
	"UxROM", NULL, NULL, uxrom_read_prg, uxrom_write_prg, soldered_read_chr, soldered_write_chr, NULL, NULL,
	uxrom_prg_offset, NULL,
};

// ---- TxROM: MMC3 (hvc-txrom.cpp) ----

enum { TBROM, TEROM, TFROM, TGROM, TKROM, TKSROM, TLROM, TL1ROM, TL2ROM, TLSROM, TNROM, TQROM, TR1ROM, TSROM, TVROM,
	NESQJ, PALZZ, MCACC };

typedef struct
{
	uint8_t characterMode, programMode, bankSelect;
	uint8_t programBank[2];         // 6 bits
	uint8_t characterBank[6];
	uint8_t outerBank;              // 3 bits
	uint8_t mirror, ramEnable, ramWritable;
	uint8_t irqLatch, irqCounter, irqEnable, irqDelay, irqLine;
	uint16_t characterAddress;
	uint8_t mcAccPulseCounter;      // 3 bits
} TxRom;
BOARD_STATE_CHECK(TxRom);
#define TX BOARD_STATE(TxRom)

static void txrom_main(void)
{
	if (TX->irqDelay) TX->irqDelay--;
	nes_irq_line(TX->irqLine);
}

static int32_t txrom_prg_offset(uint16_t address)
{
	uint32_t bank;
	switch (address >> 13 & 3)
	{
	case 0: bank = TX->programMode == 0 ? TX->programBank[0] : 0x3e; break;
	case 1: bank = TX->programBank[1]; break;
	case 2: bank = TX->programMode == 1 ? TX->programBank[0] : 0x3e; break;
	default: bank = 0x3f; break;
	}
	uint32_t a = bank << 13 | (address & 0x1fff);
	if (C.revision == NESQJ)
		a = (uint32_t)(TX->outerBank & 1) << 17 | (a & 0x1ffff);
	if (C.revision == PALZZ)
	{
		const uint32_t a16 = ((a >> 16 & 1) & (TX->outerBank >> 2 & 1)) | ((TX->outerBank >> 1 & 1) & (TX->outerBank & 1));
		a = (uint32_t)(TX->outerBank >> 2 & 1) << 17 | a16 << 16 | (a & 0xffff);
	}
	return (int32_t)a;
}

static uint8_t txrom_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return data;
	if (address < 0x8000)
	{
		if (!TX->ramEnable || !cart_has_prg_ram()) return data;
		return cart_prg_ram_read(address & 0x1fff, data);
	}
	return cart_prg_rom((uint32_t)txrom_prg_offset(address));
}

static void txrom_write_prg(uint16_t address, uint8_t data)
{
	if (address < 0x6000) return;
	if (address < 0x8000)
	{
		if (!TX->ramEnable || !TX->ramWritable) return;
		if (C.revision == NESQJ) TX->outerBank = data & 1;
		if (C.revision == PALZZ) TX->outerBank = data & 7;
		cart_prg_ram_write(address & 0x1fff, data);
		return;
	}
	switch (address & 0xe001)
	{
	case 0x8000:
		TX->bankSelect = data & 7;
		TX->programMode = data >> 6 & 1;
		TX->characterMode = data >> 7 & 1;
		break;
	case 0x8001:
		switch (TX->bankSelect)
		{
		case 0: TX->characterBank[0] = data & ~1; break;
		case 1: TX->characterBank[1] = data & ~1; break;
		case 2: TX->characterBank[2] = data; break;
		case 3: TX->characterBank[3] = data; break;
		case 4: TX->characterBank[4] = data; break;
		case 5: TX->characterBank[5] = data; break;
		case 6: TX->programBank[0] = data & 0x3f; break;
		case 7: TX->programBank[1] = data & 0x3f; break;
		}
		break;
	case 0xa000: TX->mirror = data & 1; break;
	case 0xa001:
		TX->ramWritable = !(data >> 6 & 1);
		TX->ramEnable = data >> 7 & 1;
		break;
	case 0xc000: TX->irqLatch = data; break;
	case 0xc001:
		TX->irqCounter = 0;
		TX->mcAccPulseCounter = 0;
		break;
	case 0xe000:
		TX->irqEnable = 0;
		TX->irqLine = 0;
		break;
	case 0xe001: TX->irqEnable = 1; break;
	}
}

// MMC3's and MMC6's CHR banks (characterBank: R0-R5)
static uint32_t mmc3_chr_address(const uint8_t *characterBank, uint8_t characterMode, uint32_t address)
{
	if (characterMode == 0)
	{
		if (address <= 0x07ff) return (uint32_t)characterBank[0] << 10 | (address & 0x7ff);
		if (address <= 0x0fff) return (uint32_t)characterBank[1] << 10 | (address & 0x7ff);
		if (address <= 0x13ff) return (uint32_t)characterBank[2] << 10 | (address & 0x3ff);
		if (address <= 0x17ff) return (uint32_t)characterBank[3] << 10 | (address & 0x3ff);
		if (address <= 0x1bff) return (uint32_t)characterBank[4] << 10 | (address & 0x3ff);
		return (uint32_t)characterBank[5] << 10 | (address & 0x3ff);
	}
	if (address <= 0x03ff) return (uint32_t)characterBank[2] << 10 | (address & 0x3ff);
	if (address <= 0x07ff) return (uint32_t)characterBank[3] << 10 | (address & 0x3ff);
	if (address <= 0x0bff) return (uint32_t)characterBank[4] << 10 | (address & 0x3ff);
	if (address <= 0x0fff) return (uint32_t)characterBank[5] << 10 | (address & 0x3ff);
	if (address <= 0x17ff) return (uint32_t)characterBank[0] << 10 | (address & 0x7ff);
	return (uint32_t)characterBank[1] << 10 | (address & 0x7ff);
}

static uint32_t txrom_ciram(uint32_t address)
{
	if (C.revision == TKSROM || C.revision == TLSROM)
	{
		address &= ~0x1000u;
		if (TX->characterMode == 0)
		{
			if (address <= 0x27ff) return (uint32_t)(TX->characterBank[0] >> 7) << 10 | (address & 0x3ff);
			return (uint32_t)(TX->characterBank[1] >> 7) << 10 | (address & 0x3ff);
		}
		if (address <= 0x23ff) return (uint32_t)(TX->characterBank[2] >> 7) << 10 | (address & 0x3ff);
		if (address <= 0x27ff) return (uint32_t)(TX->characterBank[3] >> 7) << 10 | (address & 0x3ff);
		if (address <= 0x2bff) return (uint32_t)(TX->characterBank[4] >> 7) << 10 | (address & 0x3ff);
		return (uint32_t)(TX->characterBank[5] >> 7) << 10 | (address & 0x3ff);
	}
	return (address >> TX->mirror & 0x0400) | (address & 0x3ff);
}

static uint8_t txrom_read_chr(uint16_t address, uint8_t data)
{
	if (C.revision == TVROM)
	{
		if (address < 0x2000) return cart_chr_rom_read(mmc3_chr_address(TX->characterBank, TX->characterMode, address), data);
		address &= ~0x1000;
		if (address < 0x2800) return ciram_read(address & 0x7ff);
		return cart_chr_ram_read(address & 0x7ff, data);
	}
	if (address & 0x2000) return ciram_read(txrom_ciram(address));
	uint32_t a = mmc3_chr_address(TX->characterBank, TX->characterMode, address);
	if (C.revision == TQROM)
		return a < 0x10000 ? cart_chr_rom_read(a, data) : cart_chr_ram_read(a, data);
	if (C.revision == NESQJ)
		return cart_chr_rom_read((uint32_t)(TX->outerBank & 1) << 17 | (a & 0x1ffff), data);
	if (C.revision == PALZZ)
		return cart_chr_rom_read((uint32_t)(TX->outerBank >> 2 & 1) << 17 | (a & 0x1ffff), data);
	if (cart_has_chr_ram()) return cart_chr_ram_read(a, data);
	return cart_chr_rom_read(a, data);
}

static void txrom_write_chr(uint16_t address, uint8_t data)
{
	if (C.revision == TVROM)
	{
		if (address < 0x2000) return;
		address &= ~0x1000;
		if (address < 0x2800) { ciram_write(address & 0x7ff, data); return; }
		cart_chr_ram_write(address & 0x7ff, data);
		return;
	}
	if (address & 0x2000) { ciram_write(txrom_ciram(address), data); return; }
	const uint32_t a = mmc3_chr_address(TX->characterBank, TX->characterMode, address);
	if (C.revision == TQROM)
	{
		if (a >= 0x10000) cart_chr_ram_write(a, data);
		return;
	}
	cart_chr_ram_write(a, data);
}

static void txrom_power(void)
{
	TX->outerBank = 0;
	TX->ramEnable = 1;
	TX->ramWritable = 1;
}

// the scanline counter: A12's rises, filtered (a rise within 6 CPU cycles of the last does not count)
static void txrom_ppu_address_bus(uint16_t address)
{
	if (!(TX->characterAddress & 0x1000) && (address & 0x1000))
	{
		bool clocking;
		if (C.revision == MCACC)
			clocking = (TX->mcAccPulseCounter = (TX->mcAccPulseCounter + 1) & 7) == 1;
		else
		{
			clocking = TX->irqDelay == 0;
			TX->irqDelay = 6;
		}
		if (clocking)
		{
			if (TX->irqCounter == 0)
				TX->irqCounter = (uint8_t)(TX->irqLatch + 1);
			if (--TX->irqCounter == 0)
				if (TX->irqEnable)
					TX->irqLine = 1;
		}
	}
	TX->characterAddress = address;
}

static const NesBoardType txrom = {
	"MMC3", txrom_power, txrom_main, txrom_read_prg, txrom_write_prg, txrom_read_chr, txrom_write_chr,
	txrom_ppu_address_bus, NULL, txrom_prg_offset, NULL,
};

// ---- HKROM: MMC6 (hvc-hkrom.cpp) ----

typedef struct
{
	uint8_t characterMode, programMode, ramEnable, bankSelect;
	uint8_t programBank[2];
	uint8_t characterBank[6];
	uint8_t mirror;
	uint8_t ramReadable[2], ramWritable[2];
	uint8_t irqLatch, irqCounter, irqEnable, irqDelay, irqLine;
	uint8_t characterLatch;
	uint16_t characterAddress;
} HkRom;
BOARD_STATE_CHECK(HkRom);
#define HK BOARD_STATE(HkRom)

static void hkrom_main(void)
{
	if (HK->irqDelay) HK->irqDelay--;
	nes_irq_line(HK->irqLine);
}

static void hkrom_irq_test(uint32_t address)
{
	if (!(HK->characterAddress & 0x1000) && (address & 0x1000))
	{
		if (HK->irqDelay == 0)
		{
			if (HK->irqCounter == 0)
				HK->irqCounter = (uint8_t)(HK->irqLatch + 1);
			if (--HK->irqCounter == 0)
				if (HK->irqEnable)
					HK->irqLine = 1;
		}
		HK->irqDelay = 6;
	}
	HK->characterAddress = (uint16_t)address;
}

static int32_t hkrom_prg_offset(uint16_t address)
{
	uint32_t bank;
	switch (address >> 13 & 3)
	{
	case 0: bank = HK->programMode == 0 ? HK->programBank[0] : 0x3e; break;
	case 1: bank = HK->programBank[1]; break;
	case 2: bank = HK->programMode == 1 ? HK->programBank[0] : 0x3e; break;
	default: bank = 0x3f; break;
	}
	return (int32_t)(bank << 13 | (address & 0x1fff));
}

static uint8_t hkrom_read_prg(uint16_t address, uint8_t data)
{
	if (address < 0x7000) return data;
	if (address < 0x8000)
	{
		if (!HK->ramEnable) return data;
		if (!HK->ramReadable[0] && !HK->ramReadable[1]) return data;
		const uint32_t bank = address >> 9 & 1;
		if (!HK->ramReadable[bank]) return 0x00;
		return cart_prg_ram_read(bank << 9 | (address & 0x1ff), data);
	}
	return cart_prg_rom((uint32_t)hkrom_prg_offset(address));
}

static void hkrom_write_prg(uint16_t address, uint8_t data)
{
	if (address == 0x2006 && (HK->characterLatch ^= 1))
		hkrom_irq_test((uint32_t)data << 8);
	if (address < 0x7000) return;
	if (address < 0x8000)
	{
		if (!HK->ramEnable) return;
		const uint32_t bank = address >> 9 & 1;
		if (!HK->ramWritable[bank]) return;
		cart_prg_ram_write(bank << 9 | (address & 0x1ff), data);
		return;
	}
	switch (address & 0xe001)
	{
	case 0x8000:
		HK->bankSelect = data & 7;
		HK->ramEnable = data >> 5 & 1;
		HK->programMode = data >> 6 & 1;
		HK->characterMode = data >> 7 & 1;
		if (!HK->ramEnable)
			HK->ramReadable[0] = HK->ramWritable[0] = HK->ramReadable[1] = HK->ramWritable[1] = 0;
		break;
	case 0x8001:
		switch (HK->bankSelect)
		{
		case 0: HK->characterBank[0] = data & ~1; break;
		case 1: HK->characterBank[1] = data & ~1; break;
		case 2: HK->characterBank[2] = data; break;
		case 3: HK->characterBank[3] = data; break;
		case 4: HK->characterBank[4] = data; break;
		case 5: HK->characterBank[5] = data; break;
		case 6: HK->programBank[0] = data & 0x3f; break;
		case 7: HK->programBank[1] = data & 0x3f; break;
		}
		break;
	case 0xa000: HK->mirror = data & 1; break;
	case 0xa001:
		if (!HK->ramEnable) break;
		HK->ramWritable[0] = data >> 4 & 1;
		HK->ramReadable[0] = data >> 5 & 1;
		HK->ramWritable[1] = data >> 6 & 1;
		HK->ramReadable[1] = data >> 7 & 1;
		break;
	case 0xc000: HK->irqLatch = data; break;
	case 0xc001: HK->irqCounter = 0; break;
	case 0xe000: HK->irqEnable = 0; HK->irqLine = 0; break;
	case 0xe001: HK->irqEnable = 1; break;
	}
}

static uint8_t hkrom_read_chr(uint16_t address, uint8_t data)
{
	hkrom_irq_test(address);
	if (address & 0x2000) return ciram_read((address >> HK->mirror & 0x0400) | (address & 0x3ff));
	return cart_chr_read(mmc3_chr_address(HK->characterBank, HK->characterMode, address), data);
}

static void hkrom_write_chr(uint16_t address, uint8_t data)
{
	hkrom_irq_test(address);
	if (address & 0x2000) { ciram_write((address >> HK->mirror & 0x0400) | (address & 0x3ff), data); return; }
	cart_chr_write(mmc3_chr_address(HK->characterBank, HK->characterMode, address), data);
}

static bool hkrom_is_register(uint16_t address, bool write)
{
	return write && (address >= 0x8000 || (address & 0xe007) == 0x2006);
}

static const NesBoardType hkrom = {
	"MMC6", NULL, hkrom_main, hkrom_read_prg, hkrom_write_prg, hkrom_read_chr, hkrom_write_chr, NULL, NULL,
	hkrom_prg_offset, hkrom_is_register,
};

// ---- the names ----

bool board_core_create(const char *id)
{
	static const struct { const char *id; const NesBoardType *type; int board, revision; } names[] = {
		{ "HVC-NROM", &nrom, BOARD_NROM, 0 }, { "HVC-NROM-128", &nrom, BOARD_NROM, 0 },
		{ "HVC-NROM-256", &nrom, BOARD_NROM, 0 },
		{ "HVC-UNROM", &uxrom, BOARD_UXROM, UNROM }, { "HVC-UNROMA", &uxrom, BOARD_UXROM, UNROMA },
		{ "HVC-UN1ROM", &uxrom, BOARD_UXROM, UN1ROM }, { "HVC-UOROM", &uxrom, BOARD_UXROM, UOROM },
		{ "HVC-TBROM", &txrom, BOARD_TXROM, TBROM }, { "HVC-TEROM", &txrom, BOARD_TXROM, TEROM },
		{ "HVC-TFROM", &txrom, BOARD_TXROM, TFROM }, { "HVC-TGROM", &txrom, BOARD_TXROM, TGROM },
		{ "HVC-TKROM", &txrom, BOARD_TXROM, TKROM }, { "HVC-TKSROM", &txrom, BOARD_TXROM, TKSROM },
		{ "HVC-TLROM", &txrom, BOARD_TXROM, TLROM }, { "HVC-TL1ROM", &txrom, BOARD_TXROM, TL1ROM },
		{ "HVC-TL2ROM", &txrom, BOARD_TXROM, TL2ROM }, { "HVC-TLSROM", &txrom, BOARD_TXROM, TLSROM },
		{ "HVC-TNROM", &txrom, BOARD_TXROM, TNROM }, { "HVC-TQROM", &txrom, BOARD_TXROM, TQROM },
		{ "HVC-TR1ROM", &txrom, BOARD_TXROM, TR1ROM }, { "HVC-TSROM", &txrom, BOARD_TXROM, TSROM },
		{ "HVC-TVROM", &txrom, BOARD_TXROM, TVROM }, { "NES-QJ", &txrom, BOARD_TXROM, NESQJ },
		{ "PAL-ZZ", &txrom, BOARD_TXROM, PALZZ }, { "MC-ACC", &txrom, BOARD_TXROM, MCACC },
		{ "HVC-HKROM", &hkrom, BOARD_OTHER, 0 },
	};
	for (size_t i = 0; i < sizeof names / sizeof names[0]; i++)
		if (!strcmp(names[i].id, id))
		{
			C.type = names[i].type;
			C.board = names[i].board;
			C.revision = names[i].revision;
			return true;
		}
	return false;
}
