/*
 * The cartridge boards' common ground for nesref: what a board is (NesBoardType, ares's Board::Interface as a
 * table of functions) and the helpers its code reads memory with (ares's Memory::Readable and Writable, the PPU's
 * CIRAM). The boards themselves are ported to C from ares (commit 99a40a4), ares/fc/cartridge/board/, one group
 * of ares's files per C file (board.c, boards_nintendo.c, boards_mmc5.c, boards_konami.c, boards_namco_sunsoft.c,
 * boards_others.c, boards_homebrew.c). See nes.h for ares's licence.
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
 * How an ares board becomes C:
 * - A board is a NesBoardType: ares's virtual functions as pointers (NULL where ares's Interface's do nothing).
 *   'main' is ares's main() for the boards that have one, run once per CPU cycle (ares's tick() is a CPU cycle,
 *   cartridge.rate() master clocks); a board without one has none (ares's default main only waits).
 * - Its state (ares's members) is a struct of its own in nes.cart.state (BOARD_STATE(Type) gives it), zeroed at
 *   load, as ares's members start; 'power' does what ares's power() does.
 * - ares's 'revision' (the variant a board name selects) is nes.cart.revision, set by the file's create function
 *   from the board name; the manifest's attributes (chip, key, pinout, mirror) are in nes.cart.
 * - The program ROM's mapping is the board's 'prg_offset': the ROM offset a CPU address of $8000-$FFFF (and of
 *   $6000-$7FFF where the board maps ROM there) reads, or -1 where it reads RAM or nothing; its read_prg reads
 *   the ROM through it (cart_prg_rom), and the reference names places by it (nes_prg_bank).
 * - n-bit fields of ares (n1, n5...) are uint8_t/uint16_t masked where ares's assignment truncates.
 * - The lazy model (nes_machine.c) catches the board up before an access 'is_register' says is one (the board's
 *   state answers or changes it); NULL means a write to $8000-$FFFF.
 * - Expansion sound: a board with a sound chip keeps its mixed output in nes.cart.audio, on the APU sample's
 *   scale (ares's stream value times 32768); the APU adds it to its sample each cycle.
 */
#ifndef NES_ARES_BOARD_H
#define NES_ARES_BOARD_H

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "nes.h"

struct NesBoardType
{
	const char *name;                                   /* for messages: "MMC1", "VRC6"... */
	void (*power)(void);
	void (*main)(void);                                 /* each CPU cycle (NULL: none) */
	uint8_t (*read_prg)(uint16_t address, uint8_t data);
	void (*write_prg)(uint16_t address, uint8_t data);
	uint8_t (*read_chr)(uint16_t address, uint8_t data);
	void (*write_chr)(uint16_t address, uint8_t data);
	void (*ppu_address_bus)(uint16_t address);          /* NULL: none */
	void (*scanline)(uint32_t y);                       /* the PPU began line y (NULL: none) */
	int32_t (*prg_offset)(uint16_t address);            /* ROM offset (unmasked), or -1 */
	bool (*is_register)(uint16_t address, bool write);  /* NULL: a write to $8000-$FFFF */
};

#define C (nes.cart)
#define BOARD_STATE(type) ((type *)(void *)nes.cart.state)
#define BOARD_STATE_CHECK(type) _Static_assert(sizeof(type) <= sizeof(((NesCart *)0)->state), #type " too large")

/* ares's Memory: reads and writes masked by the size rounded up to a power of two; a memory the board does not
   have reads 'data' (the open bus) and ignores writes */
static inline uint8_t cart_prg_rom(uint32_t address) { return C.prg[address & (uint32_t)(C.prgSize - 1)]; }
static inline bool cart_has_prg_ram(void) { return C.prgRamSize != 0; }
static inline uint8_t cart_prg_ram_read(uint32_t address, uint8_t data)
{
	return C.prgRamSize ? C.prgRam[address & (uint32_t)(C.prgRamMask)] : data;
}
static inline void cart_prg_ram_write(uint32_t address, uint8_t data)
{
	if (C.prgRamSize)
		C.prgRam[address & (uint32_t)(C.prgRamMask)] = data;
}
static inline bool cart_has_chr_rom(void) { return C.chrRomSize != 0; }
static inline bool cart_has_chr_ram(void) { return C.chrRamSize != 0; }
static inline uint8_t cart_chr_rom_read(uint32_t address, uint8_t data)
{
	return C.chrRomSize ? C.chrRom[address & (uint32_t)(C.chrRomMask)] : data;
}
static inline uint8_t cart_chr_ram_read(uint32_t address, uint8_t data)
{
	return C.chrRamSize ? C.chrRam[address & (uint32_t)(C.chrRamMask)] : data;
}
static inline void cart_chr_ram_write(uint32_t address, uint8_t data)
{
	if (C.chrRamSize)
		C.chrRam[address & (uint32_t)(C.chrRamMask)] = data;
}
/* ares's "if(characterROM) return characterROM.read(a); if(characterRAM) return characterRAM.read(a); return
   data;" and "if(characterRAM) characterRAM.write(a, data);" */
static inline uint8_t cart_chr_read(uint32_t address, uint8_t data)
{
	if (C.chrRomSize)
		return C.chrRom[address & (uint32_t)(C.chrRomMask)];
	return cart_chr_ram_read(address, data);
}
static inline void cart_chr_write(uint32_t address, uint8_t data) { cart_chr_ram_write(address, data); }

/* the PPU's 2 KB of nametable RAM (ares's ppu.readCIRAM, writeCIRAM: 11-bit address) */
static inline uint8_t ciram_read(uint32_t address) { return nes.ppu.ciram[address & 0x7ff]; }
static inline void ciram_write(uint32_t address, uint8_t data) { nes.ppu.ciram[address & 0x7ff] = data; }
/* the CIRAM address of a nametable address, by soldered mirroring (ares: address >> !mirror & 0x0400 | (n10)
   address, mirror 1 vertical) */
static inline uint32_t ciram_soldered(uint32_t address, bool vertical)
{
	return (address >> !vertical & 0x0400) | (address & 0x03ff);
}

/* the CPU's IRQ input from the cartridge (nes.c) */
void nes_irq_line(bool line);

/* each file's create: whether it knows the board name 'id' (ares's create(id)), then nes.cart.type and
   nes.cart.revision are set */
bool board_core_create(const char *id);
bool boards_nintendo_create(const char *id);
bool boards_mmc5_create(const char *id);
bool boards_konami_create(const char *id);
bool boards_namco_sunsoft_create(const char *id);
bool boards_others_create(const char *id);
bool boards_homebrew_create(const char *id);

#endif
