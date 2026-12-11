/*
 * The NES (NTSC Famicom) board for nesref: the 2A03's CPU side (bus, OAM and DMC DMA, the pads), the PPU
 * (2C02), the APU and the cartridge boards (board.h: every board of ares's fc/cartridge/board/ but the Vs.
 * System's and the FDS).
 *
 * Ported to C from ares (https://github.com/ares-emulator/ares, commit 99a40a4): ares/fc/cpu/, ares/fc/ppu/,
 * ares/fc/apu/, ares/fc/controller/gamepad/ and ares/fc/cartridge/board/ (hvc-nrom.cpp, hvc-uxrom.cpp,
 * hvc-txrom.cpp). ares's licence:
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
 * - Time. ares runs the CPU, the PPU, the APU and the cartridge as threads that synchronise after every cycle (the
 *   CPU's 12 master clocks, the PPU's 4). Their order comes out as: before the CPU's access at time T, the APU's
 *   and the cartridge's cycle at T and the PPU's dot at T have run (each thread runs until it is ahead of the
 *   CPU), and the PPU's dot counter still names the dot it ran (it moves on after the switch back). Here the
 *   board has no threads: after each CPU access, nes_cycle runs the APU's cycle, the cartridge's and three PPU
 *   dots, which keeps that order; power-on runs the first of each. The PPU's renderScanline, a coroutine in
 *   ares, is a state machine of (line, dot): ppu_dot does what ares does at that dot before its step, and the
 *   step itself; the advance to the next dot is made at the start of the next call (where ares makes it, after
 *   the CPU ran).
 * - The PPU's picture is kept as its 9-bit colours (emphasis and palette entry), 256x240; nes_palette gives
 *   ares's NTSC colour for each. The sound is the APU's mixed sample of each cycle, without ares's filters.
 * - The board is chosen by nes_load as ares's mia does (mia/medium/famicom.cpp, ISC as ares): from ares's
 *   cartridge database (mia/Database/Famicom.bml, by the SHA-256 of the dump without its header), else from an
 *   iNES or NES 2.0 header (mapper, submapper, PRG-RAM and CHR-RAM sizes, battery, mirroring), and for this
 *   project's headerless dumps by their SHA-1. UxROM has the bus conflict the boards have (ares has none): a
 *   write to $8000-$FFFF stores the value ANDed with the ROM's byte there. An iNES 1.0 NROM gets 8 KB of PRG-RAM
 *   (test programs write their results there; ares gives it none).
 * - The cartridge's expansion sound (board.h) is added to the APU's sample; the board's scanline() is called
 *   where the PPU begins a line, as ares does.
 * - Hooks for the lazy model (nes_machine.c): nes.lazy routes register accesses, the DMAs and the frame's end.
 * - Only what NTSC needs (no PAL, Dendy, Vs. System, expansion port, Famicom microphone).
 */
#ifndef NES_ARES_NES_H
#define NES_ARES_NES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "m6502.h"

#define NES_WIDTH 256
#define NES_HEIGHT 240
#define NES_SAMPLES_MAX 30000       /* the APU's samples in a frame: one per CPU cycle, 29780 or 29781 */

/* the pads' buttons, bit by bit (the input files' letters U D L R A B s S) */
enum
{
	NES_UP = 0x01, NES_DOWN = 0x02, NES_LEFT = 0x04, NES_RIGHT = 0x08,
	NES_A = 0x10, NES_B = 0x20, NES_SELECT = 0x40, NES_START = 0x80
};

enum { BOARD_NROM, BOARD_UXROM, BOARD_TXROM, BOARD_OTHER };

#define NES_PENDING_MAX 4096

typedef struct
{
	uint8_t latched, counter;
	bool yHold, upLatch, downLatch, xHold, leftLatch, rightLatch;
	uint8_t buttons;                /* held now (NES_UP...) */
} NesPad;

typedef struct
{
	uint8_t id, y, tile, attr, x;
	uint8_t tiledataLo, tiledataHi;
	bool counting;
} NesSprite;

typedef struct
{
	uint8_t ciram[2048];
	uint8_t cgram[32];              /* 6 bits each */
	uint8_t oam[256];
	uint8_t soam[32];

	/* scroll (t), var (v): 15 bits, tileX 0-4, tileY 5-9, nametable 10-11, fineY 12-14 */
	uint16_t t;
	uint8_t latch, fineX, transferDelay;
	uint16_t v;
	uint8_t latchData, blockingRead;

	uint16_t busAddress;            /* 14 bits */
	uint8_t mdr;
	uint8_t field;
	uint16_t lx, ly;
	bool nmiHold, nmiFlag, renderingRead;
	uint8_t vramIncrement;
	uint16_t spriteAddress, bgAddress;
	uint8_t spriteHeight;
	bool masterSelect, nmiEnable;
	bool grayscale, bgEdgeEnable, spriteEdgeEnable, bgEnable, spriteEnable;
	uint8_t emphasis;
	bool spriteZeroHit;

	/* latches */
	uint16_t attributeLo, attributeHi, tiledataLo, tiledataHi;
	uint8_t oamId[8];
	NesSprite sprite[8];

	/* sprite evaluation */
	bool spriteOverflow;
	uint8_t oamAddress, oamData;
	bool oamMainCounterOverflow;
	uint8_t oamTempCounter;         /* 5 bits */
	bool oamTempCounterOverflow;

	/* renderScanline's locals, kept between dots */
	uint8_t fetchNametable, fetchAttribute, fetchLo, fetchHi;
	uint16_t fetchAddress;
	bool skip;
	bool advance;                   /* the dot ran: move on at the next call */

	uint16_t picture[NES_WIDTH * NES_HEIGHT];   /* 9-bit colours: emphasis << 6 | palette entry */
} NesPpu;

typedef struct
{
	uint8_t counter;
	bool halt, enable;
	bool delayHalt, newHalt;
	bool delayCounter;
	uint8_t counterIndex;
} NesLength;

typedef struct
{
	uint8_t speed;
	bool useSpeedAsVolume, loopMode, reloadDecay;
	uint8_t decayCounter, decayVolume;
} NesEnvelope;

typedef struct
{
	uint8_t shift;
	bool decrement;
	uint8_t period, counter;
	bool enable, reload;
	uint16_t pulsePeriod;
} NesSweep;

typedef struct
{
	NesLength length;
	NesEnvelope envelope;
	NesSweep sweep;
	uint16_t periodCounter;
	uint8_t duty, dutyCounter;
	uint16_t period;
} NesPulse;

typedef struct
{
	NesLength length;
	uint16_t periodCounter;
	uint8_t linearLength;
	uint16_t period;
	uint8_t stepCounter, linearLengthCounter;
	bool reloadLinear;
} NesTriangle;

typedef struct
{
	NesLength length;
	NesEnvelope envelope;
	uint16_t periodCounter;
	uint8_t period;
	bool shortMode;
	uint16_t lfsr;
} NesNoise;

typedef struct
{
	uint16_t lengthCounter, periodCounter;
	bool irqPending;
	uint8_t period;
	bool irqEnable, loopMode;
	uint8_t dacLatch, addressLatch, lengthLatch;
	uint16_t readAddress;           /* 15 bits */
	uint8_t bitCounter;
	bool dmaBufferValid;
	uint8_t dmaBuffer;
	bool sampleValid;
	uint8_t sample, dmaDelayCounter;
} NesDmc;

typedef struct
{
	bool irqInhibit, mode, irqPending;
	uint8_t step;
	uint16_t counter;
	bool odd, delayIRQ, delayCounter[2];
} NesFrameCounter;

typedef struct
{
	NesPulse pulse1, pulse2;
	NesTriangle triangle;
	NesNoise noise;
	NesDmc dmc;
	NesFrameCounter frame;
} NesApu;

typedef struct NesBoardType NesBoardType;      /* board.h */

typedef struct
{
	const NesBoardType *type;       /* the board's code (board.h); NULL before a load */
	int board;                      /* BOARD_NROM, BOARD_UXROM, BOARD_TXROM, or BOARD_OTHER (the rest) */
	int revision;                   /* the board's variant, by its file's numbering (ares's Revision) */
	char id[32];                    /* ares's board name: "HVC-SNROM", "KONAMI-VRC-4"... */
	char chip[24];                  /* the manifest's chip type: "MMC1B2", "VRC4"... ("" when none) */
	uint8_t chipKey, pinoutA0, pinoutA1, pinoutVa10;   /* the manifest's chip/key, chip/pinout, pinout/va10 */
	int mapper, submapper;          /* the iNES header's numbers (-1: no header) */
	const char *name;               /* the game's, when the dump is known (SHA-1 table or the database) */
	uint8_t *prg;
	size_t prgSize;                 /* a power of two (the ROM mirrored up to it, as ares's Memory) */
	size_t prgRomSize;              /* the ROM's own size */
	uint8_t *chrRom;                /* NULL: none */
	size_t chrRomSize, chrRomMask;
	uint8_t *chrRam;                /* NULL: none */
	size_t chrRamSize, chrRamMask;
	uint8_t prgRam[0x20000];        /* PRG-RAM (work RAM, save RAM) */
	size_t prgRamSize, prgRamMask;  /* 0: none */
	bool battery;
	uint32_t eepromSize;            /* the manifest's EEPROM (Bandai's boards), 0: none */
	uint8_t *option;                /* the option ROM (Bandai's karaoke), NULL: none */
	size_t optionSize;
	bool vertical;                  /* the manifest's mirror mode: vertical (else horizontal) */
	char mirror[12];                /* the manifest's mirror mode as written ("" when none) */
	int32_t audio;                  /* the expansion sound's output, added to the APU's sample */
	_Alignas(8) uint8_t state[8192];  /* the board's own state (board.h's BOARD_STATE) */
} NesCart;

typedef struct
{
	M6502 cpu;
	uint8_t ram[2048];

	/* ares's CPU::IO, but for the interrupt lines, which the core keeps */
	bool oddCycle, dmcDMAPending, dmcDummyRead, oamDMAPending;
	uint8_t oamDMAPage, openBus;
	bool rwLine;

	NesPad pad[2];
	NesPpu ppu;
	NesApu apu;
	NesCart cart;

	uint64_t cycles;                /* CPU cycles the board ran */
	uint64_t frames;                /* frames ended */
	int16_t samples[NES_SAMPLES_MAX];
	int sampleCount;                /* this frame's */

	void (*frameEnded)(void);       /* the PPU entered the vertical blank (line 241): set by the host */
	uint64_t dmaCycles;             /* cycles the DMAs took from the CPU */

	/* the lazy model (nes_machine.c sets it): the CPU's accesses to memory count their cycle in 'pending', which
	   the board runs where it is caught up (nes_catch_up); register accesses catch it up first; DMAs run where
	   they start */
	bool lazy;
	uint64_t pending;
	// the lazy model's samplings of the interrupt lines: where the core samples them (onPoll), the board is
	// behind; the place is noted as a count of the CPU's accesses, and the lines are read when the board gets
	// there. [1] the instruction's sampling, [0] a taken branch's early look at the IRQ
	uint64_t accesses;              // the CPU's accesses the board ran
	bool pendingWrites[NES_PENDING_MAX];  // which of the owed accesses are writes (by accesses % NES_PENDING_MAX)
	struct { uint64_t at; bool seen, i, nmi, irq; } polls[2];
	uint8_t pollKind;               // [1]'s M6502_POLL_...
	bool pollBranch;                // [0] goes with [1]
} Nes;

extern Nes nes;

/* the cartridge: 'name' is the game's, or NULL when it came from an iNES header */
bool nes_load(const uint8_t *data, size_t size, char *why, size_t whySize);
void nes_power(void);
void nes_cycle(void);                               /* one CPU cycle of the board (APU, cartridge, 3 PPU dots) */
void nes_set_buttons(int pad, uint8_t buttons);     /* pad 1 or 2 */

/* the CPU's bus as the core uses it (ares's CPU::read and CPU::write: the DMAs, then the access, then a cycle) */
uint8_t nes_cpu_read(void *user, uint16_t address);
void nes_cpu_write(void *user, uint16_t address, uint8_t data);
uint8_t nes_bus_read(uint16_t address);             /* ares's readBus: the access only */
void nes_bus_write(uint16_t address, uint8_t data); /* ares's writeBus */
uint8_t nes_peek(uint16_t address);                 /* work RAM, cartridge RAM and ROM; open bus elsewhere */
void nes_dma(uint16_t address, bool dummyReads);    /* ares's CPU::dma: OAM and DMC DMA */
void nes_catch_up(void);                            /* the lazy model: the board runs the cycles it owes */
void nes_owe(bool write);                            /* the lazy model: a cycle of the CPU's the board does not see
                                                       (a readable C's access to memory): owed */
bool nes_board_register(uint16_t address, bool write);  /* an access the board's state answers or changes */
int nes_prg_bank(uint16_t address);                 /* the 8 KB PRG-ROM bank at $8000-$FFFF (-1 below $8000) */

/* the PPU */
void ppu_power(void);
void ppu_dot(void);
uint8_t ppu_read_io(uint16_t address);
void ppu_write_io(uint16_t address, uint8_t data);
uint32_t nes_palette(uint16_t color);               /* 0x00RRGGBB of a 9-bit colour (ares's NTSC model) */

/* the APU */
void apu_init(void);
void apu_power(void);
void apu_tick(void);
uint8_t apu_read_io(uint16_t address);
void apu_write_io(uint16_t address, uint8_t data);

/* the cartridge (board.c) */
void cart_power(void);
void cart_tick(void);
uint8_t cart_read_prg(uint16_t address, uint8_t data);
void cart_write_prg(uint16_t address, uint8_t data);
uint8_t cart_read_chr(uint16_t address);
void cart_write_chr(uint16_t address, uint8_t data);
void cart_ppu_address_bus(uint16_t address);
void cart_scanline(uint32_t y);
bool cart_is_register(uint16_t address, bool write);  /* the lazy model: an access the board must be caught up for */
const char *nes_board_name(void);                  /* the board's chip or kind and ares's board name */

#endif
