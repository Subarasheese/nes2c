/**
 *    Name:        nes_runtime.h
 *    Description: what a game's readable C (tools/core/nes/decompile_6502.py) runs on: the NES board of the
 *                 reference (nes/reference/, ares's Famicom core in C) and the lazy model's timing
 *
 *    The C is the game's code, function by function; the board under it is the reference's, so the C's state is the
 *    console's: work RAM is nes.ram (RAM8, ram), the registers are reached through the bus (nes_read8, nes_write8).
 *    The C keeps the lazy model's timing (nes_machine.h), which the reference keeps with --lazy --leaders: each
 *    block's cycles are owed at its start (nes_block), an access to a register catches the board up and takes its
 *    cycle, and an interrupt is taken only where a block starts, when the lines were seen where the 6502 samples
 *    them (before the last cycle of the instruction before; a taken branch's look at the IRQ before its operand
 *    read). Code the C does not have runs on the reference's core (core_call): counted, to be driven to zero.
 */
#ifndef NES_RUNTIME_H
#define NES_RUNTIME_H

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "nes_machine.h"

/* memory the C reads and writes itself: work RAM (its mirrors at their one place), cartridge RAM, the ROM's fixed
   windows (by the mapper's banks now) */
/* (a variable of the board's memory below $8000: work RAM and its mirrors below $2000, the cartridge's RAM from
   $6000, which a game with cartridge RAM keeps variables in too) */
static inline uint8_t *nes_ram_at(uint16_t address)
{
	if (address < 0x6000u)
		return &nes.ram[address & 0x7FFu];
	return &nes.cart.prgRam[(address - 0x6000u) & (uint32_t)nes.cart.prgRamMask];
}
#define RAM8(address) (*nes_ram_at((uint16_t)(address)))
#define ram(address) nes_ram_at((uint16_t)(address))
#define CRAM8(address) (nes.cart.prgRam[((uint16_t)(address) - 0x6000u) & (uint32_t)nes.cart.prgRamMask])
#define ROM8(address) prg_read8((uint16_t)(address))
/* a zero page variable read by index: the 6502's index wraps in the zero page */
#define ZP(name, index) (nes.ram[((name##_ADDRESS) + (index)) & 0xFFu])
#define RAM_WRAP(name, index) (nes.ram[((name##_ADDRESS) + (index)) & 0x7FFu])  /* work RAM past $07FF: its mirror */
/* a 16-bit value from its high and low bytes (a two-byte sum's operands: decompile_6502.py) */
#define WORD(high, low) ((uint16_t)((uint16_t)(high) << 8 | (low)))
/* a table in a fixed window: its bytes in the cartridge's PRG-ROM (the fixed windows' banks follow each other) */
#define rom(address) (&nes.cart.prg[(size_t)nes_prg_bank((uint16_t)(address)) << 13 | ((address) & 0x1FFFu)])

/* the game's entries, the C of the functions at the vectors (vectors.c) */
void game_reset(void);
void game_nmi(void);
void game_irq(void);

/* the lazy model. A block of the C starts with BLOCK(place): its cycles, and whether the block before it ended with
   a taken branch to it, are in timing.c (decompile_6502.py's), not in the C. Built with NES_NO_TIMING, the C keeps
   only each block's own cycles (no branch's, no page crossing's): the game plays, not to the cycle (for reading
   it and porting it; the frame check builds it without) */
typedef struct
{
	uint32_t place;
	uint32_t runs;                  /* its first run of cycles in nes_runs, owed where it starts; each next one is owed
	                                   after the runtime's next call (a bus access, page_cross, a dummy read) */
	uint16_t count;                 /* how many runs */
	uint32_t taken;                 /* where its branch goes when taken (0: it ends with none) */
	uint8_t crossed;                /* ... to another page */
	uint32_t then;                  /* the block that always starts right after it, BLOCK() left out of the C (0: none) */
} NesBlockTiming;
typedef struct
{
	uint16_t cycles;
	uint32_t writes;                /* where their bits start in nes_writes (1: a write, 0: a read) */
} NesRun;
extern const NesBlockTiming nes_timing[];
extern const unsigned nes_timing_count;
extern const NesRun nes_runs[];
extern const uint8_t nes_writes[];
#define BLOCK(place) nes_block_at(place)
void nes_block_at(uint32_t place);
void nes_block(uint32_t place, unsigned cycles);    /* a block starts: interrupts, then its cycles are owed */
void cycles(unsigned count);                        /* cycles owed (accesses the board does not see) */
void page_cross(uint32_t crossed);                  /* an indexed read's page crossing: its cycle when it crosses */
void branch_taken(void);                            /* a taken branch in its page: its cycle; the IRQ's early look */
void branch_taken_far(void);                        /* a taken branch to another page: its two cycles */

/* the bus: registers (the board catches up, the access takes its cycle), or what the C cannot place */
uint8_t nes_read8(uint16_t address);
void nes_write8(uint16_t address, uint8_t value);
void nes_dummy_read(uint16_t address);              /* a read whose value nothing uses, where it may be a register */
void nes_dummy_read_if(uint32_t condition, uint16_t address);
uint8_t prg_read8(uint16_t address);                /* a byte of the ROM as mapped now, without its cycle */

/* the 6502's flags the board sees */
static inline uint32_t interrupts_disabled(void) { return nes.cpu.i; }
static inline uint32_t decimal_flag(void) { return nes.cpu.d; }
void set_interrupts_disabled(uint32_t value);
void set_interrupts_disabled_late(uint32_t value);  /* SEI, CLI, PLP right before a block: its sampling saw the old I */
static inline void set_decimal_flag(uint32_t value) { nes.cpu.d = value & 1; }

/* code the C does not have: the reference's core runs it, from 'target' until it returns */
void core_call(uint16_t target, uint32_t a, uint32_t x, uint32_t y, uint32_t n, uint32_t v, uint32_t z, uint32_t c);
void core_interrupt(uint16_t target);                /* an interrupt handler on the core, to its RTI */
void core_jump(uint16_t target);                     /* code that never returns (the reset) on the core, for good */
void core_call_at(uint16_t target, uint16_t back, uint16_t after, uint32_t a, uint32_t x, uint32_t y, uint32_t n,
                  uint32_t v, uint32_t z, uint32_t c);
void core_stack(uint8_t s);                         /* the C's TXS of a constant */
uint32_t core_register(int index);                  /* 0 A, 1 X, 2 Y after core_call; 3 the core's S */
uint32_t core_flag(int index);                      /* 0 N, 1 V, 2 Z, 3 C after core_call */
void invalid_jump(uint32_t value);                  /* a jump through a table to a place the discovery did not find */
void not_decompiled(uint16_t address);

/* the host (nesref with NES_READABLE): the core's reset, then the game's C; never returns */
void nes_readable_run(void);
extern uint64_t nes_core_instructions;              /* instructions core_call ran on the core */
void nes_core_report(FILE *out);                    /* where they ran from, the most first */

#endif
