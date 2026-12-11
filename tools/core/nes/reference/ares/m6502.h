/*
 * The MOS 6502 core of the NES's CPU (the Ricoh 2A03: a 6502 without decimal mode), for nesref.
 *
 * Ported to C from ares (https://github.com/ares-emulator/ares, commit 99a40a4):
 * ares/component/processor/mos6502/ (the core), with the interrupt lines of ares/fc/cpu/timing.cpp (lastCycle,
 * cancelNmi, delayIrq, irqPending, nmi), which the core keeps here. ares's licence:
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
 * - Every bus cycle goes through two callbacks (read, write) with the 'user' pointer: the board's in nesref, a
 *   recording memory in the oracle (oracle_6502_step.c). ares's virtual functions are those callbacks.
 * - An interrupt is its own step (m6502_run returns after it), as LakeSnes's cpu_runOpcode does: the instruction
 *   that follows always runs before another interrupt can be taken, as in ares, where the two are one step.
 * - Four hooks, marked NES_TO_C, for this project (as LakeSnes's SNES_TO_C hooks): onInstruction before each
 *   instruction (traces), runTranslated in place of the core's next instruction (a game's translated C),
 *   mayInterrupt before an interrupt may be taken (interrupts only where a block of the C starts), and onPoll
 *   where the core samples its interrupt lines, told what it samples in pollKind (the oracle marks it; the lazy model
 *   notes the place and decides at the next block's start).
 * - A taken branch makes its dummy reads where the 6502 does (also marked NES_TO_C): the byte after the operand,
 *   then, when the page is crossed, the target in the old page. With that, every access of every official opcode
 *   (and of the stable unofficial ones) is the same as MAME's 6502 core's (nes/oracle/oracle_rp2a03_step). The
 *   unstable unofficial opcodes (ANE, LAS, SHA, SHX, SHY, TAS) keep ares's model, which is not MAME's.
 */
#ifndef NES_M6502_H
#define NES_M6502_H

#include <stdbool.h>
#include <stdint.h>

typedef struct M6502 M6502;

struct M6502
{
	uint8_t a, x, y, s;
	bool c, z, i, d, v, n;          // the status register's flags (bits 0 1 2 3 6 7)
	uint16_t pc;
	uint16_t mar;                   // the address of the instruction's operand (ares's MAR)
	uint8_t mdr;                    // the data of its last access (ares's MDR)
	bool bcd;                       // decimal mode in ADC and SBC (false: the 2A03)

	// the interrupt lines (ares's CPU::IO): the NMI's edge, the IRQ lines (a bit each: 1 the cartridge's, 2 the
	// APU's), what the last sampling found, and the reset
	bool nmiPending;
	uint8_t irqLines;
	bool interruptPending;
	bool resetPending;
	bool justInterrupted;           // (the step before was an interrupt: an instruction runs now)
	uint8_t pollKind;               // NES_TO_C: what onPoll's sampling is (M6502_POLL_...)

	// the bus
	void *user;
	uint8_t (*read)(void *user, uint16_t address);
	void (*write)(void *user, uint16_t address, uint8_t data);

	// NES_TO_C: hooks (NULL for none)
	void *hookUser;
	void (*onInstruction)(void *hookUser, M6502 *cpu);      // before each instruction (not an interrupt)
	bool (*runTranslated)(void *hookUser, M6502 *cpu);      // true: it ran the instruction at PC itself
	bool (*mayInterrupt)(void *hookUser, M6502 *cpu);       // asked before every step: false defers an interrupt
	bool (*onPoll)(void *hookUser, M6502 *cpu);             // where the lines are sampled: false skips it
};

// NES_TO_C: the samplings onPoll is told of (M6502.pollKind): ares's lastCycle (IRQ and NMI), cancelNmi (the IRQ
// only), delayIrq (the NMI only), and, in a taken branch that stays in its page, the IRQ's early look that decides
// between lastCycle and delayIrq (its return value is ignored: the core looks there whatever it says)
enum { M6502_POLL_LAST, M6502_POLL_CANCEL_NMI, M6502_POLL_DELAY_IRQ, M6502_POLL_BRANCH };

void m6502_init(M6502 *cpu, void *user, uint8_t (*read)(void *, uint16_t), void (*write)(void *, uint16_t, uint8_t));
void m6502_power(M6502 *cpu);           // the registers as ares powers them, and a reset pending
void m6502_run(M6502 *cpu);             // one step: an interrupt (or the reset), or one instruction
void m6502_instruction(M6502 *cpu);     // one instruction at PC, whatever is pending (the oracle)

static inline uint8_t m6502_status(const M6502 *cpu)
{
	return (uint8_t)(cpu->c | cpu->z << 1 | cpu->i << 2 | cpu->d << 3 | cpu->v << 6 | cpu->n << 7);
}

static inline void m6502_set_status(M6502 *cpu, uint8_t p)
{
	cpu->c = p & 1;
	cpu->z = p >> 1 & 1;
	cpu->i = p >> 2 & 1;
	cpu->d = p >> 3 & 1;
	cpu->v = p >> 6 & 1;
	cpu->n = p >> 7 & 1;
}

// ares's CPU::irqPending: a line held and I clear
static inline bool m6502_irq_pending(const M6502 *cpu)
{
	return cpu->irqLines && !cpu->i;
}

#endif
