/*
 * The MOS 6502 core, ported to C from ares (commit 99a40a4): ares/component/processor/mos6502/ (addresses.cpp,
 * algorithms.cpp, instruction.cpp, instructions.cpp, memory.cpp, mos6502.cpp) and the interrupt lines of
 * ares/fc/cpu/timing.cpp. See m6502.h for ares's licence and what differs.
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
 */
#include "m6502.h"

#include <stddef.h>

// ---- the bus (memory.cpp) ----

static inline uint8_t rd(M6502 *c, uint16_t address) { return c->read(c->user, address); }
static inline void wr(M6502 *c, uint16_t address, uint8_t data) { c->write(c->user, address, data); }

// ---- the interrupt lines (ares/fc/cpu/timing.cpp) ----

static inline bool poll(M6502 *c)
{
	return !c->onPoll || c->onPoll(c->hookUser, c);   // NES_TO_C: the oracle marks it; the lazy model notes it
}

// ares's L: the lines sampled before the last cycle
static void lastCycle(M6502 *c)
{
	c->pollKind = M6502_POLL_LAST;
	if (poll(c))
		c->interruptPending = m6502_irq_pending(c) || c->nmiPending;
}

static void cancelNmi(M6502 *c)
{
	c->pollKind = M6502_POLL_CANCEL_NMI;
	if (poll(c))
		c->interruptPending = m6502_irq_pending(c);
}

static void delayIrq(M6502 *c)
{
	c->pollKind = M6502_POLL_DELAY_IRQ;
	if (poll(c))
		c->interruptPending = c->nmiPending;
}

static void nmiVector(M6502 *c, uint16_t *vector)
{
	if (c->nmiPending)
	{
		c->nmiPending = false;
		*vector = 0xfffa;
	}
}

#define L lastCycle(c);

static void idle(M6502 *c) { rd(c, c->pc); }
static void idleZeroPage(M6502 *c, uint8_t address) { rd(c, address); }

static void idlePageCrossed(M6502 *c, uint16_t x, uint16_t y)
{
	if (x >> 8 == y >> 8)
		return;
	rd(c, (uint16_t)((x & 0xff00) | (y & 0x00ff)));
}

static void idlePageAlways(M6502 *c, uint16_t x, uint16_t y)
{
	rd(c, (uint16_t)((x & 0xff00) | (y & 0x00ff)));
}

static uint8_t operand(M6502 *c) { return rd(c, c->pc++); }
static uint8_t load(M6502 *c, uint8_t address) { return rd(c, address); }
static void push(M6502 *c, uint8_t data) { wr(c, 0x0100 | c->s--, data); }
static uint8_t pull(M6502 *c) { return rd(c, 0x0100 | ++c->s); }

#define PCH ((uint8_t)(c->pc >> 8))
#define PCL ((uint8_t)c->pc)
#define SET_PCL(v) (c->pc = (uint16_t)((c->pc & 0xff00) | (v)))
#define SET_PCH(v) (c->pc = (uint16_t)((c->pc & 0x00ff) | (v) << 8))

// ---- addressing modes (addresses.cpp) ----

typedef uint16_t (*Address)(M6502 *c);

static uint16_t addressAbsolute(M6502 *c)
{
	uint16_t absolute = operand(c);
	absolute |= operand(c) << 8;
	return absolute;
}

static uint16_t addressAbsoluteJMP(M6502 *c)
{
	uint16_t absolute = operand(c);
	// JMP Indirect last cycle
L	absolute |= operand(c) << 8;
	return absolute;
}

static uint16_t addressAbsoluteXRead(M6502 *c)
{
	uint16_t absolute = operand(c);
	absolute |= operand(c) << 8;
	idlePageCrossed(c, absolute, (uint16_t)(absolute + c->x));
	return (uint16_t)(absolute + c->x);
}

static uint16_t addressAbsoluteXWrite(M6502 *c)
{
	uint16_t absolute = operand(c);
	absolute |= operand(c) << 8;
	idlePageAlways(c, absolute, (uint16_t)(absolute + c->x));
	return (uint16_t)(absolute + c->x);
}

static uint16_t addressAbsoluteYRead(M6502 *c)
{
	uint16_t absolute = operand(c);
	absolute |= operand(c) << 8;
	idlePageCrossed(c, absolute, (uint16_t)(absolute + c->y));
	return (uint16_t)(absolute + c->y);
}

static uint16_t addressAbsoluteYWrite(M6502 *c)
{
	uint16_t absolute = operand(c);
	absolute |= operand(c) << 8;
	idlePageAlways(c, absolute, (uint16_t)(absolute + c->y));
	return (uint16_t)(absolute + c->y);
}

static uint16_t addressImmediate(M6502 *c) { return c->pc++; }
static uint16_t addressImplied(M6502 *c) { return c->pc; }

static uint16_t addressIndirect(M6502 *c)
{
	uint16_t absolute = operand(c);
	absolute |= operand(c) << 8;
	uint16_t indirect = rd(c, absolute);
	absolute = (uint16_t)((absolute & 0xff00) | ((absolute + 1) & 0x00ff));
	// JMP Indirect last cycle
L	indirect |= rd(c, absolute) << 8;
	return indirect;
}

static uint16_t addressIndirectX(M6502 *c)
{
	uint8_t zeroPage = operand(c);
	idleZeroPage(c, zeroPage);
	uint16_t absolute = load(c, (uint8_t)(zeroPage + c->x));
	absolute |= load(c, (uint8_t)(zeroPage + c->x + 1)) << 8;
	return absolute;
}

static uint16_t addressIndirectYRead(M6502 *c)
{
	uint16_t zeroPage = operand(c);
	uint16_t absolute = load(c, (uint8_t)(zeroPage + 0));
	absolute |= load(c, (uint8_t)(zeroPage + 1)) << 8;
	idlePageCrossed(c, absolute, (uint16_t)(absolute + c->y));
	return (uint16_t)(absolute + c->y);
}

static uint16_t addressIndirectYWrite(M6502 *c)
{
	uint8_t zeroPage = operand(c);
	uint16_t absolute = load(c, (uint8_t)(zeroPage + 0));
	absolute |= load(c, (uint8_t)(zeroPage + 1)) << 8;
	idlePageAlways(c, absolute, (uint16_t)(absolute + c->y));
	return (uint16_t)(absolute + c->y);
}

static uint16_t addressRelative(M6502 *c) { return c->pc++; }
static uint16_t addressZeroPage(M6502 *c) { return operand(c); }

static uint16_t addressZeroPageX(M6502 *c)
{
	uint8_t zeropage = operand(c);
	idleZeroPage(c, zeropage);
	zeropage += c->x;
	return zeropage;
}

static uint16_t addressZeroPageY(M6502 *c)
{
	uint8_t zeropage = operand(c);
	idleZeroPage(c, zeropage);
	zeropage += c->y;
	return zeropage;
}

// ---- algorithms (algorithms.cpp) ----

typedef void (*Algorithm)(M6502 *c);

#define NZ(value) (c->z = (uint8_t)(value) == 0, c->n = ((value) >> 7) & 1)

static void algorithmADC(M6502 *c)
{
	uint8_t i = c->mdr;
	int16_t o = (int16_t)(c->a + i + c->c);
	if (!c->bcd || !c->d)
	{
		c->c = (o >> 8) & 1;
		c->z = (uint8_t)o == 0;
		c->n = (o >> 7) & 1;
		c->v = (~(c->a ^ i) & (c->a ^ o) & 0x80) != 0;
	}
	else
	{
		idle(c);
		c->z = (uint8_t)o == 0;
		o = (int16_t)((c->a & 0x0f) + (i & 0x0f) + (c->c << 0));
		if (o > 0x09) o += 0x06;
		c->c = o > 0x0f;
		o = (int16_t)((c->a & 0xf0) + (i & 0xf0) + (c->c << 4) + (o & 0x0f));
		c->n = (o >> 7) & 1;
		c->v = (~(c->a ^ i) & (c->a ^ o) & 0x80) != 0;
		if (o > 0x9f) o += 0x60;
		c->c = o > 0xff;
	}
	c->a = (uint8_t)o;
}

static void algorithmAND(M6502 *c) { c->a &= c->mdr; NZ(c->a); }

static void algorithmASLA(M6502 *c)
{
	c->c = c->a >> 7;
	c->a <<= 1;
	NZ(c->a);
}

static void algorithmASLM(M6502 *c)
{
	c->c = c->mdr >> 7;
	c->mdr <<= 1;
	NZ(c->mdr);
}

static void algorithmBranch(M6502 *c, bool take)
{
	if (!take)
	{
L		c->mdr = rd(c, c->mar);      // dummy relative read
	}
	else
	{
		c->pollKind = M6502_POLL_BRANCH;
		if (c->onPoll)
			c->onPoll(c->hookUser, c);                  // NES_TO_C: the lazy model notes where it looks
		bool irq = m6502_irq_pending(c);
		c->mdr = rd(c, c->mar);
		uint16_t newPC = (uint16_t)(c->pc + (int8_t)c->mdr);
		bool pageCrossed = newPC >> 8 != c->pc >> 8;

		// NES_TO_C: the dummy reads where the 6502 makes them (MAME's core, visual6502): the byte after the
		// operand while the low byte is added, then, if the page is crossed, the target in the old page; ares reads
		// the target in the old page and then the target (the same number of cycles)
		if (pageCrossed)
		{
			rd(c, c->pc);
L			rd(c, (uint16_t)((c->pc & 0xff00) | (newPC & 0x00ff)));
			c->pc = newPC;
		}
		else
		{
			// a taken non-page-crossing branch ignores IRQ/NMI during its last clock, so that next instruction
			// executes before the IRQ
			if (!irq)
				delayIrq(c);
			else
				lastCycle(c);

			rd(c, c->pc);
			c->pc = newPC;
		}
	}
}

static void algorithmBCC(M6502 *c) { algorithmBranch(c, c->c == 0); }
static void algorithmBCS(M6502 *c) { algorithmBranch(c, c->c == 1); }
static void algorithmBEQ(M6502 *c) { algorithmBranch(c, c->z == 1); }
static void algorithmBMI(M6502 *c) { algorithmBranch(c, c->n == 1); }
static void algorithmBNE(M6502 *c) { algorithmBranch(c, c->z == 0); }
static void algorithmBPL(M6502 *c) { algorithmBranch(c, c->n == 0); }
static void algorithmBVC(M6502 *c) { algorithmBranch(c, c->v == 0); }
static void algorithmBVS(M6502 *c) { algorithmBranch(c, c->v == 1); }

static void algorithmBIT(M6502 *c)
{
	c->z = (c->a & c->mdr) == 0;
	c->v = (c->mdr >> 6) & 1;
	c->n = (c->mdr >> 7) & 1;
}

static void algorithmBRK(M6502 *c)
{
	c->mdr = rd(c, c->mar);         // dummy implied read
	c->pc++;
	push(c, PCH);
	push(c, PCL);

	uint16_t vector = 0xfffe;
	nmiVector(c, &vector);

	push(c, m6502_status(c) | 0x30);
	c->i = 1;

	SET_PCL(rd(c, vector++));
	cancelNmi(c);
	SET_PCH(rd(c, vector++));
}

static void algorithmCLC(M6502 *c) { c->c = 0; }
static void algorithmCLD(M6502 *c) { c->d = 0; }
static void algorithmCLI(M6502 *c) { c->i = 0; }
static void algorithmCLV(M6502 *c) { c->v = 0; }

static void compare(M6502 *c, uint8_t r)
{
	uint16_t o = (uint16_t)((r - c->mdr) & 0x1ff);
	c->c = !((o >> 8) & 1);
	c->z = (uint8_t)o == 0;
	c->n = (o >> 7) & 1;
}

static void algorithmCMP(M6502 *c) { compare(c, c->a); }
static void algorithmCPX(M6502 *c) { compare(c, c->x); }
static void algorithmCPY(M6502 *c) { compare(c, c->y); }

static void algorithmDEC(M6502 *c) { c->mdr--; NZ(c->mdr); }
static void algorithmDEX(M6502 *c) { c->x--; NZ(c->x); }
static void algorithmDEY(M6502 *c) { c->y--; NZ(c->y); }
static void algorithmEOR(M6502 *c) { c->a ^= c->mdr; NZ(c->a); }
static void algorithmINC(M6502 *c) { c->mdr++; NZ(c->mdr); }
static void algorithmINX(M6502 *c) { c->x++; NZ(c->x); }
static void algorithmINY(M6502 *c) { c->y++; NZ(c->y); }
static void algorithmJMP(M6502 *c) { c->pc = c->mar; }

static void algorithmJSR(M6502 *c)
{
	uint16_t target = operand(c);
	c->mdr = rd(c, 0x0100 | c->s);  // dummy stack read
	push(c, PCH);
	push(c, PCL);
L	target |= operand(c) << 8;
	c->pc = target;
}

static void algorithmLDA(M6502 *c) { c->a = c->mdr; NZ(c->a); }
static void algorithmLDX(M6502 *c) { c->x = c->mdr; NZ(c->x); }
static void algorithmLDY(M6502 *c) { c->y = c->mdr; NZ(c->y); }

static void algorithmLSRA(M6502 *c)
{
	c->c = c->a & 1;
	c->a >>= 1;
	NZ(c->a);
}

static void algorithmLSRM(M6502 *c)
{
	c->c = c->mdr & 1;
	c->mdr >>= 1;
	NZ(c->mdr);
}

static void algorithmNOP(M6502 *c) { (void)c; }
static void algorithmORA(M6502 *c) { c->a |= c->mdr; NZ(c->a); }

static void algorithmPHA(M6502 *c)
{
	rd(c, c->mar);                  // dummy implied read
L	push(c, c->a);
}

static void algorithmPHP(M6502 *c)
{
	c->mdr = rd(c, c->mar);         // dummy implied read
L	push(c, m6502_status(c) | 0x30);
}

static void algorithmPLA(M6502 *c)
{
	c->mdr = rd(c, c->mar);         // dummy implied read
	c->mdr = rd(c, 0x0100 | c->s);  // dummy stack read
L	c->a = pull(c);
	NZ(c->a);
}

static void algorithmPLP(M6502 *c)
{
	c->mdr = rd(c, c->mar);         // dummy implied read
	c->mdr = rd(c, 0x0100 | c->s);  // dummy stack read
L	m6502_set_status(c, pull(c));
}

static void algorithmROLA(M6502 *c)
{
	bool carry = c->c;
	c->c = c->a >> 7;
	c->a = (uint8_t)(c->a << 1 | carry);
	NZ(c->a);
}

static void algorithmROLM(M6502 *c)
{
	bool carry = c->c;
	c->c = c->mdr >> 7;
	c->mdr = (uint8_t)(c->mdr << 1 | carry);
	NZ(c->mdr);
}

static void algorithmRORA(M6502 *c)
{
	bool carry = c->c;
	c->c = c->a & 1;
	c->a = (uint8_t)(c->a >> 1 | carry << 7);
	NZ(c->a);
}

static void algorithmRORM(M6502 *c)
{
	bool carry = c->c;
	c->c = c->mdr & 1;
	c->mdr = (uint8_t)(c->mdr >> 1 | carry << 7);
	NZ(c->mdr);
}

static void algorithmRTI(M6502 *c)
{
	c->mdr = rd(c, c->mar);         // dummy implied read
	c->mdr = rd(c, 0x0100 | c->s);  // dummy stack read
	m6502_set_status(c, pull(c));
	SET_PCL(pull(c));
L	SET_PCH(pull(c));
}

static void algorithmRTS(M6502 *c)
{
	c->mdr = rd(c, c->mar);         // dummy implied read
	c->mdr = rd(c, 0x0100 | c->s);  // dummy stack read
	SET_PCL(pull(c));
	SET_PCH(pull(c));
L	idle(c);
	c->pc++;
}

static void algorithmSBC(M6502 *c)
{
	uint8_t i = (uint8_t)~c->mdr;
	int16_t o = (int16_t)(c->a + i + c->c);
	if (!c->bcd || !c->d)
	{
		c->c = (o >> 8) & 1;
		c->z = (uint8_t)o == 0;
		c->n = (o >> 7) & 1;
		c->v = (~(c->a ^ i) & (c->a ^ o) & 0x80) != 0;
	}
	else
	{
		idle(c);
		c->z = (uint8_t)o == 0;
		o = (int16_t)((c->a & 0x0f) + (i & 0x0f) + (c->c << 0));
		if (o <= 0x0f) o -= 0x06;
		c->c = o > 0x0f;
		o = (int16_t)((c->a & 0xf0) + (i & 0xf0) + (c->c << 4) + (o & 0x0f));
		c->n = (o >> 7) & 1;
		c->v = (~(c->a ^ i) & (c->a ^ o) & 0x80) != 0;
		if (o <= 0xff) o -= 0x60;
		c->c = o > 0xff;
	}
	c->a = (uint8_t)o;
}

static void algorithmSEC(M6502 *c) { c->c = 1; }
static void algorithmSED(M6502 *c) { c->d = 1; }
static void algorithmSEI(M6502 *c) { c->i = 1; }
static void algorithmSTA(M6502 *c) { c->mdr = c->a; }
static void algorithmSTX(M6502 *c) { c->mdr = c->x; }
static void algorithmSTY(M6502 *c) { c->mdr = c->y; }
static void algorithmTAX(M6502 *c) { c->x = c->a; NZ(c->x); }
static void algorithmTAY(M6502 *c) { c->y = c->a; NZ(c->y); }
static void algorithmTSX(M6502 *c) { c->x = c->s; NZ(c->x); }
static void algorithmTXA(M6502 *c) { c->a = c->x; NZ(c->a); }
static void algorithmTXS(M6502 *c) { c->s = c->x; }
static void algorithmTYA(M6502 *c) { c->a = c->y; NZ(c->a); }

// unofficial algorithms
static void algorithmAAC(M6502 *c)
{
	c->a &= c->mdr;
	c->c = c->a >> 7;
	NZ(c->a);
}

static void algorithmAAX(M6502 *c) { c->mdr = c->a & c->x; }

// Highly unstable (ares): A = (A | $FF) & X & operand
static void algorithmANE(M6502 *c)
{
	c->a = (uint8_t)((c->a | 0xff) & c->x & c->mdr);
	NZ(c->a);
}

static void algorithmARR(M6502 *c)
{
	c->a = (uint8_t)(((c->a & c->mdr) >> 1) | (c->c << 7));
	c->c = (c->a >> 6) & 1;
	NZ(c->a);
	c->v = c->c ^ ((c->a >> 5) & 1);
}

static void algorithmASR(M6502 *c)
{
	c->a &= c->mdr;
	c->c = c->a & 1;
	c->a >>= 1;
	NZ(c->a);
}

// Highly unstable (ares): X = A = (A | $FF) & operand
static void algorithmATX(M6502 *c)
{
	c->x = c->a = (uint8_t)((c->a | 0xff) & c->mdr);
	NZ(c->a);
}

static void algorithmAXS(M6502 *c)
{
	c->x &= c->a;
	uint16_t o = (uint16_t)((c->x - c->mdr) & 0x1ff);
	c->c = !((o >> 8) & 1);
	c->x = (uint8_t)o;
	NZ(c->x);
}

static void algorithmDCP(M6502 *c) { c->mdr--; algorithmCMP(c); }
static void algorithmISC(M6502 *c) { c->mdr++; algorithmSBC(c); }

static void algorithmLAS(M6502 *c)
{
	c->s = c->a = c->x = c->mdr & c->s;
	NZ(c->a);
}

static void algorithmLAX(M6502 *c)
{
	c->a = c->x = c->mdr;
	NZ(c->a);
}

static void algorithmRLA(M6502 *c)
{
	bool carry = c->c;
	c->c = c->mdr >> 7;
	c->mdr = (uint8_t)(c->mdr << 1 | carry);
	c->a &= c->mdr;
	NZ(c->a);
}

static void algorithmRRA(M6502 *c)
{
	bool carry = c->c;
	c->c = c->mdr & 1;
	c->mdr = (uint8_t)(c->mdr >> 1 | carry << 7);
	algorithmADC(c);
}

static void algorithmSLO(M6502 *c)
{
	c->c = c->mdr >> 7;
	c->mdr <<= 1;
	c->a |= c->mdr;
	NZ(c->a);
}

static void algorithmSRE(M6502 *c)
{
	c->c = c->mdr & 1;
	c->mdr >>= 1;
	c->a ^= c->mdr;
	NZ(c->a);
}

// unstable (ares): the high byte of the address ANDed in, and the value stored the address's high byte
static void algorithmSXA(M6502 *c)
{
	c->mar = (uint16_t)(((c->x & ((c->mar >> 8) + 1)) << 8) | (c->mar & 0xff));
	c->mdr = (uint8_t)(c->mar >> 8);
}

static void algorithmSYA(M6502 *c)
{
	c->mar = (uint16_t)(((c->y & ((c->mar >> 8) + 1)) << 8) | (c->mar & 0xff));
	c->mdr = (uint8_t)(c->mar >> 8);
}

static void algorithmTAS(M6502 *c)
{
	c->s = c->a & c->x;
	c->mdr = (uint8_t)(c->a & c->x & ((((uint16_t)(c->mar - c->y)) >> 8) + 1));
}

// These instructions freeze the CPU (ares): the same opcode is fetched again and again
static void algorithmJAM(M6502 *c) { c->pc--; }

// ---- instruction kinds (instructions.cpp) ----

static void instructionNone(M6502 *c, Address mode, Algorithm alg)
{
	c->mar = mode(c);
	alg(c);
}

static void instructionLoad(M6502 *c, Address mode, Algorithm alg)
{
	c->mar = mode(c);
L	c->mdr = rd(c, c->mar);
	alg(c);
}

static void instructionStore(M6502 *c, Address mode, Algorithm alg)
{
	c->mar = mode(c);
	alg(c);
L	wr(c, c->mar, c->mdr);
}

static void instructionModify(M6502 *c, Address mode, Algorithm alg)
{
	c->mar = mode(c);
	c->mdr = rd(c, c->mar);
	wr(c, c->mar, c->mdr);          // dummy write
	alg(c);
L	wr(c, c->mar, c->mdr);
}

// ---- instruction.cpp ----

static void interrupt(M6502 *c)
{
	idle(c);
	idle(c);
	push(c, PCH);
	push(c, PCL);
	uint16_t vector = 0xfffe;
	nmiVector(c, &vector);
	push(c, m6502_status(c) | 0x20);
	c->i = 1;
	SET_PCL(rd(c, vector++));
L	SET_PCH(rd(c, vector++));
}

static void reset(M6502 *c)
{
	idle(c);
	idle(c);
	rd(c, 0x0100 | c->s--);         // dummy push (PCH)
	rd(c, 0x0100 | c->s--);         // dummy push (PCL)
	uint16_t vector = 0xfffc;
	rd(c, 0x0100 | c->s--);         // dummy push (P)
	c->i = 1;
	SET_PCL(rd(c, vector++));
L	SET_PCH(rd(c, vector++));
}

#define op(id, kind, mode, alg) case id: instruction##kind(c, address##mode, algorithm##alg); return;

void m6502_instruction(M6502 *c)
{
	switch (operand(c))
	{
	op(0x00, None,   Implied,        BRK)
	op(0x01, Load,   IndirectX,      ORA)
	op(0x02, None,   Implied,        JAM)
	op(0x03, Modify, IndirectX,      SLO)
	op(0x04, Load,   ZeroPage,       NOP)
	op(0x05, Load,   ZeroPage,       ORA)
	op(0x06, Modify, ZeroPage,       ASLM)
	op(0x07, Modify, ZeroPage,       SLO)
	op(0x08, None,   Implied,        PHP)
	op(0x09, Load,   Immediate,      ORA)
	op(0x0a, Load,   Implied,        ASLA)
	op(0x0b, Load,   Immediate,      AAC)
	op(0x0c, Load,   Absolute,       NOP)
	op(0x0d, Load,   Absolute,       ORA)
	op(0x0e, Modify, Absolute,       ASLM)
	op(0x0f, Modify, Absolute,       SLO)
	op(0x10, None,   Relative,       BPL)
	op(0x11, Load,   IndirectYRead,  ORA)
	op(0x12, None,   Implied,        JAM)
	op(0x13, Modify, IndirectYWrite, SLO)
	op(0x14, Load,   ZeroPageX,      NOP)
	op(0x15, Load,   ZeroPageX,      ORA)
	op(0x16, Modify, ZeroPageX,      ASLM)
	op(0x17, Modify, ZeroPageX,      SLO)
	op(0x18, Load,   Implied,        CLC)
	op(0x19, Load,   AbsoluteYRead,  ORA)
	op(0x1a, Load,   Implied,        NOP)
	op(0x1b, Modify, AbsoluteYWrite, SLO)
	op(0x1c, Load,   AbsoluteXRead,  NOP)
	op(0x1d, Load,   AbsoluteXRead,  ORA)
	op(0x1e, Modify, AbsoluteXWrite, ASLM)
	op(0x1f, Modify, AbsoluteXWrite, SLO)
	op(0x20, None,   Implied,        JSR)
	op(0x21, Load,   IndirectX,      AND)
	op(0x22, None,   Implied,        JAM)
	op(0x23, Modify, IndirectX,      RLA)
	op(0x24, Load,   ZeroPage,       BIT)
	op(0x25, Load,   ZeroPage,       AND)
	op(0x26, Modify, ZeroPage,       ROLM)
	op(0x27, Modify, ZeroPage,       RLA)
	op(0x28, None,   Implied,        PLP)
	op(0x29, Load,   Immediate,      AND)
	op(0x2a, Load,   Implied,        ROLA)
	op(0x2b, Load,   Immediate,      AAC)
	op(0x2c, Load,   Absolute,       BIT)
	op(0x2d, Load,   Absolute,       AND)
	op(0x2e, Modify, Absolute,       ROLM)
	op(0x2f, Modify, Absolute,       RLA)
	op(0x30, None,   Relative,       BMI)
	op(0x31, Load,   IndirectYRead,  AND)
	op(0x32, None,   Implied,        JAM)
	op(0x33, Modify, IndirectYWrite, RLA)
	op(0x34, Load,   ZeroPageX,      NOP)
	op(0x35, Load,   ZeroPageX,      AND)
	op(0x36, Modify, ZeroPageX,      ROLM)
	op(0x37, Modify, ZeroPageX,      RLA)
	op(0x38, Load,   Implied,        SEC)
	op(0x39, Load,   AbsoluteYRead,  AND)
	op(0x3a, Load,   Implied,        NOP)
	op(0x3b, Modify, AbsoluteYWrite, RLA)
	op(0x3c, Load,   AbsoluteXRead,  NOP)
	op(0x3d, Load,   AbsoluteXRead,  AND)
	op(0x3e, Modify, AbsoluteXWrite, ROLM)
	op(0x3f, Modify, AbsoluteXWrite, RLA)
	op(0x40, None,   Implied,        RTI)
	op(0x41, Load,   IndirectX,      EOR)
	op(0x42, None,   Implied,        JAM)
	op(0x43, Modify, IndirectX,      SRE)
	op(0x44, Load,   ZeroPage,       NOP)
	op(0x45, Load,   ZeroPage,       EOR)
	op(0x46, Modify, ZeroPage,       LSRM)
	op(0x47, Modify, ZeroPage,       SRE)
	op(0x48, None,   Implied,        PHA)
	op(0x49, Load,   Immediate,      EOR)
	op(0x4a, Load,   Implied,        LSRA)
	op(0x4b, Load,   Immediate,      ASR)
	op(0x4c, None,   AbsoluteJMP,    JMP)
	op(0x4d, Load,   Absolute,       EOR)
	op(0x4e, Modify, Absolute,       LSRM)
	op(0x4f, Modify, Absolute,       SRE)
	op(0x50, None,   Relative,       BVC)
	op(0x51, Load,   IndirectYRead,  EOR)
	op(0x52, None,   Implied,        JAM)
	op(0x53, Modify, IndirectYWrite, SRE)
	op(0x54, Load,   ZeroPageX,      NOP)
	op(0x55, Load,   ZeroPageX,      EOR)
	op(0x56, Modify, ZeroPageX,      LSRM)
	op(0x57, Modify, ZeroPageX,      SRE)
	op(0x58, Load,   Implied,        CLI)
	op(0x59, Load,   AbsoluteYRead,  EOR)
	op(0x5a, Load,   Implied,        NOP)
	op(0x5b, Modify, AbsoluteYWrite, SRE)
	op(0x5c, Load,   AbsoluteXRead,  NOP)
	op(0x5d, Load,   AbsoluteXRead,  EOR)
	op(0x5e, Modify, AbsoluteXWrite, LSRM)
	op(0x5f, Modify, AbsoluteXWrite, SRE)
	op(0x60, None,   Implied,        RTS)
	op(0x61, Load,   IndirectX,      ADC)
	op(0x62, None,   Implied,        JAM)
	op(0x63, Modify, IndirectX,      RRA)
	op(0x64, Load,   ZeroPage,       NOP)
	op(0x65, Load,   ZeroPage,       ADC)
	op(0x66, Modify, ZeroPage,       RORM)
	op(0x67, Modify, ZeroPage,       RRA)
	op(0x68, None,   Implied,        PLA)
	op(0x69, Load,   Immediate,      ADC)
	op(0x6a, Load,   Implied,        RORA)
	op(0x6b, Load,   Immediate,      ARR)
	op(0x6c, None,   Indirect,       JMP)
	op(0x6d, Load,   Absolute,       ADC)
	op(0x6e, Modify, Absolute,       RORM)
	op(0x6f, Modify, Absolute,       RRA)
	op(0x70, None,   Relative,       BVS)
	op(0x71, Load,   IndirectYRead,  ADC)
	op(0x72, None,   Implied,        JAM)
	op(0x73, Modify, IndirectYWrite, RRA)
	op(0x74, Load,   ZeroPageX,      NOP)
	op(0x75, Load,   ZeroPageX,      ADC)
	op(0x76, Modify, ZeroPageX,      RORM)
	op(0x77, Modify, ZeroPageX,      RRA)
	op(0x78, Load,   Implied,        SEI)
	op(0x79, Load,   AbsoluteYRead,  ADC)
	op(0x7a, Load,   Implied,        NOP)
	op(0x7b, Modify, AbsoluteYWrite, RRA)
	op(0x7c, Load,   AbsoluteXRead,  NOP)
	op(0x7d, Load,   AbsoluteXRead,  ADC)
	op(0x7e, Modify, AbsoluteXWrite, RORM)
	op(0x7f, Modify, AbsoluteXWrite, RRA)
	op(0x80, Load,   Immediate,      NOP)
	op(0x81, Store,  IndirectX,      STA)
	op(0x82, Load,   Immediate,      NOP)
	op(0x83, Store,  IndirectX,      AAX)
	op(0x84, Store,  ZeroPage,       STY)
	op(0x85, Store,  ZeroPage,       STA)
	op(0x86, Store,  ZeroPage,       STX)
	op(0x87, Store,  ZeroPage,       AAX)
	op(0x88, Load,   Implied,        DEY)
	op(0x89, Load,   Immediate,      NOP)
	op(0x8a, Load,   Implied,        TXA)
	op(0x8b, Load,   Immediate,      ANE)
	op(0x8c, Store,  Absolute,       STY)
	op(0x8d, Store,  Absolute,       STA)
	op(0x8e, Store,  Absolute,       STX)
	op(0x8f, Store,  Absolute,       AAX)
	op(0x90, None,   Relative,       BCC)
	op(0x91, Store,  IndirectYWrite, STA)
	op(0x92, None,   Implied,        JAM)
	op(0x93, Store,  IndirectYWrite, AAX)
	op(0x94, Store,  ZeroPageX,      STY)
	op(0x95, Store,  ZeroPageX,      STA)
	op(0x96, Store,  ZeroPageY,      STX)
	op(0x97, Store,  ZeroPageY,      AAX)
	op(0x98, Load,   Implied,        TYA)
	op(0x99, Store,  AbsoluteYWrite, STA)
	op(0x9a, Load,   Implied,        TXS)
	op(0x9b, Store,  AbsoluteYWrite, TAS)
	op(0x9c, Store,  AbsoluteXWrite, SYA)
	op(0x9d, Store,  AbsoluteXWrite, STA)
	op(0x9e, Store,  AbsoluteYWrite, SXA)
	op(0x9f, Store,  AbsoluteYWrite, AAX)
	op(0xa0, Load,   Immediate,      LDY)
	op(0xa1, Load,   IndirectX,      LDA)
	op(0xa2, Load,   Immediate,      LDX)
	op(0xa3, Load,   IndirectX,      LAX)
	op(0xa4, Load,   ZeroPage,       LDY)
	op(0xa5, Load,   ZeroPage,       LDA)
	op(0xa6, Load,   ZeroPage,       LDX)
	op(0xa7, Load,   ZeroPage,       LAX)
	op(0xa8, Load,   Implied,        TAY)
	op(0xa9, Load,   Immediate,      LDA)
	op(0xaa, Load,   Implied,        TAX)
	op(0xab, Load,   Immediate,      ATX)
	op(0xac, Load,   Absolute,       LDY)
	op(0xad, Load,   Absolute,       LDA)
	op(0xae, Load,   Absolute,       LDX)
	op(0xaf, Load,   Absolute,       LAX)
	op(0xb0, None,   Relative,       BCS)
	op(0xb1, Load,   IndirectYRead,  LDA)
	op(0xb2, None,   Implied,        JAM)
	op(0xb3, Load,   IndirectYRead,  LAX)
	op(0xb4, Load,   ZeroPageX,      LDY)
	op(0xb5, Load,   ZeroPageX,      LDA)
	op(0xb6, Load,   ZeroPageY,      LDX)
	op(0xb7, Load,   ZeroPageY,      LAX)
	op(0xb8, Load,   Implied,        CLV)
	op(0xb9, Load,   AbsoluteYRead,  LDA)
	op(0xba, Load,   Implied,        TSX)
	op(0xbb, Load,   AbsoluteYRead,  LAS)
	op(0xbc, Load,   AbsoluteXRead,  LDY)
	op(0xbd, Load,   AbsoluteXRead,  LDA)
	op(0xbe, Load,   AbsoluteYRead,  LDX)
	op(0xbf, Load,   AbsoluteYRead,  LAX)
	op(0xc0, Load,   Immediate,      CPY)
	op(0xc1, Load,   IndirectX,      CMP)
	op(0xc2, Load,   Immediate,      NOP)
	op(0xc3, Modify, IndirectX,      DCP)
	op(0xc4, Load,   ZeroPage,       CPY)
	op(0xc5, Load,   ZeroPage,       CMP)
	op(0xc6, Modify, ZeroPage,       DEC)
	op(0xc7, Modify, ZeroPage,       DCP)
	op(0xc8, Load,   Implied,        INY)
	op(0xc9, Load,   Immediate,      CMP)
	op(0xca, Load,   Implied,        DEX)
	op(0xcb, Load,   Immediate,      AXS)
	op(0xcc, Load,   Absolute,       CPY)
	op(0xcd, Load,   Absolute,       CMP)
	op(0xce, Modify, Absolute,       DEC)
	op(0xcf, Modify, Absolute,       DCP)
	op(0xd0, None,   Relative,       BNE)
	op(0xd1, Load,   IndirectYRead,  CMP)
	op(0xd2, None,   Implied,        JAM)
	op(0xd3, Modify, IndirectYWrite, DCP)
	op(0xd4, Load,   ZeroPageX,      NOP)
	op(0xd5, Load,   ZeroPageX,      CMP)
	op(0xd6, Modify, ZeroPageX,      DEC)
	op(0xd7, Modify, ZeroPageX,      DCP)
	op(0xd8, Load,   Implied,        CLD)
	op(0xd9, Load,   AbsoluteYRead,  CMP)
	op(0xda, Load,   Implied,        NOP)
	op(0xdb, Modify, AbsoluteYWrite, DCP)
	op(0xdc, Load,   AbsoluteXRead,  NOP)
	op(0xdd, Load,   AbsoluteXRead,  CMP)
	op(0xde, Modify, AbsoluteXWrite, DEC)
	op(0xdf, Modify, AbsoluteXWrite, DCP)
	op(0xe0, Load,   Immediate,      CPX)
	op(0xe1, Load,   IndirectX,      SBC)
	op(0xe2, Load,   Immediate,      NOP)
	op(0xe3, Modify, IndirectX,      ISC)
	op(0xe4, Load,   ZeroPage,       CPX)
	op(0xe5, Load,   ZeroPage,       SBC)
	op(0xe6, Modify, ZeroPage,       INC)
	op(0xe7, Modify, ZeroPage,       ISC)
	op(0xe8, Load,   Implied,        INX)
	op(0xe9, Load,   Immediate,      SBC)
	op(0xea, Load,   Implied,        NOP)
	op(0xeb, Load,   Immediate,      SBC)
	op(0xec, Load,   Absolute,       CPX)
	op(0xed, Load,   Absolute,       SBC)
	op(0xee, Modify, Absolute,       INC)
	op(0xef, Modify, Absolute,       ISC)
	op(0xf0, None,   Relative,       BEQ)
	op(0xf1, Load,   IndirectYRead,  SBC)
	op(0xf2, None,   Implied,        JAM)
	op(0xf3, Modify, IndirectYWrite, ISC)
	op(0xf4, Load,   ZeroPageX,      NOP)
	op(0xf5, Load,   ZeroPageX,      SBC)
	op(0xf6, Modify, ZeroPageX,      INC)
	op(0xf7, Modify, ZeroPageX,      ISC)
	op(0xf8, Load,   Implied,        SED)
	op(0xf9, Load,   AbsoluteYRead,  SBC)
	op(0xfa, Load,   Implied,        NOP)
	op(0xfb, Modify, AbsoluteYWrite, ISC)
	op(0xfc, Load,   AbsoluteXRead,  NOP)
	op(0xfd, Load,   AbsoluteXRead,  SBC)
	op(0xfe, Modify, AbsoluteXWrite, INC)
	op(0xff, Modify, AbsoluteXWrite, ISC)
	}
}

#undef op

// ---- mos6502.cpp and ares/fc/cpu/cpu.cpp's main ----

void m6502_init(M6502 *c, void *user, uint8_t (*read)(void *, uint16_t), void (*write)(void *, uint16_t, uint8_t))
{
	*c = (M6502){ 0 };
	c->user = user;
	c->read = read;
	c->write = write;
}

void m6502_power(M6502 *c)
{
	c->a = c->x = c->y = c->s = 0;
	m6502_set_status(c, 0x04);
	c->mdr = 0;
	c->bcd = false;                 // (the 2A03: ares's CPU::power sets BCD = 0)
	c->nmiPending = false;
	c->irqLines = 0;
	c->resetPending = true;
	c->interruptPending = true;
	c->justInterrupted = false;
}

void m6502_run(M6502 *c)
{
	// NES_TO_C: asked every step (the lazy model catches the board up where a block starts, and decides there)
	const bool may = !c->mayInterrupt || c->mayInterrupt(c->hookUser, c);
	if (c->interruptPending && may && !c->justInterrupted)
	{
		if (c->resetPending)
		{
			reset(c);
			c->resetPending = false;
		}
		else
			interrupt(c);
		c->justInterrupted = true;
		return;
	}
	c->justInterrupted = false;
	if (c->onInstruction)
		c->onInstruction(c->hookUser, c);           // NES_TO_C: traces
	if (c->runTranslated && c->runTranslated(c->hookUser, c))
		return;                                     // NES_TO_C: the translated C ran it
	m6502_instruction(c);
}
