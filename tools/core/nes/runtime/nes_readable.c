/**
 *    Name:        nes_readable.c
 *    Description: the runtime of a game's readable C (nes_runtime.h): the lazy model's timing around the
 *                 reference's board, as nes_machine.c keeps it for the core
 *
 *    The core notes where it samples the interrupt lines (nes.polls) as it runs an instruction; the C has no
 *    instructions, so a block's start notes the sampling of the instruction before it, which is where the core's
 *    would be: before its last cycle (the cycle before now), and for a taken branch in its page also before its
 *    third (the IRQ's early look, two cycles before now). That last cycle may have been a register's access, which
 *    the board ran already: the lines are kept as they were before each register access (the board caught up
 *    there), for that. An interrupt runs the C of the handler at its vector, with the 7 cycles of the 6502's
 *    sequence, and RTI's are the handler's own; after it the block's start samples again, as the core does.
 */
#include <stdio.h>
#include <stdlib.h>

#include "nes_runtime.h"

uint64_t nes_core_instructions;

static struct
{
	bool branch;                    /* the block before ended with a taken branch in its page */
	bool late;                      /* ... with SEI, CLI or PLP: its sampling saw the I flag before it */
	bool oldI;
	bool justInterrupted;           /* the handler's first block: no interrupt there (the core's justInterrupted) */
	uint64_t registerAt;            /* the last register access: its place among the accesses, the lines before it */
	bool registerNmi, registerIrq;
	const NesBlockTiming *previous; /* the block that ran last (timing.c's) */
	uint32_t run, runsLeft;         /* its next run of cycles in nes_runs, and how many are left */
	uint8_t a, x, y;                /* what core_call left */
	bool n, v, z, c;
	uint32_t dummyRead;             /* the address of the dummy read just made, + 1 (0 none): an indexed read
	                                   that crossed a page reads in the page before first */
} rt = { .registerAt = UINT64_MAX };

/* the sampling k (0 the branch's early look, 1 the instruction's) where the board is at access 'at' */
static void note(int k, uint64_t at, bool i)
{
	nes.polls[k].at = at;
	nes.polls[k].i = i;
	nes.polls[k].seen = false;
	if (at < nes.accesses)
	{
		/* the board ran it: a register's access, whose lines were kept (nothing else is run before a block) */
		if (at != rt.registerAt)
		{
			fprintf(stderr, "nes_readable: a sampling at access %llu, behind the board (%llu) and no register's\n",
				(unsigned long long)at, (unsigned long long)nes.accesses);
			exit(3);
		}
		nes.polls[k].seen = true;
		nes.polls[k].nmi = rt.registerNmi;
		nes.polls[k].irq = rt.registerIrq;
	}
}

static void owe(unsigned count, bool write)
{
	while (count--)
		nes_owe(write);
}

/* the 6502's interrupt sequence (two reads, three pushes, the vector's two bytes), then the handler's C */
static void take_interrupt(void)
{
	owe(2, false);
	owe(2, true);
	const bool nmi = nes.cpu.nmiPending;    /* (the core picks the vector here, before pushing P) */
	if (nmi)
		nes.cpu.nmiPending = false;
	owe(1, true);
	const bool i = nes.cpu.i, d = nes.cpu.d;
	nes.cpu.i = 1;
	owe(2, false);
	rt.justInterrupted = true;
	rt.previous = NULL;
	if (nmi)
		game_nmi();
	else
		game_irq();
	rt.justInterrupted = false;
	nes.cpu.i = i;                          /* RTI pulls P */
	nes.cpu.d = d;
}

void nes_block(uint32_t place, unsigned count)
{
	for (;;)
	{
		const uint64_t now = nes.accesses + nes.pending;
		nes.pollKind = M6502_POLL_LAST;
		nes.pollBranch = rt.branch;
		if (rt.branch)
			note(0, now - 2, nes.cpu.i);
		note(1, now - 1, rt.late ? rt.oldI : nes.cpu.i);
		rt.branch = rt.late = false;
		const bool pending = machine_lazy_block(place);
		if (rt.justInterrupted)
		{
			rt.justInterrupted = false;
			break;
		}
		if (!pending)
			break;
		take_interrupt();
	}
	owe(count, false);
}

/* the next run of the block's cycles (after one of the runtime's calls in it) */
static void next_run(void)
{
	if (!rt.runsLeft)
		return;
	const NesRun *run = &nes_runs[rt.run++];
	rt.runsLeft--;
	for (unsigned n = 0; n < run->cycles; n++)
	{
		const uint32_t bit = run->writes + n;
		nes_owe((nes_writes[bit >> 3] >> (bit & 7)) & 1);
	}
}

static const NesBlockTiming *timing_of(uint32_t place)
{
	unsigned low = 0, high = nes_timing_count;
	while (low < high)
	{
		const unsigned middle = (low + high) / 2;
		if (nes_timing[middle].place < place)
			low = middle + 1;
		else
			high = middle;
	}
	if (low == nes_timing_count || nes_timing[low].place != place)
	{
		fprintf(stderr, "nes_readable: no timing for the block at %06X\n", (unsigned)place);
		exit(3);
	}
	return &nes_timing[low];
}

void nes_block_at(uint32_t place)
{
	/* (and the blocks that always follow it with nothing of the C's between them: its "then", timing.c) */
	while (place)
	{
		const NesBlockTiming *timing = timing_of(place);
#ifndef NES_NO_TIMING
		/* the block before ended with a branch to this one: taken (one to the next instruction says it itself) */
		if (rt.previous && rt.previous->taken == place)
		{
			if (rt.previous->crossed)
				branch_taken_far();
			else
				branch_taken();
		}
#endif
		nes_block(place, 0);
		rt.previous = timing;
		rt.run = timing->runs;
		rt.runsLeft = timing->count;
		next_run();
		place = timing->then;
	}
}

void cycles(unsigned count) { owe(count, false); }

void branch_taken(void)
{
	owe(1, false);
	rt.branch = true;
}

void branch_taken_far(void)
{
	owe(2, false);
	rt.branch = false;
}

void page_cross(uint32_t crossed)
{
#ifndef NES_NO_TIMING
	if (crossed)
		owe(1, false);
#else
	(void)crossed;
#endif
	next_run();
}

/* before a register's access: the board catches up, and the lines are kept as they are there */
static void before_register(uint16_t address, bool write)
{
	if (!nes_board_register(address, write))
		return;
	nes_catch_up();
	rt.registerAt = nes.accesses;
	rt.registerNmi = nes.cpu.nmiPending;
	rt.registerIrq = nes.cpu.irqLines != 0;
}

static uint8_t bus_read(uint16_t address)
{
	if (nes_board_register(address, false))
		before_register(address, false);
	/* (the last byte on the bus: the operand's high byte, or a pointer's; what a read of nothing gives back. After
	   the dummy read of an index that crossed a page, in the page before, it is what that read left) */
	const uint32_t dummy = rt.dummyRead;
	rt.dummyRead = 0;
	if (!(dummy && (uint16_t)(dummy - 1 + 0x100) == address))
		nes.openBus = address >> 8;
	return nes_cpu_read(NULL, address);
}

uint8_t nes_read8(uint16_t address)
{
	const uint8_t value = bus_read(address);
	next_run();
	return value;
}

void nes_write8(uint16_t address, uint8_t value)
{
	rt.dummyRead = 0;
	if (nes_board_register(address, true))
	{
		before_register(address, true);
		nes.openBus = address >> 8;         /* (as for a read: the PPU sees it in a write at dot 257) */
	}
	nes_cpu_write(NULL, address, value);
	next_run();
}

void nes_dummy_read(uint16_t address)
{
	(void)bus_read(address);
	rt.dummyRead = (uint32_t)address + 1;
	next_run();
}

void nes_dummy_read_if(uint32_t condition, uint16_t address)
{
	if (condition)
	{
		(void)bus_read(address);
		rt.dummyRead = (uint32_t)address + 1;
	}
	next_run();
}

uint8_t prg_read8(uint16_t address) { return nes_peek(address); }

void set_interrupts_disabled(uint32_t value) { nes.cpu.i = value & 1; }

void set_interrupts_disabled_late(uint32_t value)
{
	rt.oldI = nes.cpu.i;
	rt.late = true;
	nes.cpu.i = value & 1;
}

#define CORE_PLACES 256
static struct { uint32_t place; uint64_t count; } core_places[CORE_PLACES];

void nes_core_report(FILE *out)
{
	for (int shown = 0; shown < 10; shown++)
	{
		int best = -1;
		for (int k = 0; k < CORE_PLACES; k++)
			if (core_places[k].count && (best < 0 || core_places[k].count > core_places[best].count))
				best = k;
		if (best < 0)
			break;
		fprintf(out, "    the core ran %llu instructions from %06X\n", (unsigned long long)core_places[best].count,
			(unsigned)core_places[best].place);
		core_places[best].count = 0;
	}
}

/* the core runs from 'target' until it returns to a place no code is at ($0000: a JSR's return address pushed) */
void core_call(uint16_t target, uint32_t a, uint32_t x, uint32_t y, uint32_t n, uint32_t v, uint32_t z, uint32_t c)
{
	M6502 *cpu = &nes.cpu;
	const uint8_t s = cpu->s;
	nes.ram[0x100 | cpu->s--] = 0xFF;
	nes.ram[0x100 | cpu->s--] = 0xFF;
	cpu->a = (uint8_t)a, cpu->x = (uint8_t)x, cpu->y = (uint8_t)y;
	cpu->n = n & 1, cpu->v = v & 1, cpu->z = z & 1, cpu->c = c & 1;
	cpu->pc = target;
#ifndef NES_NO_TIMING
	/* (a branch of the C's taken to the code the core runs: its cycle, as a block of the C would charge it) */
	if (rt.previous && rt.previous->taken && rt.previous->taken == machine_place(target))
	{
		if (rt.previous->crossed)
			branch_taken_far();
		else
			branch_taken();
	}
#endif
	rt.previous = NULL;
	const uint64_t before = nes_core_instructions;
	while (!(cpu->pc == 0x0000 && cpu->s == s))
	{
		m6502_run(cpu);
		nes_core_instructions++;
	}
	/* (by the place called: the report's) */
	const uint32_t place = machine_place(target);
	unsigned k = 0;
	while (k < CORE_PLACES && core_places[k].count && core_places[k].place != place)
		k++;
	if (k < CORE_PLACES)
	{
		core_places[k].place = place;
		core_places[k].count += nes_core_instructions - before;
	}
	rt.a = cpu->a, rt.x = cpu->x, rt.y = cpu->y;
	rt.n = cpu->n, rt.v = cpu->v, rt.z = cpu->z, rt.c = cpu->c;
}

/* a JSR the C has to code the core runs: as core_call, but with the JSR's own return address 'back' pushed (a routine
   that reads the bytes after its call, or its caller's place, reads them there), until the core comes to 'after',
   where the C goes on, with the stack where it was (past the bytes such a routine skips); or, should the routine
   return past its caller, until the stack is above where it was */
void core_call_at(uint16_t target, uint16_t back, uint16_t after, uint32_t a, uint32_t x, uint32_t y, uint32_t n,
                  uint32_t v, uint32_t z, uint32_t c)
{
	M6502 *cpu = &nes.cpu;
	const uint8_t s = cpu->s;
	nes.ram[0x100 | cpu->s--] = (uint8_t)(back >> 8);
	nes.ram[0x100 | cpu->s--] = (uint8_t)back;
	cpu->a = (uint8_t)a, cpu->x = (uint8_t)x, cpu->y = (uint8_t)y;
	cpu->n = n & 1, cpu->v = v & 1, cpu->z = z & 1, cpu->c = c & 1;
	cpu->pc = target;
#ifndef NES_NO_TIMING
	if (rt.previous && rt.previous->taken && rt.previous->taken == machine_place(target))
	{
		if (rt.previous->crossed)
			branch_taken_far();
		else
			branch_taken();
	}
#endif
	rt.previous = NULL;
	const uint64_t before = nes_core_instructions;
	/* (S 1 to $7F above where it was: returned past its caller) */
	while (!(cpu->pc == after && cpu->s == s) && !((uint8_t)(cpu->s - s) - 1u < 0x7Fu))
	{
		m6502_run(cpu);
		nes_core_instructions++;
	}
	const uint32_t place = machine_place(target);
	unsigned k = 0;
	while (k < CORE_PLACES && core_places[k].count && core_places[k].place != place)
		k++;
	if (k < CORE_PLACES)
	{
		core_places[k].place = place;
		core_places[k].count += nes_core_instructions - before;
	}
	rt.a = cpu->a, rt.x = cpu->x, rt.y = cpu->y;
	rt.n = cpu->n, rt.v = cpu->v, rt.z = cpu->z, rt.c = cpu->c;
}

/* the C's TXS of a constant: the core's S, for the code the core runs after it and for core_register(3) */
void core_stack(uint8_t s)
{
	nes.cpu.s = s;
}

/* an interrupt handler the C does not have: the core runs it from 'target' until its RTI, which pulls the flags and
   then a return address of $0000 (pushed as the 6502 pushes them: PC's high byte, its low byte, P); the C's
   registers are the C's own, which the handler saves and gives back on the stack it runs on */
void core_interrupt(uint16_t target)
{
	M6502 *cpu = &nes.cpu;
	const uint8_t s = cpu->s;
	nes.ram[0x100 | cpu->s--] = 0x00;
	nes.ram[0x100 | cpu->s--] = 0x00;
	nes.ram[0x100 | cpu->s--] = (uint8_t)(m6502_status(cpu) & ~0x10u) | 0x20u;
	cpu->pc = target;
	cpu->justInterrupted = true;            /* (as the core after an interrupt: the handler's first instruction runs) */
	const uint64_t before = nes_core_instructions;
	while (!(cpu->pc == 0x0000 && cpu->s == s))
	{
		m6502_run(cpu);
		nes_core_instructions++;
	}
	const uint32_t place = machine_place(target);
	unsigned k = 0;
	while (k < CORE_PLACES && core_places[k].count && core_places[k].place != place)
		k++;
	if (k < CORE_PLACES)
	{
		core_places[k].place = place;
		core_places[k].count += nes_core_instructions - before;
	}
}

/* code the C does not have that never returns (a reset routine the C refuses): the core runs it from 'target' with
   the stack as it is, for good (it takes the interrupts itself) */
void core_jump(uint16_t target)
{
	M6502 *cpu = &nes.cpu;
	cpu->pc = target;
	for (;;)
	{
		m6502_run(cpu);
		nes_core_instructions++;
	}
}

uint32_t core_register(int index) { return index == 0 ? rt.a : index == 1 ? rt.x : index == 2 ? rt.y : nes.cpu.s; }

uint32_t core_flag(int index)
{
	switch (index)
	{
	case 0: return rt.n;
	case 1: return rt.v;
	case 2: return rt.z;
	default: return rt.c;
	}
}

void invalid_jump(uint32_t value)
{
	fprintf(stderr, "nes_readable: a jump through a table to an index the discovery did not find (%u)\n",
		(unsigned)value);
	exit(3);
}

void not_decompiled(uint16_t address)
{
	fprintf(stderr, "nes_readable: the code at %04X has no C\n", address);
	exit(3);
}

void nes_readable_run(void)
{
	machine_lazy_core();
	m6502_run(&nes.cpu);                    /* the reset's sequence, on the core */
	rt.justInterrupted = true;
	game_reset();
	fprintf(stderr, "nes_readable: the game's reset returned\n");
	exit(3);
}
