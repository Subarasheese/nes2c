/**
 *    Name:        nes_machine.c
 *    Description: the NES board's two timings, accurate and lazy (nes_machine.h), on ares's Famicom core as
 *                 ported in ares/
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "nes_machine.h"

static MachineHost host;
static uint8_t *leader_bits, *inside_bits;     // 1 bit per place (machine_load_leaders)

static void frame_ended(void)
{
	if (host.frame_done)
		host.frame_done(host.user);
}

bool machine_load(const uint8_t *rom, size_t size, char *why, size_t whySize)
{
	if (!nes_load(rom, size, why, whySize))
		return false;
	nes.frameEnded = frame_ended;
	nes_power();
	return true;
}

void machine_set_host(const MachineHost *h) { host = *h; }

uint32_t machine_place(uint16_t address)
{
	const int bank = nes_prg_bank(address);
	return bank < 0 ? address : (uint32_t)bank << 16 | address;
}

uint64_t machine_cycles(void) { return nes.cycles + nes.pending; }

static bool bit(const uint8_t *bits, uint32_t place) { return (bits[place >> 3] >> (place & 7)) & 1; }

bool machine_load_leaders(const char *path)
{
	FILE *file = fopen(path, "r");
	if (!file)
		return false;
	leader_bits = calloc(1 << 21, 1);
	inside_bits = calloc(1 << 21, 1);
	unsigned place;
	char kind;
	while (fscanf(file, "%x %c", &place, &kind) == 2)
	{
		place &= 0xffffff;
		inside_bits[place >> 3] |= (uint8_t)(1 << (place & 7));
		if (kind == 'L')
			leader_bits[place >> 3] |= (uint8_t)(1 << (place & 7));
	}
	fclose(file);
	return true;
}

bool machine_found(uint32_t place) { return !inside_bits || bit(inside_bits, place & 0xffffff); }

static void on_instruction(void *user, M6502 *cpu)
{
	(void)user;
	host.instruction(host.user, cpu);
}

// accurate, with leaders: an interrupt that comes inside a block waits for the next block's start
static bool may_interrupt_accurate(void *user, M6502 *cpu)
{
	(void)user;
	const uint32_t place = machine_place(cpu->pc);
	return !inside_bits || !bit(inside_bits, place) || bit(leader_bits, place);
}

// what the core's last sampling found, from the lines as they were where it was made (the board caught up)
static bool lazy_sampling(void)
{
	const bool nmi = nes.polls[1].nmi, irq = nes.polls[1].irq && !nes.polls[1].i;
	if (nes.pollBranch)     // a taken branch in its page: the IRQ counts if its early look saw it too
		return nmi || (irq && nes.polls[0].irq && !nes.polls[0].i);
	switch (nes.pollKind)
	{
	case M6502_POLL_CANCEL_NMI: return irq;
	case M6502_POLL_DELAY_IRQ: return nmi;
	default: return nmi || irq;
	}
}

// lazy: where a block starts, the board catches up and the lines are sampled
static bool may_interrupt_lazy(void *user, M6502 *cpu)
{
	(void)user;
	const uint32_t place = machine_place(cpu->pc);
	const bool start = !inside_bits || !bit(inside_bits, place) || bit(leader_bits, place);
	if (start)
	{
		if (host.block)
			host.block(host.user, place);
		nes_catch_up();
		cpu->interruptPending = cpu->resetPending || lazy_sampling();
	}
	return start;
}

// lazy: where the core would sample the lines, the place is noted (the board is behind); they are read when the
// board gets there, and what they say decides at the next block's start
static bool note_sampling(void *user, M6502 *cpu)
{
	(void)user;
	const int k = cpu->pollKind == M6502_POLL_BRANCH ? 0 : 1;
	if (k == 1)
	{
		nes.pollKind = cpu->pollKind;
		nes.pollBranch = nes.polls[0].at == nes.accesses + nes.pending - 1;
	}
	nes.polls[k].at = nes.accesses + nes.pending;
	nes.polls[k].seen = false;
	nes.polls[k].i = cpu->i;
	if (k == 0)
		nes.pollBranch = false;
	return false;           // the core does not sample them itself
}

static void set_hooks(bool lazy)
{
	M6502 *cpu = &nes.cpu;
	cpu->onInstruction = host.instruction ? on_instruction : NULL;
	if (lazy)
	{
		nes.lazy = true;
		cpu->mayInterrupt = may_interrupt_lazy;
		cpu->onPoll = note_sampling;
	}
	else if (inside_bits)
		cpu->mayInterrupt = may_interrupt_accurate;
}

// the lazy model for a game's readable C (nes/runtime/): the core's hooks, for the code it still runs
void machine_lazy_core(void) { set_hooks(true); }

// a block of the readable C starts: as may_interrupt_lazy, from the samplings the C noted in nes.polls
bool machine_lazy_block(uint32_t place)
{
	if (host.block)
		host.block(host.user, place);
	nes_catch_up();
	nes.cpu.interruptPending = nes.cpu.resetPending || lazy_sampling();
	return nes.cpu.interruptPending;
}

void machine_run_accurate(void)
{
	set_hooks(false);
	for (;;)
		m6502_run(&nes.cpu);
}

void machine_run_lazy(void)
{
	set_hooks(true);
	for (;;)
		m6502_run(&nes.cpu);
}

static uint64_t fnv(uint64_t hash, const void *data, size_t size)
{
	const uint8_t *bytes = data;
	for (size_t i = 0; i < size; i++)
	{
		hash ^= bytes[i];
		hash *= 0x100000001b3ull;
	}
	return hash;
}

#define FNV_START 0xcbf29ce484222325ull

static uint64_t fnv_words(const void *words, size_t count)
{
	// 16-bit words as little-endian bytes, whatever the host's order
	const uint16_t *w = words;
	uint64_t hash = FNV_START;
	for (size_t i = 0; i < count; i++)
	{
		const uint8_t bytes[2] = { (uint8_t)w[i], (uint8_t)(w[i] >> 8) };
		hash = fnv(hash, bytes, 2);
	}
	return hash;
}

void machine_hashes(uint64_t hashes[MACHINE_HASHES], const long *blank_low, const long *blank_high, int blanks)
{
	uint8_t ram[sizeof nes.ram];
	memcpy(ram, nes.ram, sizeof ram);
	for (int i = 0; i < blanks; i++)
		memset(ram + blank_low[i], 0, (size_t)(blank_high[i] - blank_low[i] + 1));
	hashes[0] = fnv(FNV_START, ram, sizeof ram);
	hashes[1] = fnv(FNV_START, nes.cart.prgRam, nes.cart.prgRamSize);
	hashes[2] = fnv(FNV_START, nes.ppu.ciram, sizeof nes.ppu.ciram);
	hashes[3] = fnv(FNV_START, nes.ppu.cgram, sizeof nes.ppu.cgram);
	hashes[4] = fnv(FNV_START, nes.ppu.oam, sizeof nes.ppu.oam);
	hashes[5] = fnv(FNV_START, nes.cart.chrRam, nes.cart.chrRamSize);
	hashes[6] = fnv_words(nes.ppu.picture, NES_WIDTH * NES_HEIGHT);
	hashes[7] = fnv_words((const uint16_t *)nes.samples, (size_t)nes.sampleCount);
}

void machine_end_frame(void) { nes.sampleCount = 0; }
