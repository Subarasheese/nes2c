/*
 * The NES's CPU side and the board's time, ported to C from ares (commit 99a40a4): ares/fc/cpu/ (cpu.cpp,
 * memory.cpp, timing.cpp), ares/fc/controller/gamepad/gamepad.cpp and ares/fc/system/system.cpp's power. See
 * nes.h for ares's licence and what differs (the threads replaced by nes_cycle).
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
#include <string.h>

#include "nes.h"

Nes nes;

static bool nmiLineState;

uint8_t apu_read_io(uint16_t address);
void apu_dmc_buffer(uint8_t data);
uint16_t apu_dmc_address(void);

// ---- the interrupt lines (timing.cpp) ----

void nes_nmi_line(bool line)
{
	// edge-sensitive (0->1)
	if (!nmiLineState && line)
		nes.cpu.nmiPending = true;
	nmiLineState = line;
}

void nes_irq_line(bool line)
{
	nes.cpu.irqLines = (uint8_t)((nes.cpu.irqLines & ~1) | line);
}

void nes_apu_line(bool line)
{
	nes.cpu.irqLines = (uint8_t)((nes.cpu.irqLines & ~2) | line << 1);
}

void nes_dmc_dma_pending(void)
{
	nes.dmcDMAPending = 1;
	nes.dmcDummyRead = 0;
}

// ---- the board's time: one CPU cycle ----

void nes_cycle(void)
{
	nes.oddCycle ^= 1;          // (CPU::step)
	apu_tick();                 // the threads in the order they were created: APU, cartridge, PPU
	cart_tick();
	ppu_dot();
	ppu_dot();
	ppu_dot();
	nes.cycles++;
}

// ---- the gamepads (gamepad.cpp) ----

static uint8_t pad_data(NesPad *pad)
{
	if (pad->latched == 1)
		return (pad->buttons & NES_A) != 0;
	switch (pad->counter++)
	{
	case 0: return (pad->buttons & NES_A) != 0;
	case 1: return (pad->buttons & NES_B) != 0;
	case 2: return (pad->buttons & NES_SELECT) != 0;
	case 3: return (pad->buttons & NES_START) != 0;
	case 4: return pad->upLatch;
	case 5: return pad->downLatch;
	case 6: return pad->leftLatch;
	case 7: return pad->rightLatch;
	}
	pad->counter = 8;
	return 1;
}

static void pad_latch(NesPad *pad, uint8_t data)
{
	if (pad->latched == data)
		return;
	pad->latched = data;
	pad->counter = 0;
	if (pad->latched == 0)
	{
		const bool up = pad->buttons & NES_UP, down = pad->buttons & NES_DOWN;
		const bool left = pad->buttons & NES_LEFT, right = pad->buttons & NES_RIGHT;
		if (!(up & down))
			pad->yHold = 0, pad->upLatch = up, pad->downLatch = down;
		else if (!pad->yHold)
		{
			const bool swap = pad->upLatch;
			pad->yHold = 1, pad->upLatch = pad->downLatch, pad->downLatch = swap;
		}
		if (!(left & right))
			pad->xHold = 0, pad->leftLatch = left, pad->rightLatch = right;
		else if (!pad->xHold)
		{
			const bool swap = pad->leftLatch;
			pad->xHold = 1, pad->leftLatch = pad->rightLatch, pad->rightLatch = swap;
		}
	}
}

void nes_set_buttons(int pad, uint8_t buttons)
{
	if (pad >= 1 && pad <= 2)
		nes.pad[pad - 1].buttons = buttons;
}

// ---- memory.cpp ----

static uint8_t read_io(uint16_t address)
{
	uint8_t data = nes.openBus;
	switch (address)
	{
	case 0x4016:
		return (uint8_t)((data & ~0x1f) | pad_data(&nes.pad[0]));
	case 0x4017:
		return (uint8_t)((data & ~0x1f) | pad_data(&nes.pad[1]));
	}
	return apu_read_io(address);
}

static void write_io(uint16_t address, uint8_t data)
{
	switch (address)
	{
	case 0x4014:
		nes.oamDMAPage = data;
		nes.oamDMAPending = 1;
		return;
	case 0x4016:
		pad_latch(&nes.pad[0], data & 1);
		pad_latch(&nes.pad[1], data & 1);
		return;
	}
	apu_write_io(address, data);
}

uint8_t nes_bus_read(uint16_t address)
{
	const uint8_t data = cart_read_prg(address, nes.openBus);
	if (address <= 0x1fff) return nes.ram[address & 0x7ff];
	if (address <= 0x3fff) return ppu_read_io(address);
	if (address <= 0x4017) return read_io(address);
	return data;
}

void nes_bus_write(uint16_t address, uint8_t data)
{
	cart_write_prg(address, data);
	if (address <= 0x1fff) { nes.ram[address & 0x7ff] = data; return; }
	if (address <= 0x3fff) { ppu_write_io(address, data); return; }
	if (address <= 0x4017) { write_io(address, data); return; }
}

uint8_t nes_peek(uint16_t address)
{
	if (address <= 0x1fff)
		return nes.ram[address & 0x7ff];
	if (address >= 0x6000)
		return cart_read_prg(address, nes.openBus);
	return nes.openBus;
}

bool nes_board_register(uint16_t address, bool write)
{
	if (address >= 0x2000 && address < 0x4020)
		return true;                                    // the PPU, the APU and the pads
	return cart_is_register(address, write);           // the mapper's registers (board.h)
}

// ---- timing.cpp ----

void nes_dma(uint16_t address, bool dummyReads)
{
	bool oamWriteReady = false;
	uint8_t oamCounter = 0;
	const bool skipDummyReads = !dummyReads || address == 0x4016 || address == 0x4017;

	// halt read
	if (dummyReads)
		nes.openBus = nes_bus_read(address);
	nes_cycle();
	nes.dmaCycles++;

	while (nes.dmcDMAPending || nes.oamDMAPending)
	{
		if (nes.oddCycle)
		{
			// put cycle
			if (nes.oamDMAPending && oamWriteReady)
			{
				// OAM write
				nes_bus_write(0x2004, nes.openBus);
				nes_cycle();
				oamWriteReady = false;
				if (++oamCounter == 0)
					nes.oamDMAPending = 0;
			}
			else
			{
				// OAM (re)alignment cycle, DMC alignment cycle
				nes.dmcDummyRead = 1;
				if (!skipDummyReads)
					nes.openBus = nes_bus_read(address);
				nes_cycle();
			}
		}
		else
		{
			// get cycle
			if (nes.dmcDMAPending && nes.dmcDummyRead)
			{
				// DMC read
				nes.openBus = nes_bus_read(apu_dmc_address());
				nes_cycle();
				apu_dmc_buffer(nes.openBus);
				nes.dmcDMAPending = 0;
			}
			else if (nes.oamDMAPending)
			{
				if (nes.dmcDMAPending)
					nes.dmcDummyRead = 1;
				// OAM read
				nes.openBus = nes_bus_read((uint16_t)(nes.oamDMAPage << 8 | oamCounter));
				nes_cycle();
				oamWriteReady = true;
			}
			else
			{
				nes.dmcDummyRead = 1;
				// DMC dummy read cycle
				if (!skipDummyReads)
					nes.openBus = nes_bus_read(address);
				nes_cycle();
			}
		}
		nes.dmaCycles++;
	}
}

// ---- the lazy model's board (nes.lazy): the CPU's accesses to memory count their cycle in nes.pending; the board
// runs them where it is caught up (nes_catch_up: a block's start, an access to a register), knowing which were
// writes. A DMA runs where the CPU's would: OAM DMA after the write to $4014 (the next access is a read), a DMC
// fetch before the first read after the APU asks for it; neither makes the dummy reads of the CPU's address (the
// lazy model knows no address there) but where that read is a register's ----

// before an access's cycle: a DMC fetch the APU asked for waits for a read, as the CPU's RDY halts it only there
static void lazy_before(bool write, int address)
{
	// (the core samples the lines before the access, and before the DMA that halts it)
	for (int k = 0; k < 2; k++)
		if (!nes.polls[k].seen && nes.polls[k].at == nes.accesses)
		{
			nes.polls[k].seen = true;
			nes.polls[k].nmi = nes.cpu.nmiPending;
			nes.polls[k].irq = nes.cpu.irqLines != 0;
		}
	if (!write && nes.dmcDMAPending)
	{
		// an owed read was made already: the open bus it left stays (the DMA came before it)
		const uint8_t openBus = nes.openBus;
		nes_dma((uint16_t)address, address >= 0);
		if (address < 0)
			nes.openBus = openBus;
	}
}

static void lazy_cycle(bool write)
{
	nes.accesses++;
	nes.rwLine = write;
	nes_cycle();
	nes.rwLine = 0;
}

void nes_catch_up(void)
{
	while (nes.pending)
	{
		const bool write = nes.pendingWrites[nes.accesses % NES_PENDING_MAX];
		nes.pending--;
		lazy_before(write, -1);
		lazy_cycle(write);
	}
}

// an access that touches no register: its cycle is owed
static void lazy_owe(bool write)
{
	if (nes.pending == NES_PENDING_MAX)
		nes_catch_up();
	nes.pendingWrites[(nes.accesses + nes.pending) % NES_PENDING_MAX] = write;
	nes.pending++;
}

void nes_owe(bool write) { lazy_owe(write); }

uint8_t nes_cpu_read(void *user, uint16_t address)
{
	(void)user;
	if (nes.lazy)
	{
		if (!nes_board_register(address, false))
		{
			const uint8_t data = nes_bus_read(address);
			nes.openBus = data;
			lazy_owe(false);
			return data;
		}
		nes_catch_up();
		lazy_before(false, address);            // (a register's address is known: the DMA's dummy reads too)
		const uint8_t data = nes_bus_read(address);
		if (address != 0x4015)
			nes.openBus = data;
		lazy_cycle(false);
		return data;
	}
	if (nes.oamDMAPending || nes.dmcDMAPending)
		nes_dma(address, true);
	const uint8_t data = nes_bus_read(address);
	if (address != 0x4015)
		nes.openBus = data;
	nes_cycle();
	return data;
}

void nes_cpu_write(void *user, uint16_t address, uint8_t data)
{
	(void)user;
	if (nes.lazy)
	{
		if (!nes_board_register(address, true))
		{
			nes_bus_write(address, data);
			nes.openBus = data;
			lazy_owe(true);
			return;
		}
		nes_catch_up();
		lazy_before(true, -1);
		nes.rwLine = 1;
		nes_bus_write(address, data);
		nes.openBus = data;
		lazy_cycle(true);
		if (nes.oamDMAPending)
			nes_dma(0, false);
		return;
	}
	nes.rwLine = 1;
	nes_bus_write(address, data);
	nes.openBus = data;
	nes_cycle();
	nes.rwLine = 0;
}

// ---- system.cpp's power ----

void nes_power(void)
{
	memset(nes.ram, 0xff, sizeof nes.ram);
	nes.oddCycle = nes.dmcDMAPending = nes.dmcDummyRead = nes.oamDMAPending = false;
	nes.oamDMAPage = nes.openBus = 0;
	nes.rwLine = false;
	memset(nes.pad, 0, sizeof nes.pad);
	nmiLineState = false;
	nes.cycles = 0;
	nes.frames = 0;
	nes.sampleCount = 0;
	nes.dmaCycles = 0;
	nes.pending = 0;
	nes.accesses = 0;
	memset(nes.polls, 0, sizeof nes.polls);
	nes.pollKind = 0;
	nes.pollBranch = false;
	apu_init();
	// the APU before the CPU (ares), then the cartridge, the CPU and the PPU
	m6502_init(&nes.cpu, NULL, nes_cpu_read, nes_cpu_write);
	apu_power();
	cart_power();
	m6502_power(&nes.cpu);
	ppu_power();
	// the threads' first cycle, before the CPU's first access
	apu_tick();
	cart_tick();
	ppu_dot();
}
