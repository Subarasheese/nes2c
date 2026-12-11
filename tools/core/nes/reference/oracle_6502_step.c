/**
 *    Name:        oracle_6502_step.c
 *    Description: runs one instruction at a time on the reference's 6502 core (ares/m6502.c, the 2A03: no decimal
 *                 mode) from given states, and writes what it leaves and every bus access it makes: the half of
 *                 the lift's check that is the reference (as snes/reference/oracle_65816_step.c)
 *
 *    Input, one case per line:  SEED A X Y S PC P LINES N ADDRESS:BYTE ...
 *      (hexadecimal; P the status register; LINES bit 0 an NMI pending, bit 1 an IRQ line held; then N bytes the
 *      memory holds before the instruction, the instruction's own among them)
 *    Output, one line per case: A X Y S PC P NMI INT, then every bus cycle in order: R:ADDRESS:BYTE,
 *      W:ADDRESS:BYTE, and K where the core samples its interrupt lines (M6502.onPoll); NMI is whether an NMI is
 *      still pending (a BRK takes it), INT what the last sampling found (an interrupt would be taken next)
 *    Memory nothing wrote holds pattern(SEED, address), as w65816/interpreter.py computes it. P is written with
 *    bits 4 and 5 clear (the core keeps no B or unused bit).
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "m6502.h"

#define MAX_WRITTEN 64

static uint64_t seed;
static uint16_t written_address[MAX_WRITTEN];
static uint8_t written_value[MAX_WRITTEN];
static int written_count;
static char accesses[8192];
static size_t accesses_length;

static uint8_t pattern(uint64_t s, uint32_t address)
{
	uint64_t z = s * 0x9E3779B97F4A7C15ull + (uint64_t)address * 0xBF58476D1CE4E5B9ull + 0x94D049BB133111EBull;
	z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
	z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
	return (uint8_t)(z ^ (z >> 31));
}

static int find(uint16_t address)
{
	for (int i = written_count - 1; i >= 0; i--)
		if (written_address[i] == address)
			return i;
	return -1;
}

static void note(const char *text)
{
	if (accesses_length + 16 < sizeof accesses)
		accesses_length += (size_t)snprintf(accesses + accesses_length, sizeof accesses - accesses_length, " %s", text);
}

static uint8_t bus_read(void *user, uint16_t address)
{
	(void)user;
	const int i = find(address);
	const uint8_t value = i >= 0 ? written_value[i] : pattern(seed, address);
	char text[16];
	snprintf(text, sizeof text, "R:%04X:%02X", address, value);
	note(text);
	return value;
}

static void bus_write(void *user, uint16_t address, uint8_t value)
{
	(void)user;
	char text[16];
	snprintf(text, sizeof text, "W:%04X:%02X", address, value);
	note(text);
	const int i = find(address);
	if (i >= 0)
		written_value[i] = value;
	else if (written_count < MAX_WRITTEN)
	{
		written_address[written_count] = address;
		written_value[written_count++] = value;
	}
}

static bool on_poll(void *user, M6502 *cpu)
{
	(void)user;
	if (cpu->pollKind != M6502_POLL_BRANCH)        // (the branch's early look at the IRQ is not marked)
		note("K");
	return true;
}

int main(void)
{
	M6502 cpu;
	m6502_init(&cpu, NULL, bus_read, bus_write);
	cpu.onPoll = on_poll;
	char line[4096];
	while (fgets(line, sizeof line, stdin))
	{
		unsigned long long s;
		unsigned a, x, y, sp, pc, p, lines, n;
		int used = 0;
		if (sscanf(line, "%llx %x %x %x %x %x %x %x %x%n", &s, &a, &x, &y, &sp, &pc, &p, &lines, &n, &used) != 9)
			continue;
		seed = s;
		written_count = 0;
		const char *rest = line + used;
		for (unsigned i = 0; i < n && written_count < MAX_WRITTEN; i++)
		{
			unsigned address, value;
			int more = 0;
			if (sscanf(rest, " %x:%x%n", &address, &value, &more) != 2)
				break;
			rest += more;
			written_address[written_count] = (uint16_t)address;
			written_value[written_count++] = (uint8_t)value;
		}
		cpu.a = (uint8_t)a;
		cpu.x = (uint8_t)x;
		cpu.y = (uint8_t)y;
		cpu.s = (uint8_t)sp;
		cpu.pc = (uint16_t)pc;
		m6502_set_status(&cpu, (uint8_t)p);
		cpu.bcd = false;
		cpu.nmiPending = lines & 1;
		cpu.irqLines = (lines >> 1) & 1;
		cpu.interruptPending = false;
		cpu.resetPending = false;
		accesses_length = 0;
		accesses[0] = 0;

		m6502_instruction(&cpu);

		printf("%02X %02X %02X %02X %04X %02X %d %d%s\n", cpu.a, cpu.x, cpu.y, cpu.s, cpu.pc, m6502_status(&cpu),
			cpu.nmiPending, cpu.interruptPending, accesses);
	}
	return 0;
}
