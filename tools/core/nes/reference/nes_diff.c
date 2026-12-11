/**
 *    Name:        nes_diff.c
 *    Description: the per-function test of a game's readable C (tools/core/nes/diff_functions.py): each function
 *                 run on the reference's core and as C, from the same state, compared
 *
 *    nesref built with NES_READABLE and NES_DIFF, the game's readable C, this file (in place of
 *    ../runtime/nes_readable.c, which it includes) and the test's calls diff_functions.py writes (game_tests[],
 *    game_test_call: each function called with registers, what it hands back put in them):
 *
 *        nesref ROM FRAMES --input FILE --leaders FILE --lazy --diff FRAME OUT [TRIALS [FRAMES]]
 *
 *    plays the input on the core (the lazy model, as the reference the C is checked against: the states do not
 *    depend on the C's playing) up to the end of frame FRAME, keeps the machine's state there, and for each function
 *    and trial (the first with zeros, the others with random A, X, Y and N V Z C) starts from that state twice: once
 *    on the core (as core_call does: a return address that comes back to $0000 pushed, under its caller's that
 *    comes back to $0002, the registers set, run to either return: the second is one past its caller), once as C
 *    (within twice the blocks the core's run started); with no interrupt to come (the NMI's output off, I set), and
 *    the core's last sampling of the lines the one the C's first block makes; S is the state's, so that the core's
 *    pushes go where the game's stack has room. A trial whose core runs past the budget (a loop that waits for a
 *    flag the NMI handler sets, say) is run again, both ways, with the interrupts as the state has them (the NMI's
 *    output and I as they are, the lines sampled at block starts as the lazy model does: the core takes the NMI
 *    and IRQ there, the C runs its handler), until the function returns, within a budget in frames (FRAMES, 600 by
 *    default); its lines say "interrupts". Then it compares work RAM
 *    (the stack page aside: the C keeps what the 6502 pushes in its variables), cartridge RAM, CHR-RAM, the
 *    nametables, the palette, OAM, the PPU's registers, the cartridge's state (the mapper's registers) and the
 *    registers and flags the C hands back, and whether it returned past its caller. A function in the ROM runs with
 *    the cartridge's state (its banks) of the first time the run entered it, which maps its other windows as its C
 *    counts on; one the run never entered, with the state's if that maps its bank, else with that of the first
 *    block start the run saw in its bank and window; a function whose bank the run never mapped there is
 *    "unmapped". A C that starts a block of a bank its window does not map (a function of the fixed bank that
 *    runs code of the switchable window, which the state maps another bank in) runs again, both ways, with the
 *    run's mapping of that bank as well.
 *
 *    OUT gets a line per function and trial: "PLACE TRIAL same", "PLACE TRIAL" and what differs ("ram@ADDR:CORE/C",
 *    counts of bytes for the others, "A:CORE/C" for a register, "left-caller:1/-" for a return past its caller
 *    the C's function cannot make), or why it was not compared: "core-runs-on" (past the budget, with interrupts
 *    too), "c-runs-on" (past its budget where the core returned), "core-off-code" (the C stopped where the core
 *    ran code the discovery did not find: an index past a table, out of the function's context), "c-stopped" (the
 *    C stopped and the core did not leave the code found: an index past what the discovery found of a table,
 *    code the C does not have), "bank-lost" (with interrupts: a handler came back with the function's bank no
 *    longer mapped, as it maps what work RAM says, which the trial's state, the function's bank put in, need not
 *    agree with), "registers-lost" (with interrupts: a handler came back with A, X or Y changed, which the C's
 *    handler, beside the function's variables, does not do: where the game's interrupts come, nothing counts on
 *    them), "stack-read" (an instruction of the core other than a pull or a return read a byte of the stack
 *    page the run's pushes changed: an index or a pointer out of the function's context; the C keeps no stack
 *    there), "rom-write" (the core wrote through a pointer to the ROM's addresses, the mapper: a pointer out of
 *    context), "bank-unmapped" (the C ran code of a bank its window did not map, and the trial again with the
 *    run's mapping of that bank too could not map both or did the same: out of the function's context),
 *    "core-unwound" (the core pulled more than the two return addresses: a non-local exit into code of callers the
 *    trial does not have), "left-out" (the test calls do not take it), "unmapped".
 *    bank-lost, registers-lost, stack-read and rom-write say the core's run was out of the function's context:
 *    such a trial is compared still, and said to be one of those (after what differs and a ";") only when the
 *    two differ.
 */
#include <setjmp.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

void nes_diff_exit(int code);

/* the runtime, its exits a test's way out while a test runs */
#define exit nes_diff_exit
#include "nes_readable.c"
#undef exit

#ifdef NES_CHR_RAM_POINTER
#define CHR_RAM (nes.cart.chrRam)
#define CHR_RAM_SIZE (nes.cart.chrRam ? nes.cart.chrRamSize : 0)
#else
#define CHR_RAM (nes.cart.chr)
#define CHR_RAM_SIZE (nes.cart.chrRam ? nes.cart.chrSize : 0)
#endif

void nes_nmi_line(bool line);

extern const uint32_t game_tests[][2];          /* the function's place, and 0 */
extern const unsigned game_test_count;
int game_test_call(unsigned number, uint32_t *r);           /* r: A X Y N V Z C left_caller; the mask of what it
                                                               hands back, -1 when the test leaves it out */
void game_test_registers(unsigned number, uint32_t *r);     /* bits every caller passes as zero, and inputs no
                                                               caller sets: zero */

static long diff_frame = -1;
static const char *diff_path;
static int diff_trials = 4;
static long diff_frames = 600;  /* a trial with interrupts: the frames it may run */
static bool testing;
static jmp_buf *escape;
static uint64_t budget;
static bool interrupts;         /* the trial runs with interrupts (enter's) */
static long frames_left;        /* ... the frames it has left */

#define CORE_BUDGET 2000000u    /* instructions */
#define TIME_BUDGET (2 * CLOCKS_PER_SEC)   /* and the processor time of either */
#define INTERRUPTS_TIME_BUDGET (20 * CLOCKS_PER_SEC)   /* ... with interrupts */
static clock_t started;

static clock_t time_budget(void) { return interrupts ? INTERRUPTS_TIME_BUDGET : TIME_BUDGET; }

/* past the trial's time (looked at now and then) */
static bool late(uint64_t count) { return (count & 1023) == 0 && clock() - started > time_budget(); }

/* the cartridge's state of a moment each (8 KB bank, window) was mapped: by bank << 3 | address >> 13 */
#define KEYS (256u << 3)
static NesCart *mapped[KEYS];
/* ... and the cartridge's state the first time each function tested started (its other windows as it has them) */
static NesCart **entered;

static NesCart *copy_cart(void)
{
	NesCart *copy = malloc(sizeof(NesCart));
	memcpy(copy, &nes.cart, sizeof(NesCart));
	return copy;
}

void nes_diff_exit(int code)
{
	if (testing && escape)
		longjmp(*escape, 3);
	exit(code);
}

int nes_diff_option(int argc, char **argv, int i)
{
	diff_frame = strtol(argv[i + 1], NULL, 0);
	diff_path = argv[i + 2];
	if (i + 3 < argc && argv[i + 3][0] != '-')
	{
		diff_trials = (int)strtol(argv[i + 3], NULL, 0);
		if (i + 4 < argc && argv[i + 4][0] != '-')
		{
			diff_frames = strtol(argv[i + 4], NULL, 0);
			return 4;
		}
		return 3;
	}
	return 2;
}

bool nes_diff_wanted(void) { return diff_frame >= 0; }

static bool running_c;          /* the trial's C runs (not the core) */
static uint32_t c_unmapped;     /* where the C started a block of a bank its window did not map */

/* a block starts: the cartridge's state kept for its bank and window the first time; in a test, the budget, and in
   the C's run that the block's bank is mapped (the C's code of the switchable windows is that of the bank the
   discovery saw there: a trial whose state maps another one there, which the game does not do where it runs the
   function, is out of its context) */
void nes_diff_block(uint32_t place)
{
	if (testing)
	{
		if (running_c && (place & 0xFFFF) >= 0x8000 && machine_place((uint16_t)place) != place)
		{
			c_unmapped = place;
			longjmp(*escape, 4);
		}
		if (budget-- == 0 || late(budget))
			longjmp(*escape, 2);
		return;
	}
	const uint32_t address = place & 0xFFFF;
	if (address < 0x8000 && address >= 0x6000)
		return;
	if (address < 0x6000)
		return;
	const uint32_t key = ((place >> 16) & 0xFF) << 3 | address >> 13;
	if (!mapped[key])
		mapped[key] = copy_cart();
	if (!entered)
		entered = calloc(game_test_count + 1, sizeof *entered);
	unsigned low = 0, high = game_test_count;     /* (game_tests[] is sorted by place) */
	while (low < high)
	{
		const unsigned middle = (low + high) / 2;
		if (game_tests[middle][0] < place)
			low = middle + 1;
		else
			high = middle;
	}
	if (low < game_test_count && game_tests[low][0] == place && !entered[low])
		entered[low] = copy_cart();
}

typedef struct
{
	Nes *board;
	uint8_t *chr;
} State;

static void keep(State *state)
{
	if (!state->board)
	{
		state->board = malloc(sizeof(Nes));
		state->chr = malloc(CHR_RAM_SIZE ? CHR_RAM_SIZE : 1);
	}
	memcpy(state->board, &nes, sizeof(Nes));
	memcpy(state->chr, CHR_RAM, CHR_RAM_SIZE);
}

static void put_back(const State *state)
{
	memcpy(&nes, state->board, sizeof(Nes));
	memcpy(CHR_RAM, state->chr, CHR_RAM_SIZE);
}

/* the cartridge's mapping as it was at a moment the run mapped 'place' (its memories the state's) */
static bool map_like(const NesCart *other)
{
	if (!other)
		return false;
	static uint8_t ram[sizeof nes.cart.prgRam];
	memcpy(ram, nes.cart.prgRam, sizeof ram);
	memcpy(&nes.cart, other, sizeof(NesCart));
	memcpy(nes.cart.prgRam, ram, sizeof ram);
	return true;
}

/* the state a trial starts from: 'start', the cartridge as it mapped 'place' if it does not (and 'also', a place
   of another window the function's C runs, as the run mapped it, when not 0), no interrupt to come (with
   'interrupts' set: the NMI's output and I as the state has them), the CPU's registers r (A X Y N V Z C) and the
   runtime as at a call. False: the bank is never mapped there */
static bool enter(const State *start, unsigned number, const uint32_t *r, uint32_t also)
{
	const uint32_t place = game_tests[number][0];
	put_back(start);
	if (also && machine_place((uint16_t)also) != also)
	{
		if (!map_like(mapped[((also >> 16) & 0xFF) << 3 | (also & 0xFFFF) >> 13]))
			return false;
		if (machine_place((uint16_t)place) != place || machine_place((uint16_t)also) != also)
			return false;
	}
	const NesCart *own = entered && (place & 0xFFFF) >= 0x8000 ? entered[number] : NULL;
	if (own || machine_place((uint16_t)place) != place)
	{
		const uint32_t key = ((place >> 16) & 0xFF) << 3 | (place & 0xFFFF) >> 13;
		if (!own)
			own = mapped[key];
		if (!own)
			return false;
		/* (the cartridge's memories stay the state's: only how it maps them comes from the other moment) */
		map_like(own);
		if (machine_place((uint16_t)place) != place || (also && machine_place((uint16_t)also) != also))
			return false;
	}
	/* (the NMI's input low: its level is ares/nes.c's own, not the state's; the frame ends at the vertical blank's
	   start, before the PPU raises it) */
	if (!interrupts)
		nes.ppu.nmiEnable = false;
	nes_nmi_line(false);
	M6502 *cpu = &nes.cpu;
	cpu->nmiPending = false;
	cpu->interruptPending = false;
	cpu->justInterrupted = false;
	if (!interrupts)
		cpu->i = 1;
	cpu->d = 0;
	/* (S as the state has it: the run's pushes go where the game's stack has room) */
	cpu->a = (uint8_t)r[0];
	cpu->x = (uint8_t)r[1];
	cpu->y = (uint8_t)r[2];
	cpu->n = r[3] & 1;
	cpu->v = r[4] & 1;
	cpu->z = r[5] & 1;
	cpu->c = r[6] & 1;
	/* the runtime as after a call: the first block's sampling (the access before now) may be one the board ran
	   already, the state's being taken as the board caught up: its lines as they are */
	memset(&rt, 0, sizeof rt);
	const uint64_t now = nes.accesses + nes.pending;
	rt.registerAt = now ? now - 1 : UINT64_MAX;
	rt.registerNmi = false;
	rt.registerIrq = cpu->irqLines != 0;
	/* ... and the core's last sampling the same (the state's is that of an instruction the trial does not run): the
	   access before now, as the C's first block notes it */
	memset(nes.polls, 0, sizeof nes.polls);
	nes.polls[0].seen = true;
	nes.polls[1].at = now ? now - 1 : 0;
	nes.polls[1].i = cpu->i;
	if (now && now - 1 < nes.accesses)
	{
		nes.polls[1].seen = true;
		nes.polls[1].nmi = rt.registerNmi;
		nes.polls[1].irq = rt.registerIrq;
	}
	nes.pollKind = M6502_POLL_LAST;
	nes.pollBranch = false;
	return true;
}

/* what the core's run did: the blocks it started, whether it ran code the discovery did not find (an index past
   a table, say: the C stops there), whether it returned past its caller */
static uint64_t core_blocks;
static bool core_off_code, core_left_caller;
/* ... whether an interrupt handler came back with the function's own bank no longer mapped (a handler that maps
   what work RAM says the game has mapped, which the trial's state, the function's bank put in, need not agree
   with: the core goes on in another bank's code, which the C's function cannot) */
static bool core_bank_lost;
/* ... or with A, X or Y not as the code it interrupted had them (a handler that does not keep them, which the
   game lets interrupt only code that does not count on them: the C's handler runs beside the function's
   variables) */
static bool core_registers_lost;
/* ... whether an instruction other than the stack's own (pulls, returns) read a byte of the stack page that the
   run's pushes had changed (the C keeps what the 6502 pushes in its variables, so its stack page stays the
   state's: an index or a pointer out of the function's context, into the stack below where the game's is) */
static bool core_stack_read;
static bool stack_instruction;          /* the instruction (or interrupt) the core runs uses the stack */
static uint8_t (*bus_read_of_core)(void *user, uint16_t address);
/* ... or wrote through a pointer into the ROM's addresses (to the mapper: a pointer out of the function's
   context, that maps another bank where it may run) */
static bool core_rom_write;
static const uint8_t *start_ram;        /* (work RAM as the trial started) */

/* the core's reads, looked at for core_stack_read */
static uint8_t watched_read(void *user, uint16_t address)
{
	if (!stack_instruction && address < 0x2000 && (address & 0x700) == 0x100
		&& nes.ram[address & 0x7FF] != start_ram[address & 0x7FF])
		core_stack_read = true;
	return bus_read_of_core(user, address);
}

/* the address an instruction with a pointer ((zp),Y or (zp,X)) writes, or -1 */
static long pointer_write(const M6502 *cpu)
{
	const uint8_t opcode = nes_peek(cpu->pc);
	if (opcode != 0x91 && opcode != 0x81)
		return -1;
	const uint8_t zp = nes_peek((uint16_t)(cpu->pc + 1));
	if ((opcode & 0x1F) == 0x11)
		return (uint16_t)((nes.ram[zp] | nes.ram[(uint8_t)(zp + 1)] << 8) + cpu->y);
	const uint8_t at = (uint8_t)(zp + cpu->x);
	return nes.ram[at] | nes.ram[(uint8_t)(at + 1)] << 8;
}

/* the core from 'address' to its return (as core_call, with its caller's return address under its own: a function
   that returns past its caller returns to that one): 0, 2 past the budget, or 5 when it pulled more than the two
   return addresses (a non-local exit further out, into code of callers the trial does not have) */
static int run_core(uint16_t address)
{
	jmp_buf here;
	const int why = setjmp(here);
	if (why)
	{
		testing = false;
		nes.cpu.read = bus_read_of_core;
		return why;
	}
	escape = &here;
	testing = true;
	budget = UINT64_MAX;            /* (the core's own count below) */
	frames_left = interrupts ? diff_frames : -1;
	started = clock();
	M6502 *cpu = &nes.cpu;
	const uint8_t s = cpu->s;
	nes.ram[0x100 | cpu->s--] = 0x00;       /* (the caller's: back to $0002) */
	nes.ram[0x100 | cpu->s--] = 0x01;
	nes.ram[0x100 | cpu->s--] = 0xFF;       /* (its own: back to $0000) */
	nes.ram[0x100 | cpu->s--] = 0xFF;
	cpu->pc = address;
	core_off_code = core_left_caller = core_bank_lost = core_stack_read = core_rom_write = false;
	core_registers_lost = false;
	bus_read_of_core = cpu->read;
	cpu->read = watched_read;
	const uint32_t own = machine_place(address);
	unsigned depth = 0;             /* interrupts taken and not returned from, and the first's bank of 'address' */
	uint32_t mapped_then = own;
	uint8_t a = 0, x = 0, y = 0;    /* ... and the registers before it */
	for (uint32_t n = 0;; n++)
	{
		if (cpu->pc == 0x0000 && cpu->s == (uint8_t)(s - 2))
			break;
		if (cpu->pc == 0x0002 && cpu->s == s)
		{
			core_left_caller = true;
			break;
		}
		if ((uint8_t)(cpu->s - s) >= 1 && (uint8_t)(cpu->s - s) < 0x80)
		{
			testing = false;
			cpu->read = bus_read_of_core;
			return 5;
		}
		if ((n == CORE_BUDGET && !interrupts) || late(n))
		{
			testing = false;
			cpu->read = bus_read_of_core;
			return 2;
		}
		if (!core_off_code && !machine_found(machine_place(cpu->pc)))
			core_off_code = true;
		const bool rti = depth && !cpu->interruptPending && nes_peek(cpu->pc) == 0x40;
		const uint8_t a_before = cpu->a, x_before = cpu->x, y_before = cpu->y;
		const uint8_t opcode = nes_peek(cpu->pc);
		stack_instruction = cpu->interruptPending || opcode == 0x08 || opcode == 0x28 || opcode == 0x48
			|| opcode == 0x68 || opcode == 0x20 || opcode == 0x60 || opcode == 0x40 || opcode == 0x00;
		if (pointer_write(cpu) >= 0x8000)
			core_rom_write = true;
		m6502_run(cpu);
		if (cpu->justInterrupted)
		{
			if (!depth++)
			{
				mapped_then = machine_place(address);
				a = a_before, x = x_before, y = y_before;
			}
		}
		else if (rti && !--depth)
		{
			if (mapped_then == own && machine_place(address) != own)
				core_bank_lost = true;
			if (cpu->a != a || cpu->x != x || cpu->y != y)
				core_registers_lost = true;
		}
	}
	core_blocks = UINT64_MAX - budget;
	testing = false;
	cpu->read = bus_read_of_core;
	return 0;
}

static int run_c(unsigned number, uint32_t *r, int *mask)
{
	jmp_buf here;
	const int why = setjmp(here);
	if (why)
	{
		testing = false;
		return why;
	}
	escape = &here;
	testing = true;
	running_c = true;
	/* (the blocks the core's run started, and as many again: the C starts a block where the core does) */
	budget = core_blocks * 2 + 1000;
	frames_left = interrupts ? diff_frames : -1;
	started = clock();
	*mask = game_test_call(number, r);
	testing = false;
	return 0;
}

typedef struct
{
	uint8_t ram[sizeof nes.ram];
	uint8_t cram[sizeof nes.cart.prgRam];
	uint8_t ciram[sizeof nes.ppu.ciram], cgram[sizeof nes.ppu.cgram], oam[sizeof nes.ppu.oam];
	uint8_t *chr;
	NesCart cart;
	uint16_t ppuRegisters[16];
} Snapshot;

static void snapshot(Snapshot *out)
{
	memcpy(out->ram, nes.ram, sizeof out->ram);
	memcpy(out->cram, nes.cart.prgRam, sizeof out->cram);
	memcpy(out->ciram, nes.ppu.ciram, sizeof out->ciram);
	memcpy(out->cgram, nes.ppu.cgram, sizeof out->cgram);
	memcpy(out->oam, nes.ppu.oam, sizeof out->oam);
	if (!out->chr)
		out->chr = malloc(CHR_RAM_SIZE ? CHR_RAM_SIZE : 1);
	memcpy(out->chr, CHR_RAM, CHR_RAM_SIZE);
	memcpy(&out->cart, &nes.cart, sizeof(NesCart));
	const NesPpu *p = &nes.ppu;
	const uint16_t registers[16] = { p->t, p->v, p->latch, p->fineX, p->vramIncrement, p->spriteAddress,
		p->bgAddress, p->spriteHeight, p->masterSelect, p->grayscale, p->bgEdgeEnable, p->spriteEdgeEnable,
		p->bgEnable, p->spriteEnable, p->emphasis, p->oamAddress };
	memcpy(out->ppuRegisters, registers, sizeof registers);
}

static unsigned count_bytes(const uint8_t *a, const uint8_t *b, size_t size)
{
	unsigned n = 0;
	for (size_t i = 0; i < size; i++)
		n += a[i] != b[i];
	return n;
}

static int differences(FILE *out, const Snapshot *a, const Snapshot *b)
{
	int found = 0;
	unsigned ram = 0;
	for (unsigned i = 0; i < sizeof a->ram; i++)
		if (a->ram[i] != b->ram[i] && !(i >= 0x100 && i < 0x200))
		{
			if (!ram++)
				fprintf(out, " ram@%04X:%02X/%02X", i, a->ram[i], b->ram[i]);
		}
	if (ram > 1)
		fprintf(out, " (%u ram bytes)", ram);
	found += (int)ram;
	const unsigned cram = count_bytes(a->cram, b->cram, sizeof a->cram);
	const unsigned ciram = count_bytes(a->ciram, b->ciram, sizeof a->ciram);
	const unsigned cgram = count_bytes(a->cgram, b->cgram, sizeof a->cgram);
	const unsigned oam = count_bytes(a->oam, b->oam, sizeof a->oam);
	const unsigned chr = count_bytes(a->chr, b->chr, CHR_RAM_SIZE);
	const unsigned ppu = count_bytes((const uint8_t *)a->ppuRegisters, (const uint8_t *)b->ppuRegisters,
		sizeof a->ppuRegisters);
	/* the cartridge's state but its RAM (compared above) and its sound's output (the cycle's) */
	const size_t ram_at = offsetof(NesCart, prgRam), ram_end = ram_at + sizeof a->cart.prgRam;
	unsigned mapper = count_bytes((const uint8_t *)&a->cart, (const uint8_t *)&b->cart, ram_at)
		+ count_bytes((const uint8_t *)&a->cart + ram_end, (const uint8_t *)&b->cart + ram_end,
			sizeof(NesCart) - ram_end);
	if (cram)
		fprintf(out, " cram:%u", cram);
	if (ciram)
		fprintf(out, " nametables:%u", ciram);
	if (cgram)
		fprintf(out, " palette:%u", cgram);
	if (oam)
		fprintf(out, " oam:%u", oam);
	if (chr)
		fprintf(out, " chrram:%u", chr);
	if (ppu)
		fprintf(out, " ppu-registers:%u", ppu);
	if (mapper)
		fprintf(out, " mapper:%u", mapper);
	if (getenv("NES_DIFF_ONLY") && ram)
		for (unsigned i = 0; i < sizeof a->ram; i++)
			if (a->ram[i] != b->ram[i] && !(i >= 0x100 && i < 0x200))
				fprintf(stderr, "ram@%04X: core %02X, C %02X\n", i, a->ram[i], b->ram[i]);
	return found + (int)(cram + ciram + cgram + oam + chr + ppu + mapper);
}

static Snapshot reference, readable;   /* (the core's and the C's ends) */

/* the outcomes of a trial that were not compared */
static const char *const not_compared[] = { NULL, "core-runs-on", "unmapped", "bank-lost", "registers-lost",
	"stack-read", "rom-write", "c-runs-on", "core-off-code", "c-stopped", "left-out", "bank-unmapped",
	"core-unwound" };
enum { COMPARED, CORE_RUNS_ON, UNMAPPED, BANK_LOST, REGISTERS_LOST, STACK_READ, ROM_WRITE, C_RUNS_ON, CORE_OFF_CODE,
	C_STOPPED, LEFT_OUT, BANK_UNMAPPED, CORE_UNWOUND };

/* why the core's run was out of the function's context, or COMPARED: a trial that is is compared still, and only
   when the two differ is it not counted as compared, for this reason */
static int excuse(void)
{
	return core_bank_lost ? BANK_LOST : core_registers_lost ? REGISTERS_LOST : core_stack_read ? STACK_READ
		: core_rom_write ? ROM_WRITE : COMPARED;
}

/* a trial: the core's run, then the C's, from the same state; COMPARED with the core's and the C's registers in
   done[] and c[] and the mask of what the C hands back, or why not. A C that runs code of a bank its window did
   not map runs again, both ways, with the run's mapping of that bank too */
static int run_trial(const State *start, unsigned number, const uint32_t *r, uint32_t *done, uint32_t *c, int *mask)
{
	const uint32_t place = game_tests[number][0];
	uint32_t also = 0;
	for (int attempt = 0;; attempt++)
	{
		interrupts = false;
		if (!enter(start, number, r, also))
			return also ? BANK_UNMAPPED : UNMAPPED;
		int why = run_core((uint16_t)place);
		if (why == 2)
		{
			/* past the budget with no interrupt to come: again with them, the board running as it does */
			interrupts = true;
			enter(start, number, r, also);
			why = run_core((uint16_t)place);
		}
		if (why == 5)
			return CORE_UNWOUND;
		if (why)
			return CORE_RUNS_ON;
		snapshot(&reference);
		const M6502 *cpu = &nes.cpu;
		const uint32_t core[8] = { cpu->a, cpu->x, cpu->y, cpu->n, cpu->v, cpu->z, cpu->c, core_left_caller };
		memcpy(done, core, sizeof core);
		memcpy(c, r, 8 * sizeof *c);
		enter(start, number, r, also);
		*mask = -1;
		c_unmapped = 0;
		why = run_c(number, c, mask);
		running_c = false;
		if (why == 4)
		{
			if (attempt < 2 && c_unmapped != also)
			{
				also = c_unmapped;
				continue;
			}
			return BANK_UNMAPPED;
		}
		if (why && excuse())
			return excuse();
		if (why == 2)
			return C_RUNS_ON;
		if (why == 3)
			return core_off_code ? CORE_OFF_CODE : C_STOPPED;
		if (*mask < 0)
			return LEFT_OUT;
		snapshot(&readable);
		return COMPARED;
	}
}

static uint32_t rng_state;
static uint32_t rng(void)
{
	rng_state ^= rng_state << 13;
	rng_state ^= rng_state >> 17;
	rng_state ^= rng_state << 5;
	return rng_state;
}

static void run_diff(uint32_t frame)
{
	static State start;
	keep(&start);
	start_ram = start.board->ram;
	FILE *out = fopen(diff_path, "w");
	if (!out)
	{
		fprintf(stderr, "Cannot write %s\n", diff_path);
		return;
	}
	uint32_t sum = 0;
	for (unsigned i = 0; i < sizeof nes.ram; i++)
		sum = sum * 31u + nes.ram[i];
	fprintf(stderr, "per-function test: the state after frame %u, work RAM's checksum %08X\n", frame, (unsigned)sum);
	static const char *const slots[] = { "A", "X", "Y", "N", "V", "Z", "C", "left-caller" };
	unsigned same = 0, differ = 0, other = 0;
	const char *only = getenv("NES_DIFF_ONLY");     /* (one function's place, to look at it alone) */
	for (unsigned number = 0; number < game_test_count; number++)
	{
		const uint32_t place = game_tests[number][0];
		if (only && strtoul(only, NULL, 16) != place)
			continue;
		for (int trial = 0; trial < diff_trials; trial++)
		{
			uint32_t r[8] = { 0 };
			rng_state = (place * 2654435761u) ^ (uint32_t)(trial + 1) * 40503u;
			if (trial > 0)
				for (int k = 0; k < 7; k++)
					r[k] = rng() & (k < 3 ? 0xFF : 1);
			game_test_registers(number, r);
			fprintf(out, "%06X %d", (unsigned)place, trial);
			uint32_t done[8], c[8];
			int mask = -1;
			const int outcome = run_trial(&start, number, r, done, c, &mask);
			if (interrupts)
				fprintf(out, " interrupts");
			if (outcome != COMPARED)
			{
				fprintf(out, " %s\n", not_compared[outcome]);
				other++;
				if (outcome == UNMAPPED || outcome == LEFT_OUT)
					break;          /* (in every trial) */
				continue;
			}
			int wrong = differences(out, &reference, &readable);
			for (int k = 0; k < 8; k++)
				if (mask & (1 << k) && (done[k] & 0xFF) != (c[k] & (k == 7 ? 1 : 0xFF)))
				{
					fprintf(out, " %s:%X/%X", slots[k], (unsigned)done[k], (unsigned)c[k]);
					wrong++;
				}
			if (core_left_caller && !(mask & 0x80))
			{
				/* (the core returned past its caller; the C's function cannot) */
				fprintf(out, " left-caller:1/-");
				wrong++;
			}
			if (wrong && excuse())
			{
				/* (out of the function's context: what differs is said after the reason) */
				fprintf(out, " ; %s\n", not_compared[excuse()]);
				other++;
				continue;
			}
			if (wrong)
				differ++;
			else
				same++;
			fprintf(out, wrong ? "\n" : " same\n");
			fflush(out);
		}
	}
	fclose(out);
	fprintf(stderr, "per-function test at frame %ld: %u trials the same, %u differ, %u not compared\n", diff_frame,
		same, differ, other);
}

/* a frame ended (nesref's frame_done): 1 inside a test (the frame is the test's: nothing to check), 2 the test ran
   (the frame was --diff's: the run ends), 0 otherwise */
int nes_diff_frame_done(uint32_t frame)
{
	if (testing)
	{
		machine_end_frame();
		/* (the board may run on inside an access, a DMA that never ends: its frames end; with interrupts, the
		   trial's budget is in frames) */
		if (clock() - started > time_budget() || (frames_left >= 0 && frames_left-- == 0))
			longjmp(*escape, 2);
		return 1;
	}
	if (diff_frame >= 0 && (long)frame == diff_frame)
	{
		run_diff(frame);
		return 2;
	}
	return 0;
}
