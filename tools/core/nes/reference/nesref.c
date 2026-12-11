/**
 *    Name:        nesref.c
 *    Description: the NES reference: runs the original game on ares's Famicom core (ares/, ported to C) for a
 *                 number of frames and writes what the game's C is checked against
 *
 *    Usage: nesref <rom> <frames> [--input FILE] [--hashes FILE] [--trace FILE] [--log FILE FROM TO]
 *                  [--jumps FILE] [--ram-code FILE] [--lazy] [--leaders FILE] [--blocks FILE FROM TO]
 *                  [--blank LOW HIGH]... [--ram-at FRAME FILE] [--picture FRAMES PREFIX] [--watch ADDRESSES FILE]
 *                  [--interactive] [--info]
 *
 *    The formats are in README.md (this folder). In short:
 *    --input    the pads: lines "FRAME BUTTONS [BUTTONS2]" ('#' starts a comment); from that frame on, pad 1 (and
 *               pad 2) hold BUTTONS, letters among U D L R A B s(elect) S(tart), or '-' for none
 *    --hashes   one line per frame, after it ended: the frame, then 64-bit FNV-1a hashes of work RAM, cartridge
 *               RAM, the nametables, the palette, OAM, CHR-RAM, the picture and the frame's sound
 *    --trace    every place the CPU ran an instruction at: "PLACE FIRST_FRAME COUNT A X Y S P", the registers as
 *               they were the first time, sorted by place
 *    --log      every instruction of frames FROM to TO, in order: "FRAME CYCLE PLACE BYTES A X Y S P"
 *    --jumps    where JMP (abs) went, and RTS that did not return after a JSR: "FROM TO COUNT" (places)
 *    --ram-code the code run from work RAM or cartridge RAM: "ADDRESS BYTES FIRST_FRAME COUNT", BYTES the 3 bytes
 *               there when it ran
 *    --lazy     the timing a game's C keeps (nes_machine.h): the board catches up where a block starts and at an
 *               access to its registers; interrupts are taken only where a block starts
 *    --leaders  where blocks start: lines "PLACE L" (a block starts) or "PLACE -" (inside a block); without it,
 *               with --lazy, every instruction starts one; without --lazy, interrupts wait for a block's start
 *    --blocks   each block start of frames FROM to TO (--lazy): "FRAME PLACE CYCLES"
 *    --blank    LOW HIGH: the work RAM hash takes its bytes LOW to HIGH (offsets 0-7FF, hexadecimal) as zeros (the
 *               stack, which the C keeps in its variables); repeatable
 *    --ram-at   writes work RAM (2 KB) after the given frame
 *    --picture  FRAMES PREFIX: the picture after each frame of the list ("100,200"), PREFIX_FRAME.ppm (256x240)
 *    --watch    ADDRESSES FILE: the bytes at ADDRESSES (CPU addresses of RAM or cartridge RAM, "075A,0770",
 *               hexadecimal) after each frame, "FRAME BYTE...", in FILE
 *    --interactive  the pads from stdin: after each frame the --watch line goes to stdout (flushed), and a line
 *               "BUTTONS [BUTTONS2]" is read for the next frame (a controller that plays, to record an input)
 *    --info     prints the board (its chip or kind and ares's board name), the iNES mapper.submapper (-1: no
 *               header) and the memories' sizes, and exits
 *
 *    Built with NES_READABLE and a game's readable C (decompile_6502.py's, on ../runtime/), the C runs the game from
 *    the reset on, and says on stderr how many instructions it still ran on the core (core_call): its hashes must
 *    equal the lazy reference's.
 *
 *    Built with NES_TRANSLATED and a game's translated C (tables of rt6502.h's entries, rt_tables), the C runs in
 *    place of the core wherever it holds the instruction at the place (M6502.runTranslated), and says on stderr
 *    how many instructions the core still ran: its hashes must equal the lazy reference's.
 *
 *    Built with NES_READABLE and NES_DIFF too (nes_diff.c in place of the runtime, and the test's calls of
 *    tools/core/nes/diff_functions.py), --diff FRAME FILE [TRIALS] tests each function of the C on its own from the
 *    state after FRAME, on the core and as C (nes_diff.c says how).
 *
 *    ares's core is ported in ares/ (ISC licence, kept in each file); this project's hooks are marked NES_TO_C.
 */
#include <inttypes.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "nes_machine.h"

// ---- an open-addressing table of 64-bit keys, with a first frame, a count and a payload ----

typedef struct
{
	uint64_t key;
	uint32_t first;
	uint64_t count;
	uint64_t payload;
} Entry;

typedef struct
{
	Entry *entries;
	size_t capacity, used;
} Table;

static Entry *table_find(Table *table, uint64_t key);

static void table_grow(Table *table)
{
	Table bigger = { calloc(table->capacity * 2, sizeof(Entry)), table->capacity * 2, 0 };
	for (size_t i = 0; i < table->capacity; i++)
		if (table->entries[i].count)
		{
			Entry *slot = table_find(&bigger, table->entries[i].key);
			*slot = table->entries[i];
			bigger.used++;
		}
	free(table->entries);
	*table = bigger;
}

static Entry *table_find(Table *table, uint64_t key)
{
	size_t slot = (key * 0x9e3779b97f4a7c15ull) >> 20 & (table->capacity - 1);
	while (table->entries[slot].count && table->entries[slot].key != key)
		slot = (slot + 1) & (table->capacity - 1);
	return &table->entries[slot];
}

// counts 'key'; true the first time
static bool table_add(Table *table, uint64_t key, uint32_t frame, Entry **out)
{
	if (!table->entries)
		*table = (Table){ calloc(1024, sizeof(Entry)), 1024, 0 };
	if ((table->used + 1) * 2 > table->capacity)
		table_grow(table);
	Entry *entry = table_find(table, key);
	const bool first = !entry->count;
	if (first)
	{
		entry->key = key;
		entry->first = frame;
		table->used++;
	}
	entry->count++;
	if (out)
		*out = entry;
	return first;
}

static int compare_entries(const void *a, const void *b)
{
	const Entry *x = a, *y = b;
	return x->key < y->key ? -1 : x->key > y->key;
}

static Entry *table_sorted(Table *table)
{
	Entry *list = malloc((table->used + 1) * sizeof(Entry));
	size_t n = 0;
	for (size_t i = 0; i < table->capacity; i++)
		if (table->entries[i].count)
			list[n++] = table->entries[i];
	qsort(list, n, sizeof(Entry), compare_entries);
	return list;
}

// ---- the run's state ----

static uint32_t current_frame;
static long frames_total;
static FILE *hashes_file, *blocks_file, *log_file, *watch_file;
static long blocks_from = -1, blocks_to = -1, log_from = -1, log_to = -1;
static const char *trace_path, *jumps_path, *ram_code_path, *ram_path, *picture_frames, *picture_prefix;
static long ram_frame = -1;
static uint16_t watched[2048];
static int watched_count;
static bool interactive;
#define BLANKS 32
static long blank_low[BLANKS], blank_high[BLANKS];
static int blanks;
static Table executed, jumps, ram_code;

typedef struct
{
	uint32_t frame;
	uint8_t pad1, pad2;
} Press;

static Press *presses;
static size_t press_count, next_press;

static uint8_t *rom_image;

static void finish(void);

static uint32_t registers(const M6502 *cpu)
{
	return (uint32_t)cpu->a << 24 | (uint32_t)cpu->x << 16 | (uint32_t)cpu->y << 8 | cpu->s;
}

// before each instruction (M6502.onInstruction, NES_TO_C)
static void on_instruction(void *user, M6502 *cpu)
{
	(void)user;
	const uint16_t pc = cpu->pc;
	const uint32_t place = machine_place(pc);
	Entry *entry;
	if (table_add(&executed, place, current_frame, &entry))
		entry->payload = (uint64_t)registers(cpu) << 8 | m6502_status(cpu);
	const uint8_t opcode = nes_peek(pc);
	if (ram_code_path && pc < 0x8000)
	{
		const uint32_t bytes = (uint32_t)opcode << 16 | (uint32_t)nes_peek((uint16_t)(pc + 1)) << 8
			| nes_peek((uint16_t)(pc + 2));
		table_add(&ram_code, (uint64_t)pc << 24 | bytes, current_frame, NULL);
	}
	if (jumps_path)
	{
		// JMP (abs): the pointer as the CPU reads it (its high byte from the same page); RTS: where it returns, when
		// the instruction before that is not a JSR (an address pushed to jump to)
		long target = -1;
		if (opcode == 0x6c)
		{
			const uint16_t pointer = (uint16_t)(nes_peek((uint16_t)(pc + 1)) | nes_peek((uint16_t)(pc + 2)) << 8);
			target = nes_peek(pointer) | nes_peek((uint16_t)((pointer & 0xff00) | ((pointer + 1) & 0xff))) << 8;
		}
		else if (opcode == 0x60)
		{
			const uint16_t back = (uint16_t)((nes_peek((uint16_t)(0x100 | ((cpu->s + 1) & 0xff)))
				| nes_peek((uint16_t)(0x100 | ((cpu->s + 2) & 0xff))) << 8) + 1);
			if (nes_peek((uint16_t)(back - 3)) != 0x20)
				target = back;
		}
		if (target >= 0)
			table_add(&jumps, (uint64_t)place << 24 | machine_place((uint16_t)target), current_frame, NULL);
	}
	if (log_file && (long)current_frame >= log_from && (long)current_frame <= log_to)
	{
		static const uint8_t lengths[32] = {
			// the instruction's length by its low 5 bits (official and unofficial opcodes alike), but for row 0
			2, 2, 1, 2, 2, 2, 2, 2, 1, 2, 1, 2, 3, 3, 3, 3,
			2, 2, 1, 2, 2, 2, 2, 2, 1, 3, 1, 3, 3, 3, 3, 3,
		};
		int length = lengths[opcode & 0x1f];
		if (opcode == 0x00) length = 1;
		else if (opcode == 0x20) length = 3;
		else if ((opcode & 0x9f) == 0x00) length = 1;      // RTI, RTS (and BRK)
		else if ((opcode & 0x1f) == 0x00) length = 2;      // LDY #, CPY #, CPX #, NOP #
		else if ((opcode & 0x1f) == 0x02) length = opcode & 0x80 ? 2 : 1;   // LDX # and NOP #, or a JAM
		fprintf(log_file, "%u %" PRIu64 " %06X", current_frame, machine_cycles(), (unsigned)place);
		for (int i = 0; i < 3; i++)
			if (i < length)
				fprintf(log_file, " %02X", nes_peek((uint16_t)(pc + i)));
			else
				fputs("   ", log_file);
		fprintf(log_file, " A=%02X X=%02X Y=%02X S=%02X P=%02X\n", cpu->a, cpu->x, cpu->y, cpu->s, m6502_status(cpu));
	}
}

#ifdef NES_DIFF
int nes_diff_option(int argc, char **argv, int i);  /* nes_diff.c: --diff's arguments, how many */
bool nes_diff_wanted(void);
void nes_diff_block(uint32_t place);
int nes_diff_frame_done(uint32_t frame);
#endif

static void on_block(void *user, uint32_t place)
{
	(void)user;
#ifdef NES_DIFF
	nes_diff_block(place);
#endif
	if (blocks_file && (long)current_frame >= blocks_from && (long)current_frame <= blocks_to)
		fprintf(blocks_file, "%u %06X %" PRIu64 "\n", current_frame, (unsigned)place, machine_cycles());
}

static uint8_t parse_pad(const char *text, bool *ok)
{
	static const char letters[] = "UDLRABsS";
	uint8_t mask = 0;
	for (const char *c = text; *c && *c != '-'; c++)
	{
		const char *at = strchr(letters, *c);
		if (!at || !*c)
		{
			if (ok)
				*ok = false;
			continue;
		}
		mask |= (uint8_t)(1 << (at - letters));
	}
	return mask;
}

static void start_frame(void)
{
	static uint8_t pad1, pad2;
	if (interactive && current_frame > 0)
	{
		char line[128], first[64] = "-", second[64] = "-";
		if (!fgets(line, sizeof line, stdin))
		{
			finish();
			exit(0);
		}
		sscanf(line, "%63s %63s", first, second);
		nes_set_buttons(1, parse_pad(first, NULL));
		nes_set_buttons(2, parse_pad(second, NULL));
		return;
	}
	while (next_press < press_count && presses[next_press].frame <= current_frame)
	{
		pad1 = presses[next_press].pad1;
		pad2 = presses[next_press].pad2;
		next_press++;
	}
	nes_set_buttons(1, pad1);
	nes_set_buttons(2, pad2);
}

static bool listed(const char *list, long frame)
{
	for (const char *at = list; *at;)
	{
		char *end;
		const long value = strtol(at, &end, 10);
		if (end == at)
			break;
		if (value == frame)
			return true;
		at = *end == ',' ? end + 1 : end;
	}
	return false;
}

static void write_picture(const char *path)
{
	FILE *out = fopen(path, "wb");
	if (!out)
		return;
	static uint32_t palette[512];
	static bool made;
	if (!made)
	{
		for (int i = 0; i < 512; i++)
			palette[i] = nes_palette((uint16_t)i);
		made = true;
	}
	fprintf(out, "P6\n%d %d\n255\n", NES_WIDTH, NES_HEIGHT);
	for (int i = 0; i < NES_WIDTH * NES_HEIGHT; i++)
	{
		const uint32_t rgb = palette[nes.ppu.picture[i] & 511];
		fputc((int)(rgb >> 16 & 0xff), out);
		fputc((int)(rgb >> 8 & 0xff), out);
		fputc((int)(rgb & 0xff), out);
	}
	fclose(out);
}

// a frame ended (MachineHost.frame_done): its checks, then the next frame's pads; the last frame ends the run
static void frame_done(void *user)
{
	(void)user;
#ifdef NES_DIFF
	switch (nes_diff_frame_done(current_frame))
	{
	case 1: return;                     /* (a frame inside a test) */
	case 2: finish(); exit(0);          /* (the test ran) */
	}
#endif
	if (hashes_file)
	{
		uint64_t hashes[MACHINE_HASHES];
		machine_hashes(hashes, blank_low, blank_high, blanks);
		fprintf(hashes_file, "%u", current_frame);
		for (int i = 0; i < MACHINE_HASHES; i++)
			fprintf(hashes_file, " %016" PRIx64, hashes[i]);
		fputc('\n', hashes_file);
	}
	machine_end_frame();
	if (picture_frames && listed(picture_frames, (long)current_frame))
	{
		char path[1024];
		snprintf(path, sizeof path, "%s_%u.ppm", picture_prefix, current_frame);
		write_picture(path);
	}
	if (watch_file || interactive)
	{
		FILE *out = interactive ? stdout : watch_file;
		fprintf(out, "%u", current_frame);
		for (int i = 0; i < watched_count; i++)
			fprintf(out, " %02X", nes_peek(watched[i]));
		fputc('\n', out);
		fflush(out);
	}
	if ((long)current_frame == ram_frame && ram_path)
	{
		FILE *out = fopen(ram_path, "wb");
		if (out)
		{
			fwrite(nes.ram, 1, sizeof nes.ram, out);
			fclose(out);
		}
	}
	current_frame++;
	if ((long)current_frame >= frames_total)
	{
		finish();
		exit(0);
	}
	start_frame();
}

static bool read_input(const char *path)
{
	FILE *file = fopen(path, "r");
	if (!file)
		return false;
	size_t capacity = 64;
	presses = malloc(capacity * sizeof(Press));
	char line[256];
	while (fgets(line, sizeof line, file))
	{
		char *hash = strchr(line, '#');
		if (hash)
			*hash = 0;
		unsigned frame;
		char pads[2][64] = { "-", "-" };
		if (sscanf(line, "%u %63s %63s", &frame, pads[0], pads[1]) < 2)
			continue;
		bool ok = true;
		const uint8_t pad1 = parse_pad(pads[0], &ok), pad2 = parse_pad(pads[1], &ok);
		if (!ok)
		{
			fprintf(stderr, "%s: unknown button in \"%s %s\" (U D L R A B s S, or -)\n", path, pads[0], pads[1]);
			fclose(file);
			return false;
		}
		if (press_count == capacity)
			presses = realloc(presses, (capacity *= 2) * sizeof(Press));
		presses[press_count++] = (Press){ frame, pad1, pad2 };
	}
	fclose(file);
	return true;
}

static uint8_t *read_file(const char *path, size_t *size)
{
	FILE *file = fopen(path, "rb");
	if (!file)
		return NULL;
	fseek(file, 0, SEEK_END);
	*size = (size_t)ftell(file);
	fseek(file, 0, SEEK_SET);
	uint8_t *data = malloc(*size ? *size : 1);
	if (fread(data, 1, *size, file) != *size)
	{
		fclose(file);
		free(data);
		return NULL;
	}
	fclose(file);
	return data;
}

#ifdef NES_READABLE
#include "nes_runtime.h"
#endif

#ifdef NES_TRANSLATED
#include "rt6502.h"

extern const rt_entry *const rt_tables[];
extern const int rt_table_count;
static uint64_t translated_count, core_count;
static Table core_ran;

// in place of the core's next instruction (M6502.runTranslated, NES_TO_C): the translated C of the place, if any
static bool run_translated(void *user, M6502 *cpu)
{
	(void)user;
	const uint32_t key = machine_place(cpu->pc);
	static size_t lengths[64];
	if (!lengths[0])
		for (int t = 0; t < rt_table_count && t < 64; t++)
			while (rt_tables[t][lengths[t]].run)
				lengths[t]++;
	for (int t = 0; t < rt_table_count && t < 64; t++)
	{
		const rt_entry *table = rt_tables[t];
		size_t low = 0, high = lengths[t];
		if (high == 0 || key < table[0].key || key > table[high - 1].key)
			continue;
		while (low < high)
		{
			const size_t middle = (low + high) / 2;
			if (table[middle].key < key)
				low = middle + 1;
			else
				high = middle;
		}
		if (table[low].run && table[low].key == key)
		{
			translated_count++;
			table[low].run(cpu);
			return true;
		}
		break;
	}
	core_count++;
	table_add(&core_ran, key, current_frame, NULL);
	return false;
}
#endif

static void finish(void)
{
	if (hashes_file)
		fclose(hashes_file);
	if (blocks_file)
		fclose(blocks_file);
	if (log_file)
		fclose(log_file);
	if (watch_file)
		fclose(watch_file);
	if (trace_path)
	{
		FILE *out = fopen(trace_path, "w");
		Entry *list = table_sorted(&executed);
		for (size_t i = 0; i < executed.used; i++)
		{
			const uint64_t r = list[i].payload;
			fprintf(out, "%06X %u %" PRIu64 " %02X %02X %02X %02X %02X\n", (unsigned)list[i].key, list[i].first,
				list[i].count, (unsigned)(r >> 32 & 0xff), (unsigned)(r >> 24 & 0xff), (unsigned)(r >> 16 & 0xff),
				(unsigned)(r >> 8 & 0xff), (unsigned)(r & 0xff));
		}
		fclose(out);
		free(list);
	}
	if (jumps_path)
	{
		FILE *out = fopen(jumps_path, "w");
		Entry *list = table_sorted(&jumps);
		for (size_t i = 0; i < jumps.used; i++)
			fprintf(out, "%06X %06X %" PRIu64 "\n", (unsigned)(list[i].key >> 24), (unsigned)(list[i].key & 0xffffff),
				list[i].count);
		fclose(out);
		free(list);
	}
	if (ram_code_path)
	{
		FILE *out = fopen(ram_code_path, "w");
		Entry *list = table_sorted(&ram_code);
		for (size_t i = 0; i < ram_code.used; i++)
			fprintf(out, "%04X %06X %u %" PRIu64 "\n", (unsigned)(list[i].key >> 24),
				(unsigned)(list[i].key & 0xffffff), list[i].first, list[i].count);
		fclose(out);
		free(list);
	}
#ifdef NES_READABLE
	fprintf(stderr, "instructions run on the core: %" PRIu64 "\n", nes_core_instructions);
	nes_core_report(stderr);
#endif
#ifdef NES_TRANSLATED
	fprintf(stderr, "instructions run as C: %" PRIu64 ", on the core: %" PRIu64 " (%zu distinct)\n", translated_count,
		core_count, core_ran.used);
	if (core_ran.used)
	{
		Entry *list = table_sorted(&core_ran);
		for (size_t i = 0; i < core_ran.used && i < 20; i++)
			fprintf(stderr, "    core ran %06X %" PRIu64 " times\n", (unsigned)list[i].key, list[i].count);
		free(list);
	}
#endif
	free(rom_image);
}

int main(int argc, char **argv)
{
	if (argc < 3)
	{
		fprintf(stderr, "Usage: nesref <rom> <frames> [--input FILE] [--hashes FILE] [--trace FILE] "
			"[--log FILE FROM TO] [--jumps FILE] [--ram-code FILE] [--lazy] [--leaders FILE] [--blocks FILE FROM TO] "
			"[--blank LOW HIGH] [--ram-at FRAME FILE] [--picture FRAMES PREFIX] [--watch ADDRESSES FILE] "
			"[--interactive]\n");
		return 1;
	}
	const char *input_path = NULL, *hashes_path = NULL, *leaders_path = NULL;
	bool lazy = false, info = false;
	for (int i = 3; i < argc; i++)
	{
		const char *a = argv[i];
		if (!strcmp(a, "--input") && i + 1 < argc)
			input_path = argv[++i];
		else if (!strcmp(a, "--hashes") && i + 1 < argc)
			hashes_path = argv[++i];
		else if (!strcmp(a, "--trace") && i + 1 < argc)
			trace_path = argv[++i];
		else if (!strcmp(a, "--log") && i + 3 < argc)
		{
			log_file = fopen(argv[++i], "w");
			log_from = strtol(argv[++i], NULL, 0);
			log_to = strtol(argv[++i], NULL, 0);
		}
		else if (!strcmp(a, "--jumps") && i + 1 < argc)
			jumps_path = argv[++i];
		else if (!strcmp(a, "--ram-code") && i + 1 < argc)
			ram_code_path = argv[++i];
		else if (!strcmp(a, "--leaders") && i + 1 < argc)
			leaders_path = argv[++i];
		else if (!strcmp(a, "--lazy"))
			lazy = true;
		else if (!strcmp(a, "--blocks") && i + 3 < argc)
		{
			blocks_file = fopen(argv[++i], "w");
			blocks_from = strtol(argv[++i], NULL, 0);
			blocks_to = strtol(argv[++i], NULL, 0);
		}
		else if (!strcmp(a, "--blank") && i + 2 < argc)
		{
			const long low = strtol(argv[i + 1], NULL, 16), high = strtol(argv[i + 2], NULL, 16);
			i += 2;
			if (low < 0 || high > 0x7ff || low > high || blanks == BLANKS)
			{
				fprintf(stderr, "--blank takes offsets of work RAM, 0 to 7FF\n");
				return 1;
			}
			blank_low[blanks] = low;
			blank_high[blanks++] = high;
		}
		else if (!strcmp(a, "--ram-at") && i + 2 < argc)
		{
			ram_frame = strtol(argv[++i], NULL, 0);
			ram_path = argv[++i];
		}
		else if (!strcmp(a, "--picture") && i + 2 < argc)
		{
			picture_frames = argv[++i];
			picture_prefix = argv[++i];
		}
		else if (!strcmp(a, "--watch") && i + 2 < argc)
		{
			for (const char *at = argv[++i]; *at && watched_count < 2048;)
			{
				char *end;
				const unsigned long address = strtoul(at, &end, 16);
				if (end == at)
					break;
				watched[watched_count++] = (uint16_t)address;
				at = *end == ',' ? end + 1 : end;
			}
			const char *path = argv[++i];
			if (strcmp(path, "-"))
				watch_file = fopen(path, "w");
		}
		else if (!strcmp(a, "--interactive"))
			interactive = true;
		else if (!strcmp(a, "--info"))
			info = true;
#ifdef NES_DIFF
		else if (!strcmp(a, "--diff") && i + 2 < argc)
			i += nes_diff_option(argc, argv, i);
#endif
		else
		{
			fprintf(stderr, "Unknown argument: %s\n", a);
			return 1;
		}
	}
	size_t rom_size;
	rom_image = read_file(argv[1], &rom_size);
	if (!rom_image)
	{
		fprintf(stderr, "Cannot read %s\n", argv[1]);
		return 1;
	}
	frames_total = strtol(argv[2], NULL, 0);
	if (input_path && !read_input(input_path))
	{
		fprintf(stderr, "Cannot read %s\n", input_path);
		return 1;
	}
	char why[256];
	if (!machine_load(rom_image, rom_size, why, sizeof why))
	{
		fprintf(stderr, "%s: %s\n", argv[1], why);
		return 1;
	}
	if (info)
	{
		// the board, as the scoreboard (nes/corpus/run_corpus.py) lists it
		printf("%s mapper %d.%d PRG %zu CHR-ROM %zu CHR-RAM %zu PRG-RAM %zu%s%s%s\n", nes_board_name(),
			nes.cart.mapper, nes.cart.submapper, nes.cart.prgRomSize, nes.cart.chrRomSize, nes.cart.chrRamSize,
			nes.cart.prgRamSize, nes.cart.name ? " (" : "", nes.cart.name ? nes.cart.name : "",
			nes.cart.name ? ")" : "");
		return 0;
	}
	if (leaders_path && !machine_load_leaders(leaders_path))
	{
		fprintf(stderr, "Cannot read %s\n", leaders_path);
		return 1;
	}
	if (blocks_file && !lazy)
	{
		fprintf(stderr, "--blocks goes with --lazy\n");
		return 1;
	}
	hashes_file = hashes_path ? fopen(hashes_path, "w") : NULL;
	const bool tracing = trace_path || jumps_path || ram_code_path || log_file;
	bool blocks = blocks_file != NULL;
#ifdef NES_DIFF
	blocks = blocks || nes_diff_wanted();
#endif
	const MachineHost host = { frame_done, blocks ? on_block : NULL, tracing ? on_instruction : NULL, NULL };
	machine_set_host(&host);
#ifdef NES_TRANSLATED
	nes.cpu.runTranslated = run_translated;
	lazy = true;            // (the translated C keeps the lazy model's timing)
#endif
	if (frames_total <= 0)
	{
		finish();
		return 0;
	}
	start_frame();
#ifdef NES_READABLE
#ifdef NES_DIFF
	// (the per-function test's states come from the core, the lazy model's: the C is tested, not played)
	if (!nes_diff_wanted())
#endif
	{
		(void)lazy;
		nes_readable_run();     // (the readable C keeps the lazy model's timing)
	}
#endif
	if (lazy)
		machine_run_lazy();
	else
		machine_run_accurate();
}
