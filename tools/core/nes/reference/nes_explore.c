/**
 *    Name:        nes_explore.c
 *    Description: the board as a server for the automatic input (tools/core/nes/autoplay.py): it runs frames with
 *                 the pads the client says, keeps states in memory to try several inputs from one, and counts
 *                 the code each try reaches that no committed try reached
 *
 *    Usage: nes_explore ROM, then lines on stdin, one answer line each on stdout:
 *      run FRAMES PAD     run FRAMES frames holding PAD (letters U D L R A B s S, or -) on pad 1:
 *                         "ok FRAME NEW SEEN RAM PICTURE DX DY", FRAME the frames run since power-on, NEW the
 *                         places run since the last 'begin' that 'commit' has not seen, SEEN the places committed,
 *                         RAM and PICTURE 64-bit FNV-1a hashes of work RAM and of the picture, DX and DY how far the
 *                         screen scrolled over the frames run, in pixels (the PPU's scroll, its t register and fine
 *                         X, where each frame's picture ends: each frame's step taken the short way round the two
 *                         nametables' 512 by 480, and one of more than 32 pixels, a cut, not counted)
 *      begin              forget the places run since the last begin (the try starts): "ok"
 *      commit             the places run since the last begin are seen: "ok SEEN"
 *      save K / load K    the machine's state in slot K (0-63), with the places seen then: "ok"
 *      ram                "ok" and work RAM, 2048 bytes in hexadecimal
 *      quit
 *    A place is nes_machine.h's: (8 KB PRG bank << 16) | address, the address alone below $8000. The board runs
 *    with the accurate timing (no leaders), the reference's own.
 */
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "nes_machine.h"

/* CHR-RAM: the cartridge's own memory a state keeps (nes.cart.chrRam, or before the boards of board.h nes.cart.chr
   when nes.cart.chrRam says it is RAM: the builder defines NES_CHR_RAM_POINTER for the first) */
#ifdef NES_CHR_RAM_POINTER
#define CHR_RAM (nes.cart.chrRam)
#define CHR_RAM_SIZE (nes.cart.chrRam ? nes.cart.chrRamSize : 0)
#else
#define CHR_RAM (nes.cart.chr)
#define CHR_RAM_SIZE (nes.cart.chrRam ? nes.cart.chrSize : 0)
#endif

void nes_nmi_line(bool line);       /* (ares/nes.c: the NMI input, edge-sensitive; its last level is its own) */

/* the NMI input's last level, which ares/nes.c keeps to itself: an edge to it says whether it was low */
static bool nmi_line(void)
{
	const bool pending = nes.cpu.nmiPending;
	nes.cpu.nmiPending = false;
	nes_nmi_line(true);
	const bool was = !nes.cpu.nmiPending;
	nes_nmi_line(was);
	nes.cpu.nmiPending = pending;
	return was;
}

#define PLACES (1u << 24)
static uint8_t seen[PLACES / 8], fresh[PLACES / 8];
static uint32_t *fresh_list;
static size_t fresh_count, fresh_capacity, seen_count;
static uint64_t frames_before;

static void on_instruction(void *user, M6502 *cpu)
{
	(void)user;
	const uint32_t place = machine_place(cpu->pc) & (PLACES - 1);
	const uint8_t bit = (uint8_t)(1u << (place & 7));
	if ((seen[place >> 3] & bit) || (fresh[place >> 3] & bit))
		return;
	fresh[place >> 3] |= bit;
	if (fresh_count == fresh_capacity)
		fresh_list = realloc(fresh_list, (fresh_capacity = fresh_capacity ? fresh_capacity * 2 : 4096) * sizeof *fresh_list);
	fresh_list[fresh_count++] = place;
}

/* the scroll where the picture ends (the vertical blank's start: what the frame's last part was drawn with) */
static int scroll_x, scroll_y;
static long scrolled_x, scrolled_y;     /* the steps of the frames run */

static void scroll_now(int *x, int *y)
{
	const uint16_t t = nes.ppu.t;
	*x = (t >> 10 & 1) * 256 + (t & 31) * 8 + nes.ppu.fineX;
	*y = (t >> 11 & 1) * 240 + (t >> 5 & 31) * 8 + (t >> 12 & 7);
}

static int short_way(int step, int size)
{
	step %= size;
	if (step >= size / 2)
		step -= size;
	if (step < -size / 2)
		step += size;
	return step;
}

static void frame_done(void *user)
{
	(void)user;
	machine_end_frame();
	int x, y;
	scroll_now(&x, &y);
	const int step_x = short_way(x - scroll_x, 512), step_y = short_way(y - scroll_y, 480);
	if (abs(step_x) <= 32 && abs(step_y) <= 32)
	{
		scrolled_x += step_x;
		scrolled_y += step_y;
	}
	scroll_x = x, scroll_y = y;
}

static uint64_t fnv(const void *data, size_t size)
{
	const uint8_t *bytes = data;
	uint64_t hash = 0xcbf29ce484222325ull;
	for (size_t i = 0; i < size; i++)
	{
		hash ^= bytes[i];
		hash *= 0x100000001b3ull;
	}
	return hash;
}

typedef struct
{
	Nes *board;
	uint8_t *chr;
	bool nmiLine;
	uint8_t *seen;
	size_t seenCount;
} Slot;

static Slot slots[64];

static uint8_t parse_pad(const char *text)
{
	static const char letters[] = "UDLRABsS";
	uint8_t mask = 0;
	for (const char *c = text; *c && *c != '-'; c++)
	{
		const char *at = strchr(letters, *c);
		if (at && *c)
			mask |= (uint8_t)(1 << (at - letters));
	}
	return mask;
}

static void run_frames(long count, uint8_t pad)
{
	nes_set_buttons(1, pad);
	nes_set_buttons(2, 0);
	scroll_now(&scroll_x, &scroll_y);
	scrolled_x = scrolled_y = 0;
	for (long k = 0; k < count; k++)
	{
		const uint64_t frame = nes.frames;
		while (nes.frames == frame)
			m6502_run(&nes.cpu);
	}
}

int main(int argc, char **argv)
{
	if (argc < 2)
	{
		fprintf(stderr, "Usage: nes_explore ROM (then commands on stdin)\n");
		return 1;
	}
	FILE *file = fopen(argv[1], "rb");
	if (!file)
	{
		fprintf(stderr, "Cannot read %s\n", argv[1]);
		return 1;
	}
	fseek(file, 0, SEEK_END);
	const size_t size = (size_t)ftell(file);
	fseek(file, 0, SEEK_SET);
	uint8_t *rom = malloc(size ? size : 1);
	if (fread(rom, 1, size, file) != size)
		return 1;
	fclose(file);
	char why[256];
	if (!machine_load(rom, size, why, sizeof why))
	{
		fprintf(stderr, "%s: %s\n", argv[1], why);
		return 1;
	}
	const MachineHost host = { frame_done, NULL, NULL, NULL };
	machine_set_host(&host);
	nes.cpu.onInstruction = on_instruction;
	frames_before = nes.frames;
	char line[256];
	while (fgets(line, sizeof line, stdin))
	{
		char command[32] = "", argument[64] = "-";
		long number = 0;
		const int got = sscanf(line, "%31s %ld %63s", command, &number, argument);
		if (got < 1)
			continue;
		if (!strcmp(command, "run") && got >= 2)
		{
			run_frames(number, parse_pad(argument));
			printf("ok %" PRIu64 " %zu %zu %016" PRIx64 " %016" PRIx64 " %ld %ld\n", nes.frames - frames_before,
				fresh_count, seen_count, fnv(nes.ram, sizeof nes.ram), fnv(nes.ppu.picture, sizeof nes.ppu.picture),
				scrolled_x, scrolled_y);
		}
		else if (!strcmp(command, "begin"))
		{
			for (size_t i = 0; i < fresh_count; i++)
				fresh[fresh_list[i] >> 3] = 0;
			fresh_count = 0;
			printf("ok\n");
		}
		else if (!strcmp(command, "commit"))
		{
			for (size_t i = 0; i < fresh_count; i++)
			{
				const uint32_t place = fresh_list[i];
				fresh[place >> 3] = 0;
				if (!(seen[place >> 3] & (1u << (place & 7))))
				{
					seen[place >> 3] |= (uint8_t)(1u << (place & 7));
					seen_count++;
				}
			}
			fresh_count = 0;
			printf("ok %zu\n", seen_count);
		}
		else if ((!strcmp(command, "save") || !strcmp(command, "load")) && got >= 2 && number >= 0 && number < 64)
		{
			Slot *slot = &slots[number];
			const size_t chr = CHR_RAM_SIZE;
			if (command[0] == 's')
			{
				if (!slot->board)
				{
					slot->board = malloc(sizeof nes);
					slot->chr = malloc(chr ? chr : 1);
					slot->seen = malloc(sizeof seen);
				}
				memcpy(slot->seen, seen, sizeof seen);
				slot->seenCount = seen_count;
				memcpy(slot->board, &nes, sizeof nes);
				memcpy(slot->chr, CHR_RAM, chr);
				slot->nmiLine = nmi_line();
				printf("ok\n");
			}
			else if (slot->board)
			{
				memcpy(&nes, slot->board, sizeof nes);
				memcpy(CHR_RAM, slot->chr, chr);
				memcpy(seen, slot->seen, sizeof seen);
				seen_count = slot->seenCount;
				const bool pending = nes.cpu.nmiPending;
				nes_nmi_line(slot->nmiLine);
				nes.cpu.nmiPending = pending;
				printf("ok\n");
			}
			else
				printf("error: slot %ld is empty\n", number);
		}
		else if (!strcmp(command, "ram"))
		{
			printf("ok ");
			for (size_t i = 0; i < sizeof nes.ram; i++)
				printf("%02X", nes.ram[i]);
			printf("\n");
		}
		else if (!strcmp(command, "quit"))
			break;
		else
			printf("error: %s", line);
		fflush(stdout);
	}
	return 0;
}
