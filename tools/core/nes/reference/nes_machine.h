/**
 *    Name:        nes_machine.h
 *    Description: the NES board (ares/, ported from ares's Famicom core) and its two timings, as one library: the
 *                 reference tool runs the original game on it (nesref.c), and a game's C will run on the same
 *                 board
 *
 *    Two ways to run the original program:
 *    - accurate (machine_run_accurate): ares's timing. After each CPU access the board runs a cycle (the APU's,
 *      the cartridge's and three PPU dots); the CPU samples its interrupt lines where ares's core does (before an
 *      instruction's last cycle), and the OAM and DMC DMAs halt it on its next read, as in ares.
 *    - lazy (machine_run_lazy): the timing a game's C keeps, which it can match exactly. The board (PPU, APU,
 *      mapper) advances only where a block of the C starts and before an access to its registers ($2000-$401F,
 *      and the mapper's at $8000-$FFFF on UxROM and MMC3), all the cycles since at once; accesses to work RAM,
 *      cartridge RAM and ROM only count their cycle (and whether it is a write). An interrupt is taken only where
 *      a block starts, when the core's last sampling saw one (the NMI's edge, or an IRQ line with I clear): the
 *      place of the sampling is noted, and the lines are read there as the board catches up. The OAM DMA runs
 *      right after the write to $4014 (513 or 514 cycles, by the cycle's parity), a DMC fetch before the first
 *      read after the APU asks for it, neither with the dummy reads of the CPU's address unless that read is a
 *      register's. Without leaders (machine_load_leaders) every instruction starts a block, and the lazy model
 *      runs the same instructions on the same values as the accurate one.
 *    A frame ends where the PPU enters line 241 (the vertical blank) as it runs; the host learns it from
 *    MachineHost.frame_done, called from inside the board's cycle (in the lazy model, as it catches up).
 *
 *    A place is where code is: (bank << 16) | address, the bank the 8 KB PRG-ROM bank mapped at the address
 *    (its ROM offset >> 13) for $8000-$FFFF, 0 below (work RAM, cartridge RAM).
 */
#ifndef NES_MACHINE_H
#define NES_MACHINE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "nes.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct MachineHost
{
	void (*frame_done)(void *user);                    /* a frame ended (line 241 began) */
	void (*block)(void *user, uint32_t place);         /* a block starts (lazy model; may be NULL) */
	void (*instruction)(void *user, M6502 *cpu);       /* the core starts an instruction (may be NULL) */
	void *user;
} MachineHost;

bool machine_load(const uint8_t *rom, size_t size, char *why, size_t whySize);   /* a copy is kept; powers on */
void machine_set_host(const MachineHost *host);
bool machine_load_leaders(const char *path);           /* lines "PLACE L" (a block starts) or "PLACE -" (inside) */
bool machine_found(uint32_t place);                    /* an instruction of the leaders' (true with none loaded) */
void machine_run_accurate(void);                       /* never returns: frames end in the host */
void machine_run_lazy(void);                           /* never returns */
void machine_lazy_core(void);                          /* the lazy model's hooks on the core, for a game's readable
                                                          C (nes/runtime/): the code it still runs on the core */
bool machine_lazy_block(uint32_t place);               /* a block of the readable C starts: the host is told, the
                                                          board catches up, and the lines are sampled where the
                                                          C noted (nes.polls): whether an interrupt is pending */
uint32_t machine_place(uint16_t address);              /* the place of a CPU address as the mapper has it now */
uint64_t machine_cycles(void);                         /* CPU cycles, the ones the board owes included */

/* the checks of a frame: 64-bit FNV-1a of work RAM (2 KB; the ranges given as zeros), cartridge RAM (none: the
   hash of nothing), the nametables (CIRAM, 2 KB), the palette (32 bytes), OAM (256), CHR-RAM (the board's; none for CHR-ROM),
   the picture (256x240 9-bit colours, 16-bit little-endian words) and the frame's sound (the APU's sample of each
   cycle, 16-bit little-endian) */
#define MACHINE_HASHES 8
void machine_hashes(uint64_t hashes[MACHINE_HASHES], const long *blank_low, const long *blank_high, int blanks);
void machine_end_frame(void);                          /* the frame's sound is taken: the next frame's starts */

#ifdef __cplusplus
}
#endif

#endif
