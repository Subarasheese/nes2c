/**
 *    Name:        port.h
 *    Description: what a game's port says about itself (games/<game>/port/game.c), and the frontend's config
 *
 *    The frontend (port_main.c) is the same for every NES game: it runs the game's readable C on the board of
 *    nes_machine.h (the reference's: ares's Famicom core in C) with the runtime of nes_runtime.h, on a thread of
 *    its own, and shows its frames with SDL3: a window, sound, the keyboard and gamepads (SDL3's gamepad API:
 *    XInput on Windows). A game adds only a PortGame.
 *
 *    A game layer may also replace functions of the C (port.cmake's OVERRIDE): the C's definition of each such
 *    function is renamed NAME_original (PORT_ORIGINAL(NAME)), its callers call the game layer's NAME, and
 *    port_originals.h declares the originals.
 */
#ifndef PORT_H
#define PORT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "nes_machine.h"

/* the original of a function the game layer replaces (port.cmake's OVERRIDE) */
#define PORT_ORIGINAL(name) name##_original

/* the pads' buttons, bit by bit: nes.h's NES_UP... (the input scripts' letters U D L R A B s S, in that order) */
enum
{
	PORT_UP, PORT_DOWN, PORT_LEFT, PORT_RIGHT, PORT_A, PORT_B, PORT_SELECT, PORT_START, PORT_BUTTONS
};

#define PORT_EXTRA_ROMS 4
#define PORT_SETTINGS 8

/* a setting of the game layer's own, in the config's [Game] section: read into 'value' (which holds the default
   until then), and written with the defaults the first time */
typedef struct PortSetting
{
	const char *key;            /* NULL: none */
	const char *comment;        /* a line above it in the file (NULL: none) */
	char *value;                /* the game layer's buffer */
	size_t size;
} PortSetting;

/* another ROM a game layer needs beside the game's (the player's own dump too): named in the config's [General] */
typedef struct PortRom
{
	const char *key;            /* its [General] setting: "<key> = path" */
	const char *title;          /* the game it is, for messages */
	const char *rom_name;       /* the file looked for next to the program when the config names none */
	const char *sha1;           /* the SHA-1 of the dump without an iNES header (40 hex digits) */
} PortRom;

/* a ROM as the frontend read it: its bytes (with the iNES header, when it had one), checked */
typedef struct PortFile
{
	uint8_t *data;
	size_t size;
} PortFile;

typedef struct PortGame
{
	const char *title;          /* the window's title */
	const char *short_name;     /* files: <short_name>.ini, <short_name>.sav */
	const char *rom_name;       /* the ROM looked for when the config names none */
	const char *sha1;           /* the SHA-1 of the dump without an iNES header: the right ROM (NULL: any) */
	/* optional, for a game layer that changes the game (port.cmake's OVERRIDE): */
	PortRom extra_roms[PORT_EXTRA_ROMS];   /* other ROMs it needs (key NULL: none) */
	PortSetting settings[PORT_SETTINGS];   /* its own settings ([Game]) */
	/* before the game's ROM goes onto the board (the board is free: the layer may run another game on it), with the
	   extra ROMs in the order above; false and a message in 'why' stop the program */
	bool (*prepare)(const PortFile *extras, char *why, size_t why_size);
	/* the game's ROM is on the board and powered on (its battery RAM loaded): before the C's reset runs */
	void (*loaded)(void);
} PortGame;

extern const PortGame port_game;   /* the game's port defines it */

typedef struct PortConfig
{
	char rom[1024];
	char extra[PORT_EXTRA_ROMS][1024];   /* the PortGame's extra_roms, by key */
	int scale;                  /* the window: 256 x the visible lines, times scale */
	bool fullscreen;
	bool vsync;
	bool aspect_8_7;            /* the NES's pixels as a TV shows them (8:7), else square */
	bool linear;                /* smooth scaling */
	int overscan;               /* lines hidden at the top and at the bottom (a TV hides about 8) */
	bool sound;
	int frequency;
	int latency_frames;         /* the sound queued ahead, in frames */
	int volume;                 /* percent */
	int keys[PORT_BUTTONS];     /* SDL scancodes */
	bool gamepad;
	bool positional;            /* NES buttons by their place on the pad (B: south, A: east), else by their labels */
	int deadzone;               /* the left stick as the D-pad, past this */
	int quit_key, fullscreen_key;
	bool incomplete;            /* the file lacks some of the game layer's settings: written again with them */
} PortConfig;

void port_config_defaults(PortConfig *config);
bool port_config_load(PortConfig *config, const char *path);    /* false: no file (the defaults stay) */
bool port_config_save(const PortConfig *config, const char *path);

/* port_sha1.c: the SHA-1 of 'size' bytes as 40 lowercase hex digits and a NUL */
void port_sha1(const uint8_t *data, size_t size, char hex[41]);
/* the dump without its iNES header ("NES" 1A, 16 bytes, and a 512-byte trainer when it says so) */
const uint8_t *port_rom_body(const uint8_t *data, size_t size, size_t *body_size);

#endif
