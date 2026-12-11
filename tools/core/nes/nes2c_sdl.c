/**
 *    Name:        nes2c_sdl.c
 *    Description: the window, sound and pads of a game nes2c made (tools/core/nes/nes2c.py copies this file into
 *                 the game's project as platform/nes2c_sdl.c): the game's readable C runs on the reference's board,
 *                 and each frame the board ends is shown, heard and answered with the pads, at the NES's rate
 *
 *    Usage: game ROM [--scale N]
 *    The ROM is the game's dump the C was made from (its graphics and tables are read from it, as the cartridge's).
 *    Keys: arrows, X (A), Z (B), Enter (Start), Right Shift or Space (Select), Escape to quit; or the first gamepad.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <SDL3/SDL.h>

#include "nes_runtime.h"

#define AUDIO_RATE 48000
#define CPU_RATE 1789773.0
#define FRAME_NS 16639267ull           /* 1 / 60.0988 s */

static SDL_Window *window;
static SDL_Renderer *renderer;
static SDL_Texture *texture;
static SDL_AudioStream *audio;
static SDL_Gamepad *gamepad;
static uint32_t palette[512];
static uint32_t pixels[NES_WIDTH * NES_HEIGHT];
static uint64_t next_frame;
static double audio_phase;              /* where the next output sample starts, in the frame's samples */

static void quit(void)
{
	SDL_Quit();
	exit(0);
}

static uint8_t buttons(void)
{
	const bool *keys = SDL_GetKeyboardState(NULL);
	uint8_t b = 0;
	if (keys[SDL_SCANCODE_UP]) b |= NES_UP;
	if (keys[SDL_SCANCODE_DOWN]) b |= NES_DOWN;
	if (keys[SDL_SCANCODE_LEFT]) b |= NES_LEFT;
	if (keys[SDL_SCANCODE_RIGHT]) b |= NES_RIGHT;
	if (keys[SDL_SCANCODE_X]) b |= NES_A;
	if (keys[SDL_SCANCODE_Z]) b |= NES_B;
	if (keys[SDL_SCANCODE_RETURN]) b |= NES_START;
	if (keys[SDL_SCANCODE_RSHIFT] || keys[SDL_SCANCODE_SPACE]) b |= NES_SELECT;
	if (gamepad)
	{
		if (SDL_GetGamepadButton(gamepad, SDL_GAMEPAD_BUTTON_DPAD_UP)) b |= NES_UP;
		if (SDL_GetGamepadButton(gamepad, SDL_GAMEPAD_BUTTON_DPAD_DOWN)) b |= NES_DOWN;
		if (SDL_GetGamepadButton(gamepad, SDL_GAMEPAD_BUTTON_DPAD_LEFT)) b |= NES_LEFT;
		if (SDL_GetGamepadButton(gamepad, SDL_GAMEPAD_BUTTON_DPAD_RIGHT)) b |= NES_RIGHT;
		if (SDL_GetGamepadButton(gamepad, SDL_GAMEPAD_BUTTON_EAST)) b |= NES_A;
		if (SDL_GetGamepadButton(gamepad, SDL_GAMEPAD_BUTTON_SOUTH)) b |= NES_B;
		if (SDL_GetGamepadButton(gamepad, SDL_GAMEPAD_BUTTON_START)) b |= NES_START;
		if (SDL_GetGamepadButton(gamepad, SDL_GAMEPAD_BUTTON_BACK)) b |= NES_SELECT;
	}
	/* (no opposite directions at once: the pad's rocker cannot) */
	if ((b & (NES_UP | NES_DOWN)) == (NES_UP | NES_DOWN)) b &= (uint8_t)~NES_DOWN;
	if ((b & (NES_LEFT | NES_RIGHT)) == (NES_LEFT | NES_RIGHT)) b &= (uint8_t)~NES_RIGHT;
	return b;
}

/* the frame's sound, one sample per CPU cycle, as AUDIO_RATE samples: each the mean of the cycles it covers */
static void play_sound(void)
{
	static int16_t out[2048];
	const double step = CPU_RATE / AUDIO_RATE;
	int made = 0;
	double at = audio_phase;
	while (at + step <= nes.sampleCount && made < (int)(sizeof out / sizeof out[0]))
	{
		const int from = (int)at, to = (int)(at + step);
		int32_t sum = 0;
		for (int k = from; k < to; k++)
			sum += nes.samples[k];
		out[made++] = (int16_t)(sum / (to > from ? to - from : 1));
		at += step;
	}
	audio_phase = at - nes.sampleCount;
	if (audio && made)
		SDL_PutAudioStreamData(audio, out, made * (int)sizeof out[0]);
}

/* a frame ended (the board's line 241): shown, heard, the pads read for the next, and the NES's pace kept */
static void frame_done(void *user)
{
	(void)user;
	for (int i = 0; i < NES_WIDTH * NES_HEIGHT; i++)
		pixels[i] = palette[nes.ppu.picture[i] & 511];
	SDL_UpdateTexture(texture, NULL, pixels, NES_WIDTH * 4);
	SDL_RenderClear(renderer);
	SDL_RenderTexture(renderer, texture, NULL, NULL);
	SDL_RenderPresent(renderer);
	play_sound();
	machine_end_frame();
	SDL_Event event;
	while (SDL_PollEvent(&event))
	{
		if (event.type == SDL_EVENT_QUIT)
			quit();
		if (event.type == SDL_EVENT_KEY_DOWN && event.key.scancode == SDL_SCANCODE_ESCAPE)
			quit();
		if (event.type == SDL_EVENT_GAMEPAD_ADDED && !gamepad)
			gamepad = SDL_OpenGamepad(event.gdevice.which);
	}
	nes_set_buttons(1, buttons());
	nes_set_buttons(2, 0);
	const uint64_t now = SDL_GetTicksNS();
	if (!next_frame || now > next_frame + 4 * FRAME_NS)
		next_frame = now;
	next_frame += FRAME_NS;
	if (next_frame > now)
		SDL_DelayNS(next_frame - now);
}

int main(int argc, char **argv)
{
	if (argc < 2)
	{
		fprintf(stderr, "Usage: %s ROM [--scale N]\n", argv[0]);
		return 1;
	}
	int scale = 3;
	for (int i = 2; i + 1 < argc; i++)
		if (!strcmp(argv[i], "--scale"))
			scale = atoi(argv[++i]);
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
	{
		fprintf(stderr, "Cannot read %s\n", argv[1]);
		return 1;
	}
	fclose(file);
	char why[256];
	if (!machine_load(rom, size, why, sizeof why))
	{
		fprintf(stderr, "%s: %s\n", argv[1], why);
		return 1;
	}
	if (!SDL_Init(SDL_INIT_VIDEO | SDL_INIT_AUDIO | SDL_INIT_GAMEPAD))
	{
		fprintf(stderr, "SDL: %s\n", SDL_GetError());
		return 1;
	}
	if (!SDL_CreateWindowAndRenderer("nes2c", NES_WIDTH * scale, NES_HEIGHT * scale, SDL_WINDOW_RESIZABLE, &window,
		&renderer))
	{
		fprintf(stderr, "SDL: %s\n", SDL_GetError());
		return 1;
	}
	SDL_SetRenderLogicalPresentation(renderer, NES_WIDTH, NES_HEIGHT, SDL_LOGICAL_PRESENTATION_INTEGER_SCALE);
	texture = SDL_CreateTexture(renderer, SDL_PIXELFORMAT_XRGB8888, SDL_TEXTUREACCESS_STREAMING, NES_WIDTH, NES_HEIGHT);
	SDL_SetTextureScaleMode(texture, SDL_SCALEMODE_NEAREST);
	const SDL_AudioSpec spec = { SDL_AUDIO_S16, 1, AUDIO_RATE };
	audio = SDL_OpenAudioDeviceStream(SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK, &spec, NULL, NULL);
	if (audio)
		SDL_ResumeAudioStreamDevice(audio);
	else
		fprintf(stderr, "SDL: no sound (%s)\n", SDL_GetError());
	for (int i = 0; i < 512; i++)
		palette[i] = nes_palette((uint16_t)i);
	const MachineHost host = { frame_done, NULL, NULL, NULL };
	machine_set_host(&host);
	nes_readable_run();         /* (never returns: frames end in frame_done) */
	return 0;
}
