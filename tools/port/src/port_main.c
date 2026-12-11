/**
 *    Name:        port_main.c
 *    Description: the NES port frontend: a game's readable C natively, with SDL3 (window, sound, keyboard,
 *                 gamepads) around the board of nes_machine.h and the runtime of nes_runtime.h
 *
 *    Usage: <game> [ROM] [--frames N] [--screenshot FRAME file.bmp] [--input script.txt] [--hashes file.txt
 *                  [--blank LOW HIGH]...] [--fast] [--leaders file]
 *    The ROM: the argument, else the config's rom, else PortGame.rom_name next to the program; its SHA-1 (without
 *    an iNES header) must be PortGame.sha1. --frames quits after N frames, --screenshot saves the picture (256x240)
 *    after FRAME frames (checks without a person, e.g. with SDL_VIDEO_DRIVER=dummy SDL_AUDIO_DRIVER=dummy; it may be given
 *    several times).
 *    --input replays the pads from a script (nesref's: lines "FRAME BUTTONS [BUTTONS2]", letters among U D L R A B
 *    s S, '-' for none), --hashes writes nesref's hashes of each frame (nesref --hashes, --blank as there): the port
 *    itself checked against the reference, frame by frame. --fast runs without the pace (and without sound).
 *    --leaders gives the C's leaders.txt, for code the C still runs on the core (none, once the C is complete).
 *    The game runs on a thread of its own, from its reset (its C never returns). At the end of each frame
 *    (MachineHost.frame_done, on the game's stack, inside the board's cycle) it hands the picture and the sound over
 *    and waits; the main thread shows them, takes the pads, and lets the next frame run. Quitting jumps out of the
 *    game's thread (longjmp to where it started: nothing of the C needs unwinding).
 *    The pace is the sound's (60.0988 frames a second, NTSC: the sound queue is kept 'latency_frames' deep), or a
 *    timer when sound is off. Files: <short_name>.ini (written with the defaults the first time) and
 *    <short_name>.sav (the cartridge's battery RAM, for boards that have one) next to the program.
 */
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <SDL3/SDL.h>
#include <SDL3/SDL_main.h>

#include "nes_runtime.h"
#include "port.h"

#define FRAME_NS 16639267ull    /* NTSC: 89341.5 PPU dots of 186.24 ns, 60.0988 frames a second */
#define CPU_RATE 1789772.727    /* the APU's samples: one a CPU cycle */
#define MAX_SAMPLES 4096        /* output samples in a frame, at most */
#define MAX_BLANKS 8
#define MAX_SCREENSHOTS 64

typedef struct Shared
{
	SDL_Semaphore *ready, *go;
	SDL_AtomicInt quit;
	uint32_t pixels[NES_WIDTH * NES_HEIGHT];    /* XRGB8888 */
	int16_t samples[NES_SAMPLES_MAX];           /* the APU's, one a CPU cycle */
	int sample_count;
	uint8_t buttons[2];
	bool hashing;
	long blank_low[MAX_BLANKS], blank_high[MAX_BLANKS];
	int blanks;
	uint64_t hashes[MACHINE_HASHES];            /* the frame's, when hashing */
} Shared;

static Shared shared;
static jmp_buf game_exit;
static uint32_t palette[512];

static void frame_done(void *user)
{
	Shared *s = user;
	if (s->hashing)
		machine_hashes(s->hashes, s->blank_low, s->blank_high, s->blanks);
	for (int i = 0; i < NES_WIDTH * NES_HEIGHT; i++)
		s->pixels[i] = palette[nes.ppu.picture[i] & 511];
	s->sample_count = nes.sampleCount;
	memcpy(s->samples, nes.samples, (size_t)nes.sampleCount * sizeof(int16_t));
	machine_end_frame();
	SDL_SignalSemaphore(s->ready);
	SDL_WaitSemaphore(s->go);
	if (SDL_GetAtomicInt(&s->quit))
		longjmp(game_exit, 1);
	nes_set_buttons(1, s->buttons[0]);
	nes_set_buttons(2, s->buttons[1]);
}

static int game_thread(void *user)
{
	(void)user;
	if (!setjmp(game_exit))
		nes_readable_run();
	return 0;
}

static void file_beside(char *path, size_t size, const char *base, const char *name, const char *extension)
{
	SDL_snprintf(path, size, "%s%s%s", base ? base : "", name, extension);
}

/* a dump read and checked (its SHA-1 without the iNES header): false and a message otherwise */
static bool load_rom(PortFile *file, const char *path, const char *title, const char *sha1, const char *setting,
	char *why, size_t why_size)
{
	file->data = SDL_LoadFile(path, &file->size);
	if (!file->data)
	{
		SDL_snprintf(why, why_size, "Cannot read %s's ROM %s.\nPut your own dump of the game there, or name it in "
			"%s.ini ([General] %s = ...).", title, path, port_game.short_name, setting);
		return false;
	}
	if (sha1)
	{
		size_t body_size;
		const uint8_t *body = port_rom_body(file->data, file->size, &body_size);
		char hex[41];
		port_sha1(body, body_size, hex);
		if (SDL_strcasecmp(hex, sha1))
		{
			SDL_snprintf(why, why_size, "%s is not %s: its SHA-1 (without an iNES header) is %s, %s expected.",
				path, title, hex, sha1);
			SDL_free(file->data);
			file->data = NULL;
			return false;
		}
	}
	return true;
}

typedef struct
{
	long frame;
	uint8_t pads[2];
} Press;

static uint8_t parse_pad(const char *text)
{
	static const char letters[] = "UDLRABsS";
	uint8_t mask = 0;
	for (const char *c = text; *c && *c != '-'; c++)
	{
		const char *at = strchr(letters, *c);
		if (at)
			mask |= (uint8_t)(1 << (at - letters));
	}
	return mask;
}

/* nesref's input script: NULL if it cannot be read */
static Press *read_script(const char *path, int *count)
{
	FILE *file = fopen(path, "r");
	if (!file)
		return NULL;
	int capacity = 64;
	Press *presses = SDL_malloc(capacity * sizeof(Press));
	*count = 0;
	char line[256];
	while (fgets(line, sizeof(line), file))
	{
		char *hash = strchr(line, '#');
		if (hash)
			*hash = 0;
		long frame;
		char pads[2][64] = { "-", "-" };
		if (sscanf(line, "%ld %63s %63s", &frame, pads[0], pads[1]) < 2)
			continue;
		if (*count == capacity)
			presses = SDL_realloc(presses, (capacity *= 2) * sizeof(Press));
		presses[(*count)++] = (Press){ frame, { parse_pad(pads[0]), parse_pad(pads[1]) } };
	}
	fclose(file);
	return presses;
}

/* what the script holds in frame 'frame' (the last line at or before it) */
static void script_buttons(const Press *presses, int count, long frame, uint8_t pads[2])
{
	pads[0] = pads[1] = 0;
	for (int i = 0; i < count && presses[i].frame <= frame; i++)
		pads[0] = presses[i].pads[0], pads[1] = presses[i].pads[1];
}

/* pad 1 from the keyboard and every gamepad open */
static uint8_t read_pads(const PortConfig *config, SDL_Gamepad **pads, int pad_count)
{
	unsigned buttons = 0;
	const bool *keys = SDL_GetKeyboardState(NULL);
	for (int button = 0; button < PORT_BUTTONS; button++)
		if (keys[config->keys[button]])
			buttons |= 1u << button;
	for (int i = 0; config->gamepad && i < pad_count; i++)
	{
		SDL_Gamepad *pad = pads[i];
		if (!pad)
			continue;
		/* the face buttons: by place (B the bottom one, A the right one; the other two the same, for turns of the
		   hand) or by the labels printed on them */
		static const SDL_GamepadButton faces[4] = {
			SDL_GAMEPAD_BUTTON_SOUTH, SDL_GAMEPAD_BUTTON_EAST, SDL_GAMEPAD_BUTTON_WEST, SDL_GAMEPAD_BUTTON_NORTH
		};
		for (int face = 0; face < 4; face++)
		{
			if (!SDL_GetGamepadButton(pad, faces[face]))
				continue;
			int nes_button;
			if (config->positional)
			{
				static const int by_place[4] = { PORT_B, PORT_A, PORT_B, PORT_A };
				nes_button = by_place[face];
			}
			else
			{
				switch (SDL_GetGamepadButtonLabel(pad, faces[face]))
				{
				case SDL_GAMEPAD_BUTTON_LABEL_A: nes_button = PORT_A; break;
				case SDL_GAMEPAD_BUTTON_LABEL_B: nes_button = PORT_B; break;
				default: nes_button = -1; break;
				}
			}
			if (nes_button >= 0)
				buttons |= 1u << nes_button;
		}
		static const struct { SDL_GamepadButton pad; int nes; } others[] = {
			{ SDL_GAMEPAD_BUTTON_DPAD_UP, PORT_UP }, { SDL_GAMEPAD_BUTTON_DPAD_DOWN, PORT_DOWN },
			{ SDL_GAMEPAD_BUTTON_DPAD_LEFT, PORT_LEFT }, { SDL_GAMEPAD_BUTTON_DPAD_RIGHT, PORT_RIGHT },
			{ SDL_GAMEPAD_BUTTON_START, PORT_START }, { SDL_GAMEPAD_BUTTON_BACK, PORT_SELECT },
		};
		for (size_t k = 0; k < SDL_arraysize(others); k++)
			if (SDL_GetGamepadButton(pad, others[k].pad))
				buttons |= 1u << others[k].nes;
		const int x = SDL_GetGamepadAxis(pad, SDL_GAMEPAD_AXIS_LEFTX), y = SDL_GetGamepadAxis(pad, SDL_GAMEPAD_AXIS_LEFTY);
		if (x < -config->deadzone)
			buttons |= 1u << PORT_LEFT;
		if (x > config->deadzone)
			buttons |= 1u << PORT_RIGHT;
		if (y < -config->deadzone)
			buttons |= 1u << PORT_UP;
		if (y > config->deadzone)
			buttons |= 1u << PORT_DOWN;
	}
	/* (a pad cannot press both ways at once: the game may not expect it) */
	if ((buttons & (1u << PORT_LEFT)) && (buttons & (1u << PORT_RIGHT)))
		buttons &= ~((1u << PORT_LEFT) | (1u << PORT_RIGHT));
	if ((buttons & (1u << PORT_UP)) && (buttons & (1u << PORT_DOWN)))
		buttons &= ~((1u << PORT_UP) | (1u << PORT_DOWN));
	return (uint8_t)buttons;
}

/* where the picture goes in the window: as large as fits, at the aspect asked for */
static SDL_FRect picture_place(SDL_Renderer *renderer, const PortConfig *config)
{
	int width, height;
	SDL_GetCurrentRenderOutputSize(renderer, &width, &height);
	const float lines = (float)(NES_HEIGHT - 2 * config->overscan);
	const float aspect = (config->aspect_8_7 ? 256.0f * 8.0f / 7.0f : 256.0f) / lines;
	float w = (float)width, h = w / aspect;
	if (h > (float)height)
	{
		h = (float)height;
		w = h * aspect;
	}
	return (SDL_FRect){ ((float)width - w) / 2, ((float)height - h) / 2, w, h };
}

/* the cartridge's battery RAM: its size (0: none) */
static size_t battery_size(void) { return nes.cart.battery ? nes.cart.prgRamSize : 0; }

static void save_battery(const char *path, uint8_t **last)
{
	const size_t size = battery_size();
	if (!size)
		return;
	if (*last && !memcmp(*last, nes.cart.prgRam, size))
		return;
	if (!SDL_SaveFile(path, nes.cart.prgRam, size))
		SDL_Log("cannot write %s: %s", path, SDL_GetError());
	if (!*last)
		*last = SDL_malloc(size);
	memcpy(*last, nes.cart.prgRam, size);
}

/* the APU's samples of a frame (one a CPU cycle) as 'frequency' samples: each the mean of the cycles it covers,
   without the DAC's constant part (the console's high-pass filter, about 37 Hz here) */
typedef struct
{
	double step, phase;         /* CPU cycles a sample, and where the next one starts in the frame's */
	double last_in, last_out;
	double gain;
} Resampler;

static int resample(Resampler *r, const int16_t *in, int count, int16_t *out)
{
	int made = 0;
	double at = r->phase;
	while (at + r->step <= count && made < MAX_SAMPLES)
	{
		const int from = (int)at, to = (int)(at + r->step);
		int32_t sum = 0;
		for (int k = from; k < to; k++)
			sum += in[k];
		const double value = (double)sum / (to > from ? to - from : 1);
		r->last_out = 0.995 * r->last_out + value - r->last_in;
		r->last_in = value;
		const double sample = r->last_out * r->gain;
		out[made++] = (int16_t)(sample > 32767 ? 32767 : sample < -32768 ? -32768 : sample);
		at += r->step;
	}
	r->phase = at - count;
	if (r->phase < 0)
		r->phase = 0;
	return made;
}

static void usage(const char *program)
{
	fprintf(stderr, "Usage: %s [ROM] [--frames N] [--screenshot FRAME file.bmp] [--input script.txt] "
		"[--hashes file.txt [--blank LOW HIGH]...] [--fast] [--leaders file]\n", program);
}

static void fail(const char *why)
{
	SDL_ShowSimpleMessageBox(SDL_MESSAGEBOX_ERROR, port_game.title, why, NULL);
	fprintf(stderr, "%s\n", why);
	SDL_Quit();
	exit(1);
}

int main(int argc, char **argv)
{
	if (!SDL_Init(SDL_INIT_VIDEO | SDL_INIT_AUDIO | SDL_INIT_GAMEPAD))
	{
		fprintf(stderr, "SDL: %s\n", SDL_GetError());
		return 1;
	}
	const char *base = SDL_GetBasePath();
	char ini_path[1200], save_path[1200], rom_path[1200];
	file_beside(ini_path, sizeof(ini_path), base, port_game.short_name, ".ini");
	file_beside(save_path, sizeof(save_path), base, port_game.short_name, ".sav");
	PortConfig config;
	port_config_defaults(&config);
	if (!port_config_load(&config, ini_path) || config.incomplete)
		port_config_save(&config, ini_path);
	const char *leaders_path = NULL;
	const char *rom_argument = NULL, *script_path = NULL, *hashes_path = NULL;
	const char *screenshot_paths[MAX_SCREENSHOTS];
	long frame_limit = -1, screenshot_frames[MAX_SCREENSHOTS];
	int screenshots = 0;
	bool fast = false;
	for (int i = 1; i < argc; i++)
	{
		if (!strcmp(argv[i], "--frames") && i + 1 < argc)
			frame_limit = strtol(argv[++i], NULL, 0);
		else if (!strcmp(argv[i], "--screenshot") && i + 2 < argc && screenshots < MAX_SCREENSHOTS)
		{
			screenshot_frames[screenshots] = strtol(argv[++i], NULL, 0);
			screenshot_paths[screenshots++] = argv[++i];
		}
		else if (!strcmp(argv[i], "--input") && i + 1 < argc)
			script_path = argv[++i];
		else if (!strcmp(argv[i], "--hashes") && i + 1 < argc)
			hashes_path = argv[++i];
		else if (!strcmp(argv[i], "--blank") && i + 2 < argc && shared.blanks < MAX_BLANKS)
		{
			const long low = strtol(argv[++i], NULL, 16), high = strtol(argv[++i], NULL, 16);
			if (low < 0 || high > 0x7ff || low > high)
			{
				fprintf(stderr, "--blank takes offsets of work RAM, 0 to 7FF\n");
				return 1;
			}
			shared.blank_low[shared.blanks] = low;
			shared.blank_high[shared.blanks++] = high;
		}
		else if (!strcmp(argv[i], "--leaders") && i + 1 < argc)
			leaders_path = argv[++i];
		else if (!strcmp(argv[i], "--fast"))
			fast = true;
		else if (argv[i][0] != '-' && !rom_argument)
			rom_argument = argv[i];
		else
		{
			usage(argv[0]);
			SDL_Quit();
			return 1;
		}
	}
	if (rom_argument)
		SDL_strlcpy(rom_path, rom_argument, sizeof(rom_path));
	else if (config.rom[0])
		SDL_strlcpy(rom_path, config.rom, sizeof(rom_path));
	else
		file_beside(rom_path, sizeof(rom_path), base, port_game.rom_name, "");

	char why[1600];
	/* the game layer's other ROMs, then its preparation (the board is free), then the game's ROM on the board */
	PortFile extras[PORT_EXTRA_ROMS] = { 0 };
	for (int k = 0; k < PORT_EXTRA_ROMS && port_game.extra_roms[k].key; k++)
	{
		const PortRom *wanted = &port_game.extra_roms[k];
		char path[1200];
		if (config.extra[k][0])
			SDL_strlcpy(path, config.extra[k], sizeof(path));
		else
			file_beside(path, sizeof(path), base, wanted->rom_name, "");
		if (!load_rom(&extras[k], path, wanted->title, wanted->sha1, wanted->key, why, sizeof(why)))
			fail(why);
	}
	if (port_game.prepare && !port_game.prepare(extras, why, sizeof(why)))
		fail(why);
	for (int k = 0; k < PORT_EXTRA_ROMS; k++)
		SDL_free(extras[k].data);
	PortFile rom;
	if (!load_rom(&rom, rom_path, port_game.title, port_game.sha1, "rom", why, sizeof(why)))
		fail(why);
	char board_why[256];
	if (!machine_load(rom.data, rom.size, board_why, sizeof(board_why)))
	{
		SDL_snprintf(why, sizeof(why), "The board does not take %s: %s.", rom_path, board_why);
		fail(why);
	}
	SDL_free(rom.data);
	if (leaders_path && !machine_load_leaders(leaders_path))
	{
		SDL_snprintf(why, sizeof(why), "Cannot read %s", leaders_path);
		fail(why);
	}
	int press_count = 0;
	Press *presses = NULL;
	if (script_path && !(presses = read_script(script_path, &press_count)))
	{
		SDL_snprintf(why, sizeof(why), "Cannot read %s", script_path);
		fail(why);
	}
	FILE *hashes_file = NULL;
	if (hashes_path && !(hashes_file = fopen(hashes_path, "w")))
	{
		SDL_snprintf(why, sizeof(why), "Cannot write %s", hashes_path);
		fail(why);
	}
	shared.hashing = hashes_file != NULL;
	/* (a check, replaying a script or writing hashes, starts from a clean cartridge and saves nothing) */
	const bool checking = presses || hashes_file;
	if (!checking && battery_size())
	{
		size_t size;
		uint8_t *battery = SDL_LoadFile(save_path, &size);
		if (battery && size == battery_size())
			memcpy(nes.cart.prgRam, battery, size);
		else if (battery)
			SDL_Log("%s does not fit the cartridge's battery RAM: not loaded", save_path);
		SDL_free(battery);
	}
	if (port_game.loaded)
		port_game.loaded();
	for (int i = 0; i < 512; i++)
		palette[i] = nes_palette((uint16_t)i);

	const int lines = NES_HEIGHT - 2 * config.overscan;
	SDL_Window *window = SDL_CreateWindow(port_game.title, 256 * config.scale * (config.aspect_8_7 ? 8 : 7) / 7,
		lines * config.scale, SDL_WINDOW_RESIZABLE | (config.fullscreen ? SDL_WINDOW_FULLSCREEN : 0));
	SDL_Renderer *renderer = window ? SDL_CreateRenderer(window, NULL) : NULL;
	SDL_Texture *texture = renderer ? SDL_CreateTexture(renderer, SDL_PIXELFORMAT_XRGB8888,
		SDL_TEXTUREACCESS_STREAMING, NES_WIDTH, lines) : NULL;
	if (!texture)
	{
		fprintf(stderr, "SDL: %s\n", SDL_GetError());
		SDL_Quit();
		return 1;
	}
	SDL_SetRenderVSync(renderer, config.vsync && !fast ? 1 : 0);
	SDL_SetTextureScaleMode(texture, config.linear ? SDL_SCALEMODE_LINEAR : SDL_SCALEMODE_NEAREST);
	SDL_HideCursor();

	SDL_AudioStream *audio = NULL;
	if (config.sound && !fast)
	{
		const SDL_AudioSpec spec = { SDL_AUDIO_S16, 1, config.frequency };
		audio = SDL_OpenAudioDeviceStream(SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK, &spec, NULL, NULL);
		if (audio)
			SDL_ResumeAudioStreamDevice(audio);
		else
			SDL_Log("no sound: %s", SDL_GetError());
	}
	Resampler resampler = { CPU_RATE / config.frequency, 0, 0, 0, config.volume / 100.0 };
	static int16_t sound[MAX_SAMPLES];
	const double samples_per_frame = (double)config.frequency * FRAME_NS / 1e9;

	SDL_Gamepad *pads[8] = { 0 };
	int pad_count = 0;

	shared.ready = SDL_CreateSemaphore(0);
	shared.go = SDL_CreateSemaphore(0);
	const MachineHost host = { frame_done, NULL, NULL, &shared };
	machine_set_host(&host);
	if (presses)
		script_buttons(presses, press_count, 0, shared.buttons);
	else
		shared.buttons[0] = read_pads(&config, pads, pad_count);
	nes_set_buttons(1, shared.buttons[0]);
	nes_set_buttons(2, shared.buttons[1]);
	/* (the game's C nests deep: a large stack) */
	const SDL_PropertiesID thread_properties = SDL_CreateProperties();
	SDL_SetPointerProperty(thread_properties, SDL_PROP_THREAD_CREATE_ENTRY_FUNCTION_POINTER, (void *)game_thread);
	SDL_SetStringProperty(thread_properties, SDL_PROP_THREAD_CREATE_NAME_STRING, "game");
	SDL_SetNumberProperty(thread_properties, SDL_PROP_THREAD_CREATE_STACKSIZE_NUMBER, 16 * 1024 * 1024);
	SDL_Thread *thread = SDL_CreateThreadWithProperties(thread_properties);
	SDL_DestroyProperties(thread_properties);

	uint8_t *battery_last = NULL;
	Uint64 next = SDL_GetTicksNS(), saved = SDL_GetTicks();
	long frame = 0;
	bool running = true;
	while (running)
	{
		SDL_Event event;
		while (SDL_PollEvent(&event))
		{
			if (event.type == SDL_EVENT_QUIT)
				running = false;
			else if (event.type == SDL_EVENT_KEY_DOWN && !event.key.repeat)
			{
				if ((int)event.key.scancode == config.quit_key)
					running = false;
				else if ((int)event.key.scancode == config.fullscreen_key
					|| (event.key.scancode == SDL_SCANCODE_RETURN && (event.key.mod & SDL_KMOD_ALT)))
				{
					config.fullscreen = !config.fullscreen;
					SDL_SetWindowFullscreen(window, config.fullscreen);
				}
			}
			else if (event.type == SDL_EVENT_GAMEPAD_ADDED && pad_count < (int)SDL_arraysize(pads))
				pads[pad_count++] = SDL_OpenGamepad(event.gdevice.which);
			else if (event.type == SDL_EVENT_GAMEPAD_REMOVED)
				for (int i = 0; i < pad_count; i++)
					if (pads[i] && SDL_GetGamepadID(pads[i]) == event.gdevice.which)
					{
						SDL_CloseGamepad(pads[i]);
						pads[i] = NULL;
					}
		}
		if (!running)
			break;

		SDL_WaitSemaphore(shared.ready);            /* the frame the game just ran */
		SDL_UpdateTexture(texture, NULL, shared.pixels + config.overscan * NES_WIDTH, NES_WIDTH * 4);
		if (hashes_file)
		{
			fprintf(hashes_file, "%ld", frame);
			for (int i = 0; i < MACHINE_HASHES; i++)
				fprintf(hashes_file, " %016llx", (unsigned long long)shared.hashes[i]);
			fputc('\n', hashes_file);
		}
		const int made = resample(&resampler, shared.samples, shared.sample_count, sound);
		frame++;
		for (int k = 0; k < screenshots; k++)
			if (frame == screenshot_frames[k])
			{
				SDL_Surface *picture = SDL_CreateSurfaceFrom(NES_WIDTH, NES_HEIGHT, SDL_PIXELFORMAT_XRGB8888,
					shared.pixels, NES_WIDTH * 4);
				if (!picture || !SDL_SaveBMP(picture, screenshot_paths[k]))
					SDL_Log("cannot save %s: %s", screenshot_paths[k], SDL_GetError());
				SDL_DestroySurface(picture);
			}
		if (frame == frame_limit)
			running = false;
		if (audio)
			SDL_PutAudioStreamData(audio, sound, made * (int)sizeof(int16_t));

		/* the next frame: its pads, then it runs while this one shows */
		if (presses)
			script_buttons(presses, press_count, frame, shared.buttons);
		else
			shared.buttons[0] = read_pads(&config, pads, pad_count);
		SDL_SignalSemaphore(shared.go);

		SDL_SetRenderDrawColor(renderer, 0, 0, 0, 255);
		SDL_RenderClear(renderer);
		const SDL_FRect place = picture_place(renderer, &config);
		SDL_RenderTexture(renderer, texture, NULL, &place);
		SDL_RenderPresent(renderer);

		/* the pace: the sound's queue, or the clock */
		if (fast)
			;
		else if (audio)
		{
			const int limit = (int)(samples_per_frame * config.latency_frames) * (int)sizeof(int16_t);
			while (SDL_GetAudioStreamQueued(audio) > limit)
				SDL_DelayNS(500000);
		}
		else
		{
			next += FRAME_NS;
			const Uint64 now = SDL_GetTicksNS();
			if (next > now)
				SDL_DelayPrecise(next - now);
			else
				next = now;
		}
		if (!checking && SDL_GetTicks() - saved > 5000)
		{
			save_battery(save_path, &battery_last);
			saved = SDL_GetTicks();
		}
	}

	/* the game's thread waits at its frame's end: let it jump out */
	SDL_SetAtomicInt(&shared.quit, 1);
	SDL_SignalSemaphore(shared.go);
	SDL_WaitThread(thread, NULL);
	if (!checking)
		save_battery(save_path, &battery_last);
	if (checking)
		fprintf(stderr, "%ld frames; instructions run on the core: %llu\n", frame,
			(unsigned long long)nes_core_instructions);
	SDL_free(battery_last);
	SDL_free(presses);
	if (hashes_file)
		fclose(hashes_file);
	for (int i = 0; i < pad_count; i++)
		if (pads[i])
			SDL_CloseGamepad(pads[i]);
	SDL_DestroyAudioStream(audio);
	SDL_DestroyTexture(texture);
	SDL_DestroyRenderer(renderer);
	SDL_DestroyWindow(window);
	SDL_Quit();
	return 0;
}
