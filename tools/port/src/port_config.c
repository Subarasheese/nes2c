/**
 *    Name:        port_config.c
 *    Description: the port's .ini file: [General] rom (and the game layer's other ROMs), [Game] (the game layer's
 *                 own settings), [Graphics], [Sound],
 *                 [Keyboard] (SDL scancode names), [Gamepad]; written with the defaults the first time the port runs
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <SDL3/SDL.h>

#include "port.h"

static const char *const BUTTON_NAMES[PORT_BUTTONS] = {
	"Up", "Down", "Left", "Right", "A", "B", "Select", "Start"
};

void port_config_defaults(PortConfig *config)
{
	memset(config, 0, sizeof(*config));
	config->scale = 3;
	config->vsync = true;
	config->aspect_8_7 = true;
	config->overscan = 8;
	config->sound = true;
	config->frequency = 48000;
	config->latency_frames = 3;
	config->volume = 100;
	static const SDL_Scancode keys[PORT_BUTTONS] = {
		SDL_SCANCODE_UP, SDL_SCANCODE_DOWN, SDL_SCANCODE_LEFT, SDL_SCANCODE_RIGHT, SDL_SCANCODE_X, SDL_SCANCODE_Z,
		SDL_SCANCODE_RSHIFT, SDL_SCANCODE_RETURN
	};
	for (int button = 0; button < PORT_BUTTONS; button++)
		config->keys[button] = keys[button];
	config->gamepad = true;
	config->positional = true;
	config->deadzone = 12000;
	config->quit_key = SDL_SCANCODE_ESCAPE;
	config->fullscreen_key = SDL_SCANCODE_F11;
}

static char *trim(char *text)
{
	while (*text == ' ' || *text == '\t')
		text++;
	char *end = text + strlen(text);
	while (end > text && (end[-1] == ' ' || end[-1] == '\t' || end[-1] == '\r' || end[-1] == '\n'))
		*--end = 0;
	return text;
}

static bool truth(const char *value)
{
	return !strcmp(value, "1") || !SDL_strcasecmp(value, "true") || !SDL_strcasecmp(value, "yes")
		|| !SDL_strcasecmp(value, "on");
}

static int key(const char *value, int otherwise)
{
	const SDL_Scancode found = SDL_GetScancodeFromName(value);
	if (found == SDL_SCANCODE_UNKNOWN)
	{
		SDL_Log("config: unknown key '%s'", value);
		return otherwise;
	}
	return found;
}

bool port_config_load(PortConfig *config, const char *path)
{
	FILE *file = fopen(path, "r");
	if (!file)
		return false;
	char line[1200], section[64] = "";
	bool found[PORT_SETTINGS] = { false };
	while (fgets(line, sizeof(line), file))
	{
		char *text = trim(line);
		if (!*text || *text == '#' || *text == ';')
			continue;
		if (*text == '[')
		{
			char *end = strchr(text, ']');
			if (end)
				*end = 0;
			SDL_strlcpy(section, text + 1, sizeof(section));
			continue;
		}
		char *equals = strchr(text, '=');
		if (!equals)
			continue;
		*equals = 0;
		const char *name = trim(text), *value = trim(equals + 1);
		if (!SDL_strcasecmp(section, "General"))
		{
			if (!SDL_strcasecmp(name, "rom"))
				SDL_strlcpy(config->rom, value, sizeof(config->rom));
			for (int k = 0; k < PORT_EXTRA_ROMS; k++)
				if (port_game.extra_roms[k].key && !SDL_strcasecmp(name, port_game.extra_roms[k].key))
					SDL_strlcpy(config->extra[k], value, sizeof(config->extra[k]));
		}
		else if (!SDL_strcasecmp(section, "Game"))
		{
			for (int k = 0; k < PORT_SETTINGS; k++)
			{
				const PortSetting *setting = &port_game.settings[k];
				if (setting->key && !SDL_strcasecmp(name, setting->key))
				{
					SDL_strlcpy(setting->value, value, setting->size);
					found[k] = true;
				}
			}
		}
		else if (!SDL_strcasecmp(section, "Graphics"))
		{
			if (!SDL_strcasecmp(name, "scale"))
				config->scale = SDL_clamp(atoi(value), 1, 16);
			else if (!SDL_strcasecmp(name, "fullscreen"))
				config->fullscreen = truth(value);
			else if (!SDL_strcasecmp(name, "vsync"))
				config->vsync = truth(value);
			else if (!SDL_strcasecmp(name, "aspect"))
				config->aspect_8_7 = !SDL_strcasecmp(value, "8:7");
			else if (!SDL_strcasecmp(name, "filter"))
				config->linear = !SDL_strcasecmp(value, "linear");
			else if (!SDL_strcasecmp(name, "overscan"))
				config->overscan = SDL_clamp(atoi(value), 0, 16);
		}
		else if (!SDL_strcasecmp(section, "Sound"))
		{
			if (!SDL_strcasecmp(name, "enabled"))
				config->sound = truth(value);
			else if (!SDL_strcasecmp(name, "frequency"))
				config->frequency = SDL_clamp(atoi(value), 22050, 96000);
			else if (!SDL_strcasecmp(name, "latency_frames"))
				config->latency_frames = SDL_clamp(atoi(value), 1, 10);
			else if (!SDL_strcasecmp(name, "volume"))
				config->volume = SDL_clamp(atoi(value), 0, 400);
		}
		else if (!SDL_strcasecmp(section, "Keyboard"))
		{
			for (int button = 0; button < PORT_BUTTONS; button++)
				if (!SDL_strcasecmp(name, BUTTON_NAMES[button]))
					config->keys[button] = key(value, config->keys[button]);
			if (!SDL_strcasecmp(name, "Quit"))
				config->quit_key = key(value, config->quit_key);
			if (!SDL_strcasecmp(name, "Fullscreen"))
				config->fullscreen_key = key(value, config->fullscreen_key);
		}
		else if (!SDL_strcasecmp(section, "Gamepad"))
		{
			if (!SDL_strcasecmp(name, "enabled"))
				config->gamepad = truth(value);
			else if (!SDL_strcasecmp(name, "layout"))
				config->positional = SDL_strcasecmp(value, "labels") != 0;
			else if (!SDL_strcasecmp(name, "deadzone"))
				config->deadzone = SDL_clamp(atoi(value), 0, 32767);
		}
	}
	fclose(file);
	for (int k = 0; k < PORT_SETTINGS; k++)
		if (port_game.settings[k].key && !found[k])
			config->incomplete = true;
	return true;
}

bool port_config_save(const PortConfig *config, const char *path)
{
	FILE *file = fopen(path, "w");
	if (!file)
		return false;
	fprintf(file, "# %s: the port's settings (written with the defaults the first time it runs)\n\n", port_game.title);
	fprintf(file, "[General]\n# the game's ROM (your own dump): a path, else %s next to the program\nrom = %s\n",
		port_game.rom_name, config->rom);
	for (int k = 0; k < PORT_EXTRA_ROMS; k++)
		if (port_game.extra_roms[k].key)
			fprintf(file, "# %s (your own dump): a path, else %s next to the program\n%s = %s\n",
				port_game.extra_roms[k].title, port_game.extra_roms[k].rom_name, port_game.extra_roms[k].key,
				config->extra[k]);
	if (port_game.settings[0].key)
	{
		fprintf(file, "\n[Game]\n");
		for (int k = 0; k < PORT_SETTINGS && port_game.settings[k].key; k++)
		{
			if (port_game.settings[k].comment)
				fprintf(file, "# %s\n", port_game.settings[k].comment);
			fprintf(file, "%s = %s\n", port_game.settings[k].key, port_game.settings[k].value);
		}
	}
	fprintf(file, "\n[Graphics]\nscale = %d\nfullscreen = %d\nvsync = %d\n# 8:7 (the NES's pixels as a TV shows "
		"them) or square\naspect = %s\n# nearest or linear\nfilter = %s\n# lines hidden at the top and at the bottom "
		"(0 to 16; a TV hides about 8)\noverscan = %d\n\n", config->scale, config->fullscreen, config->vsync,
		config->aspect_8_7 ? "8:7" : "square", config->linear ? "linear" : "nearest", config->overscan);
	fprintf(file, "[Sound]\nenabled = %d\nfrequency = %d\nlatency_frames = %d\n# percent\nvolume = %d\n\n",
		config->sound, config->frequency, config->latency_frames, config->volume);
	fprintf(file, "[Keyboard]\n# SDL key names\n");
	for (int button = 0; button < PORT_BUTTONS; button++)
		fprintf(file, "%s = %s\n", BUTTON_NAMES[button], SDL_GetScancodeName((SDL_Scancode)config->keys[button]));
	fprintf(file, "Quit = %s\nFullscreen = %s\n\n", SDL_GetScancodeName((SDL_Scancode)config->quit_key),
		SDL_GetScancodeName((SDL_Scancode)config->fullscreen_key));
	fprintf(file, "[Gamepad]\nenabled = %d\n# positional (NES B on the bottom button, A on the right one, as on a "
		"NES pad held in the hands) or labels (A on the button labelled A, B on B)\nlayout = %s\ndeadzone = %d\n",
		config->gamepad, config->positional ? "positional" : "labels", config->deadzone);
	fclose(file);
	return true;
}
