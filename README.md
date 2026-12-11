# nes2c

From an NES ROM to a C project that builds a program running the game as readable C.

```
tools/nes2c ROM OUT [--check]
```

`OUT/c/` holds the game's C, split into `graphics/`, `audio/`, `input/`, `system/` and `game/`; `OUT/platform/`
what it runs on (the console's board, the runtime, a headless host and an SDL3 window); `OUT/README.txt` how to
build it. Code the decompiler cannot turn into C runs on the reference's 6502 core, counted, so that the program
still runs the whole game.

With `--check` it also checks the C against the reference, frame by frame (work RAM, video memory, palette, sprites,
picture and sound), runs a test of each function from saved states, builds the project, and writes
`OUT/check/report.txt`. The input for the check is made by `autoplay.py` unless `--input` gives one.

`tools/core/nes/nes2c.py --help` lists the options.

## Porting a game

`tools/port/` turns a game's generated C into a native program: an SDL3 window with sound, keyboard and gamepads,
a config file and battery saves, and a game layer that may replace any of the C's functions by name. Start from
`tools/port/template/`; `tools/port/README.md` says how.

## Requirements

- Python 3.11 or later
- CMake 3.20 or later and a C compiler
- SDL3: the window build of nes2c's projects (optional: without it, only the headless program) and the port toolkit
- Ninja, for the port toolkit's build as its README gives it

## ROMs

No ROM is part of this repository. Use your own dumps.

## Licence

BSD-3-Clause (`LICENSE`). The NES reference in `tools/core/nes/reference/ares/` is ported from ares under the ISC
licence; see `THIRD_PARTY.md`.
