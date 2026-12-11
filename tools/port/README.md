# NES port toolkit

A game's readable C (from `tools/core/nes/decompile_6502.py`) as a native program. The game logic is the
decompiled C, compiled for the PC; the frontend uses SDL3 for the window, sound, keyboard and gamepads. SDL3's
gamepad API uses XInput for Xbox controllers on Windows.

The same frontend serves every NES game. A game adds two small files.

## How it fits together

| Part | File | What it does |
|---|---|---|
| Game logic | the game's generated C (`build/<game>/c`) | the decompiled game, not in git |
| Board | `tools/core/nes/reference/ares/` + `nes_machine.c` (ares's Famicom core in C, ISC) | CPU bus, PPU (picture), APU (sound), the cartridge's board (mapper) |
| Runtime | `tools/core/nes/runtime/nes_readable.c` (`nes_runtime.h`) | what the C calls: the lazy model's timing, the registers, interrupts at block starts |
| Frontend | `tools/port/src/port_main.c`, `port_config.c`, `port_sha1.c` | SDL3 window, sound, input, config file, battery saves, the ROM's check |
| Game layer | `games/<game>/port/game.c`, `CMakeLists.txt` | the title, file names, and which ROM is the right one (its SHA-1) |

The board and the runtime are the ones `nesref` runs the C on (`nesref_readable`, `check_c.py --readable`). The
frame-by-frame check therefore covers the code the port ships, and the port itself can write the reference's
hashes (`--hashes`).

The game runs on its own thread, because its reset function never returns. At the end of each frame (the PPU
entering line 241) it hands over the picture and the sound, then waits for the main thread to let the next frame
run.

## Porting a new game

1. Generate its C:
   `tools/nes2c ROM build/<game>` (the C is in `build/<game>/c`).
2. Copy `tools/port/template/` to `games/<game>/port/`, and set `game.c`'s title, file names and the ROM's SHA-1
   (of the dump without an iNES header).
3. Build:
   `cmake -S games/<game>/port -B build/<game>/port -G Ninja -DCMAKE_BUILD_TYPE=Release -DGAME_C_DIR=build/<game>/c && cmake --build build/<game>/port`.
4. Check it against the reference:
   `SDL_VIDEO_DRIVER=dummy SDL_AUDIO_DRIVER=dummy build/<game>/port/<game> ROM --input INPUT --hashes out.txt --blank 100 1FF --fast --frames N`.
   Then compare `out.txt` with
   `nesref ROM N --input INPUT --leaders build/<game>/c/leaders.txt --lazy --blank 100 1FF --hashes ref.txt`.
   They must be equal. (`--blank 100 1FF`: the stack page, which the C keeps in its variables.)

Super Mario Bros.'s port: all 9000 frames of a recorded play-through equal, no instruction run on the core.

## Changing the game: overrides

A game layer may replace any function of the C by name, and still call the C's own:

    nes_port(<target> C_DIR ... GAME game.c SOURCES my_layer.c OVERRIDE PlayerGfxHandler GetPlayerColors)

For each name, `port.cmake` copies the C file that defines it into the build folder with the definition renamed
`<name>_original`; the generated C itself is never changed. Every caller in the C then calls the game layer's
`<name>`, which may call `PORT_ORIGINAL(<name>)()`. `port_originals.h` (generated, on the include path) declares
the originals with the C's own prototypes:

    #include "port.h"
    #include "port_originals.h"

    void PlayerGfxHandler(void)
    {
        PORT_ORIGINAL(PlayerGfxHandler)();      /* the game's own, then something of the layer's */
        ...
    }

The layer sees the C's names (`game.h`: work RAM, ROM tables, registers). An override changes the game, so the
port no longer equals the reference; the plain port of the same C (no OVERRIDE) still does. A `PortGame` may also
name other ROMs the layer needs (`extra_roms`, each read from the config and checked by its SHA-1), a `prepare`
hook that runs before the game's ROM goes on the board (the board is free then: a layer may run another game on
it), a `loaded` hook after (the cartridge in place, before the reset), and `settings` of its own (key, comment and
the layer's buffer, which holds the default: read from the config's `[Game]` section, and added to an existing
config that lacks one).

`NO_TIMING` builds the C without its branches' and page crossings' cycles (`NES_NO_TIMING`): it plays, not to the
cycle.

## Running

`<game> [ROM]`. Without an argument, the ROM comes from the config file, else from the default file name next to the
program. The player supplies their own ROM; nothing copyrighted is shipped. A dump with or without an iNES header
is taken; its SHA-1 without the header must be the game's.

The first run writes `<game>.ini` next to the program, with these sections:

| Section | Settings |
|---|---|
| `[General]` | `rom` (and the game layer's other ROMs) |
| `[Game]` | the game layer's own settings, if it has any |
| `[Graphics]` | `scale`, `fullscreen`, `vsync`, `aspect` (8:7 or square), `filter` (nearest or linear), `overscan` (lines hidden at the top and the bottom, 8 by default) |
| `[Sound]` | `enabled`, `frequency`, `latency_frames`, `volume` |
| `[Keyboard]` | one SDL key name per NES button, plus Quit and Fullscreen |
| `[Gamepad]` | `enabled`, `layout`, `deadzone` |

The gamepad `layout` setting is either `positional`, where NES B is the bottom face button and A the right one (as
a NES pad held in the hands), or `labels`, where A and B are the buttons labelled so. The left stick also works as
the D-pad. Boards with battery RAM have it saved to `<game>.sav`.

Default keys:

| NES | Key |
|---|---|
| D-pad | arrows |
| A | X |
| B | Z |
| Start | Enter |
| Select | Right Shift |

F11 or Alt+Enter toggles fullscreen; Esc quits.

The pace is NTSC's, 60.0988 frames a second. It follows the sound queue, or a timer when sound is off. The sound is
the APU's sample of each CPU cycle, averaged down to the output rate, without its constant part.

### Check options

| Option | What it does |
|---|---|
| `--frames N` | quit after N frames |
| `--screenshot FRAME file.bmp` | save the picture (256x240) after FRAME frames; may be given several times |
| `--input script.txt` | replay the pads (nesref's format: `FRAME BUTTONS [BUTTONS2]`, letters `U D L R A B s S`) |
| `--hashes file.txt [--blank LOW HIGH]...` | write nesref's per-frame hashes (work RAM, cartridge RAM, nametables, palette, OAM, CHR-RAM, picture, sound) |
| `--fast` | no pacing, no sound, no vsync |
| `--leaders file` | the C's `leaders.txt`, for code the C still runs on the core (none, once the C is complete) |

A check never loads or saves the battery file, and says at the end how many instructions ran on the core.

## Platforms

Linux for now (CMake, Ninja, SDL3 3.4). The CMake already copies `SDL3.dll` beside the program on Windows. A
Windows build (MinGW) is planned but not set up.
