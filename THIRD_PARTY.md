# Third-party code

| Folder | Origin | Licence |
|---|---|---|
| `tools/core/` (the decompiler: `decompiler/`, `v60/`, `decompile.py`, `disassemble.py`, `recompile.py`) | [cheviman/arcade-decomp](https://github.com/cheviman/arcade-decomp), commit `3a214410495eca3d2062ce715e12be05742f812d`, with this project's changes | BSD-3-Clause (`LICENSE`) |
| `tools/core/nes/reference/ares/` | [ares](https://github.com/ares-emulator/ares) at `99a40a4` | ISC (`tools/core/nes/reference/ares/LICENSE`) |

[SDL3](https://github.com/libsdl-org/SDL) (zlib licence) is the window, sound and input of the generated projects and
of the port toolkit (`tools/port/`); it is linked from the system's installation, not copied.

## The NES reference

ares's 6502 core (`ares/component/processor/mos6502/`), its Famicom's CPU side, PPU, APU and gamepad (`ares/fc/cpu/`,
`ppu/`, `apu/`, `controller/gamepad/`), every cartridge board of `ares/fc/cartridge/board/` but the Vs. System's and
the FDS's, with the sound chips they use (`ares/component/audio/ym2413/`, `ym2149/`), and mia's choice of a board
from the iNES header (`mia/medium/famicom.cpp`), ported to C in `tools/core/nes/reference/ares/` for the reference
tool `nesref` and the board the generated projects run on. Each file keeps ares's copyright and permission notice.
What differs from ares (no threads: the board runs a cycle after each CPU access; UxROM's bus conflict; the dumps
known by SHA-1; each board's own differences) is listed in `m6502.h`, `nes.h`, `board.h` and each board file. Hooks
for this project are marked `NES_TO_C`.

ares's cartridge database `mia/Database/Famicom.bml` (NesCartDB's facts, under ares's licence) is converted into
`tools/core/nes/reference/famicom_db.tsv` and `tools/core/nes/reference/ares/famicom_db.inc` (each game's SHA-256,
name, board, chip and memories).
