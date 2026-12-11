"""
Name:        nes2c.py
Description: nes2c: from any NES ROM to a C project that builds a program running the game as readable C

Usage: python3 -u tools/core/nes/nes2c.py ROM OUT [--names FILE] [--symbols FILE] [--tables FILE] [--check]
       [--input FILE] [--frames 9000] [--recorded FILE] [--diff-frames LIST] [--trials 4] [--seed 1]
       (or tools/nes2c ROM OUT ...)

What it writes in OUT:
  c/          the game's readable C (decompile_6502.py --checks, run through diff_functions.py decompile, which also
              writes tests/test_calls.c, the per-function test's calls): game.h, vectors.c, timing.c,
              DOMAIN/bank_XX.c, leaders.txt
  platform/   what the C runs on, copied from tools/core/nes/: the reference's board (reference/ares/, ares's
              Famicom core in C, ISC licence; nes_machine.c), the runtime (runtime/), the headless host
              (reference/nesref.c) and the window (nes2c_sdl.c)
  CMakeLists.txt, README.txt (what was made and how to build it), logs/
With --names and --symbols (lines 'PLACE NAME', symbols.txt's var lines) the functions and memory take those
names; without them every name comes from the decompiler's rules.

With --check it also runs the checks, which need nothing of the game:
  - an input: --input, or autoplay.py's (check/autoplay.txt), with the code it reaches (and, with --recorded, the
    code a recorded input reaches, compared);
  - the frame check (check_c.py --readable): every frame of that input, the C against the lazy reference;
  - the per-function test (diff_functions.py test) from the states at --diff-frames;
  - the project's own build (cmake in OUT/build);
and writes check/report.txt.
"""
import argparse
import json
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

NES = Path(__file__).resolve().parent
REFERENCE = NES / "reference"
RUNTIME = NES / "runtime"
ROOT = NES.parents[2]
PYTHON = sys.executable or "python3"

STARTED = time.monotonic()
LOG = None


def log(text):
    seconds = int(time.monotonic() - STARTED)
    line = f"[{seconds // 60:3}:{seconds % 60:02}] {text}"
    print(line, flush=True)
    if LOG:
        with open(LOG, "a", encoding="utf-8") as handle:
            handle.write(line + "\n")


def run_logged(command, path, cwd=ROOT):
    """Runs 'command' with its output in 'path': (return code, the output)."""
    with open(path, "w", encoding="utf-8") as handle:
        done = subprocess.run([str(part) for part in command], stdout=handle, stderr=subprocess.STDOUT, cwd=cwd)
    return done.returncode, Path(path).read_text(encoding="utf-8", errors="replace")


# ---- the C ----

def decompile(rom, out, names, symbols, tables, logs):
    """The readable C in OUT/c and the test's calls in OUT/tests: {'written', 'not', 'refused', 'core_calls',
    'gotos', 'tests'} as the decompiler said."""
    c_dir, tests = out / "c", out / "tests" / "test_calls.c"
    extra = [item for flag, value in (("--names", names), ("--symbols", symbols), ("--tables", tables)) if value
             for item in (flag, Path(value).resolve())]
    log("readable C: started (decompile_6502.py, through diff_functions.py decompile)")
    code, said = run_logged([PYTHON, "-u", NES / "diff_functions.py", "decompile", Path(rom).resolve(), "--out",
                             c_dir.resolve(), "--tests", tests.resolve(), "--checks", *extra], logs / "decompile.log")
    if code:
        log(f"readable C with the test's calls failed (logs/decompile.log): {said.strip().splitlines()[-1:] }; "
            "decompile_6502.py alone")
        tests = None
        code, said = run_logged([PYTHON, "-u", NES / "decompile_6502.py", Path(rom).resolve(), "--out",
                                 c_dir.resolve(), "--checks", *extra], logs / "decompile.log")
        if code:
            raise SystemExit(f"decompile_6502.py failed: see {logs / 'decompile.log'}")
    found = {"tests": str(tests) if tests else None}
    match = re.search(r"functions:\s+(\d+) written in .*?, (\d+) not, (\d+) the stack pass refuses .*?(\d+) calls",
                      said)
    if match:
        found.update(written=int(match.group(1)), refused_emit=int(match.group(2)),
                     refused_stack=int(match.group(3)), core_calls=int(match.group(4)))
    match = re.search(r"(\d+) functions do not build", said)
    found["not_built"] = int(match.group(1)) if match else 0
    match = re.search(r"gotos:\s+(\d+)", said)
    found["gotos"] = int(match.group(1)) if match else None
    match = re.search(r"per-function test: (\d+) functions .*?\((\d+) the test calls leave out\)", said)
    if match:
        found.update(tested=int(match.group(1)), left_out=int(match.group(2)))
    log(f"readable C: {found}")
    return found


def copy_platform(out):
    """The board, the runtime and the hosts, copied into OUT/platform."""
    platform = out / "platform"
    board = platform / "board"
    if platform.exists():
        shutil.rmtree(platform)
    board.mkdir(parents=True)
    for path in sorted((REFERENCE / "ares").iterdir()):
        if path.is_file() and (path.suffix in (".c", ".h", ".inc") or path.name == "LICENSE"):
            shutil.copy2(path, board / path.name)
    for path in (REFERENCE / "nes_machine.c", REFERENCE / "nes_machine.h", REFERENCE / "nesref.c",
                 RUNTIME / "nes_runtime.h", RUNTIME / "nes_readable.c", NES / "nes2c_sdl.c"):
        shutil.copy2(path, platform / path.name)


CMAKE = """# Generated by tools/core/nes/nes2c.py: the game's readable C on the NES reference's board.
#
#     cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
#     cmake --build build
#
# game (with SDL3, when CMake finds it): the game in a window, with its sound and the keyboard or a gamepad;
# game_headless (always): the game with no window, nesref's options (an input file, per-frame hashes, pictures).
# -DNES_NO_TIMING=ON: the C without the branches' and page crossings' cycles (plays, not to the cycle).
cmake_minimum_required(VERSION 3.20)
project(nes2c_game C)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
	set(CMAKE_BUILD_TYPE Release)
endif()
option(NES_NO_TIMING "the C without the branches' and page crossings' cycles" OFF)

# the board: ares's Famicom core in C (platform/board, ISC licence) and its timings
file(GLOB BOARD_SOURCES ${CMAKE_CURRENT_LIST_DIR}/platform/board/*.c)
add_library(nes_board STATIC ${BOARD_SOURCES} ${CMAKE_CURRENT_LIST_DIR}/platform/nes_machine.c)
target_include_directories(nes_board PUBLIC ${CMAKE_CURRENT_LIST_DIR}/platform ${CMAKE_CURRENT_LIST_DIR}/platform/board)
if(NOT MSVC)
	target_link_libraries(nes_board PUBLIC m)
endif()

# the game's C and its runtime
file(GLOB_RECURSE GAME_SOURCES ${CMAKE_CURRENT_LIST_DIR}/c/*.c)
add_library(game_c STATIC ${GAME_SOURCES} ${CMAKE_CURRENT_LIST_DIR}/platform/nes_readable.c)
target_include_directories(game_c PUBLIC ${CMAKE_CURRENT_LIST_DIR}/c ${CMAKE_CURRENT_LIST_DIR}/platform)
target_link_libraries(game_c PUBLIC nes_board)
if(NES_NO_TIMING)
	target_compile_definitions(game_c PUBLIC NES_NO_TIMING)
endif()
if(NOT MSVC)
	set_source_files_properties(${GAME_SOURCES} PROPERTIES COMPILE_OPTIONS "-w")
endif()

# headless: the reference's host (nesref) running the C
add_executable(game_headless ${CMAKE_CURRENT_LIST_DIR}/platform/nesref.c)
target_compile_definitions(game_headless PRIVATE NES_READABLE)
target_link_libraries(game_headless PRIVATE game_c)

# the window, the sound and the pads
find_package(SDL3 CONFIG QUIET)
if(SDL3_FOUND)
	add_executable(game ${CMAKE_CURRENT_LIST_DIR}/platform/nes2c_sdl.c)
	target_link_libraries(game PRIVATE game_c SDL3::SDL3)
else()
	message(STATUS "SDL3 not found: game_headless only")
endif()
"""


def readme(rom, out, found, names, symbols, check):
    board = "?"
    try:
        sys.path.insert(0, str(NES.parent))
        from m6502 import cartridge
        cart = cartridge.load(Path(rom).read_bytes())
        board = f"mapper {getattr(cart, 'mapper', '?')}, {len(cart.prg) // 1024} KB PRG"
    except Exception as problem:                                    # noqa: BLE001 (the README says it)
        board = f"not read ({type(problem).__name__})"
    written = found.get("written", "?")
    lines = [
        "This folder was generated by nes2c (tools/core/nes/nes2c.py of NES_TO_C) from an NES ROM. It holds",
        "the game's code as readable C and what it needs to build into a program. The ROM is not in it: the program",
        "reads it when it starts (its graphics and tables are the cartridge's).",
        "",
        f"ROM: {Path(rom).name}, {board}.",
        f"Names: functions {'from ' + Path(names).name if names else 'from the decompiler rules'}, memory "
        f"{'from ' + Path(symbols).name if symbols else 'from the decompiler rules'}.",
        "",
        "What is here",
        "  c/          the game's C: game.h (work RAM as variables, the hardware registers by name, the",
        "              prototypes), vectors.c (reset, NMI, IRQ), timing.c (each block's cycles), and one file per",
        "              domain and bank (graphics/, audio/, input/, system/, game/), with leaders.txt (where the",
        "              blocks start: what the reference keeps the same timing with)",
        f"              {written} functions written; {found.get('refused_emit', '?')} the writer refused and "
        f"{found.get('refused_stack', '?')} the stack pass refused (these run on the board's 6502 core:",
        f"              {found.get('core_calls', '?')} core_call()s in the C); gotos: {found.get('gotos', '?')}",
        "  platform/   the NES the C runs on: board/ (ares's Famicom core ported to C, ISC licence, see",
        "              board/LICENSE), nes_machine.c (its timing), nes_runtime.h and nes_readable.c (the C's runtime),",
        "              nesref.c (the headless host) and nes2c_sdl.c (the window)",
        "  tests/      test_calls.c: the per-function test's calls (diff_functions.py), not part of the program",
        "  logs/       what each step said",
        "",
        "Build",
        "  cmake -S . -B build -DCMAKE_BUILD_TYPE=Release",
        "  cmake --build build",
        "",
        "  build/game ROM            the game in a window (built when CMake finds SDL3): arrows, X = A, Z = B,",
        "                            Enter = Start, Right Shift or Space = Select, Escape quits; or a gamepad",
        "  build/game_headless ROM FRAMES [--input FILE] [--hashes FILE] [--picture 100,200 PREFIX]",
        "                            the game with no window: an input file ('FRAME BUTTONS' lines, U D L R A B s S),",
        "                            per-frame hashes, pictures (.ppm)",
        "  -DNES_NO_TIMING=ON        the C keeps only each block's own cycles: it plays, not to the cycle",
        "",
        "The C must not be committed or shared with the ROM's data: it is made from the game.",
    ]
    if check:
        lines += ["", "Checks: check/report.txt (made with nes2c --check)."]
    (out / "README.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")


# ---- the checks ----

FOLDERS = ("graphics", "audio", "input", "system", "game")


def tree(c_dir):
    """The source tree as the decompiler organised it (domains.py): {'ok', 'functions': {folder: count},
    'files': {folder: count}, 'problems': [...]}. Every function must be in one of the five folders' per-bank files,
    and nothing else may be there but game.h, vectors.c and timing.c."""
    c_dir = Path(c_dir)
    problems, functions, files = [], {folder: 0 for folder in FOLDERS}, {folder: 0 for folder in FOLDERS}
    for name in ("game.h", "vectors.c", "timing.c"):
        if not (c_dir / name).exists():
            problems.append(f"no {name}")
    for path in sorted(c_dir.rglob("*.c")):
        parts = path.relative_to(c_dir).parts
        if len(parts) == 1:
            if parts[0] not in ("vectors.c", "timing.c"):
                problems.append(f"{parts[0]} outside the folders")
        elif len(parts) != 2 or parts[0] not in FOLDERS or not re.fullmatch(r"bank_[0-9A-F]{2}\.c", parts[1]):
            problems.append(f"{'/'.join(parts)} is not a folder's per-bank file")
        else:
            files[parts[0]] += 1
    header = (c_dir / "game.h").read_text(encoding="ascii", errors="replace") if (c_dir / "game.h").exists() else ""
    folder = None
    for line in header.splitlines():
        match = re.fullmatch(r"/\* (\w+)/bank_[0-9A-F]{2}\.c \*/", line.strip())
        if match:
            folder = match.group(1)
            if folder not in FOLDERS:
                problems.append(f"functions in {folder}/")
            continue
        if folder in functions and line.endswith(");") and "(" in line:
            functions[folder] += 1
        elif not line.strip():
            folder = None
    return {"ok": not problems and sum(functions.values()) > 0, "functions": functions, "files": files,
            "problems": problems}

def build_tools(out):
    """nesref, built with CMake in OUT/check/cmake: its path."""
    cmake = out / "cmake"
    subprocess.run(["cmake", "-S", str(NES), "-B", str(cmake), "-G", "Ninja", "-DCMAKE_BUILD_TYPE=Release"],
                   check=True, stdout=subprocess.DEVNULL)
    subprocess.run(["cmake", "--build", str(cmake), "--target", "nesref"], check=True, stdout=subprocess.DEVNULL)
    return out / "bin" / "nesref"


def check(rom, out, found, arguments):
    sys.path.insert(0, str(NES))
    import autoplay
    import diff_functions
    checks = out / "check"
    checks.mkdir(parents=True, exist_ok=True)
    report = {"rom": Path(rom).name, "frames": arguments.frames, "decompile": found, "tree": tree(out / "c")}
    log(f"check: source tree: {report['tree']}")
    log("check: building nesref")
    nesref = build_tools(checks)
    # the input
    if arguments.input:
        input_path = Path(arguments.input)
        report["input"] = f"given ({input_path.name})"
    else:
        input_path = checks / "autoplay.txt"
        log("check: autoplay")
        recorder, seen, playing_at = autoplay.autoplay(rom, arguments.frames, arguments.seed, log=lambda text: log(
            "  autoplay: " + text))
        recorder.write(input_path, f"made by tools/core/nes/autoplay.py (seed {arguments.seed}, {arguments.frames} "
                                   f"frames, play from frame {playing_at}): no knowledge of the game")
        report["input"] = f"autoplay (play from frame {playing_at})"
    leaders = out / "c" / "leaders.txt"
    places, lines = autoplay.compare(rom, arguments.frames, input_path, arguments.recorded, checks, nesref=nesref,
                                     leaders=leaders if leaders.exists() else None)
    for line in lines:
        log("check: coverage: " + line)
    known = {int(line.split()[0], 16) for line in leaders.read_text(encoding="ascii").splitlines() if line.strip()} \
        if leaders.exists() else set()
    report["coverage"] = {name: {"places": len(value), "of_found": len(value & known)} for name, value in places.items()}
    report["instructions_found"] = len(known)
    report["coverage_lines"] = lines
    # the frame check
    log("check: frame check")
    code, said = run_logged([PYTHON, "-u", NES / "check_c.py", Path(rom).resolve(), "--c", (out / "c").resolve(),
                             "--readable", "--input", input_path.resolve(), "--frames", str(arguments.frames),
                             "--out", (checks / "frames").resolve()], out / "logs" / "check_c.log")
    frames = {"exit": code}
    match = re.search(r"(\d+) frames of C against the lazy reference, frames that differ: (.*)", said)
    if match:
        frames["frames_run"] = int(match.group(1))
        frames["differ"] = {part.split()[0]: int(part.split()[1]) for part in match.group(2).split(", ")}
    match = re.search(r"first frame that differs: (\S+)", said)
    frames["first_differing"] = None if not match or match.group(1) == "None" else int(match.group(1))
    match = re.search(r"instructions run on the core: (\d+)", said)
    frames["core_instructions"] = int(match.group(1)) if match else None
    stops = [line for line in said.splitlines() if line.startswith("nes_readable:")]
    frames["stops"] = stops[:3]
    if "frames_run" in frames:
        frames["equal"] = frames["first_differing"] is None and frames["frames_run"] >= arguments.frames
        frames["equal_frames"] = frames["first_differing"] if frames["first_differing"] is not None \
            else frames["frames_run"]
    else:
        frames["equal"] = False
        frames["error"] = said.strip().splitlines()[-3:]
    report["frame_check"] = frames
    log(f"check: frame check: {frames}")
    # the per-function test
    if found.get("tests"):
        log("check: per-function test")
        diff_frames = [int(frame) for frame in arguments.diff_frames.split(",") if int(frame) < arguments.frames]
        try:
            summary = diff_functions.run_test(rom, out / "c", found["tests"], input_path, None, diff_frames,
                                              arguments.trials, checks / "diff", log=lambda text: log("  diff: " + text))
            report["diff"] = {"tested": summary["tested"], "same": len(summary["same"]),
                              "same_where_compared": len(summary["partly"]), "differ": len(summary["differs"]),
                              "not_compared": dict(summary["other"]),
                              "differing": [f"{place:06X} {summary['names'].get(place, '')} "
                                            f"{summary['examples'][place][:120]}" for place in summary["differs"][:60]]}
        except subprocess.CalledProcessError as problem:
            report["diff"] = {"error": str(problem)}
            log(f"check: per-function test did not build or run: {problem}")
    else:
        report["diff"] = {"error": "no test calls (the decompiler's run through diff_functions.py failed)"}
    # the project's build
    log("check: the project's own build")
    build = out / "build"
    code, said = run_logged(["cmake", "-S", out.resolve(), "-B", build.resolve(), "-DCMAKE_BUILD_TYPE=Release"],
                            out / "logs" / "build.log")
    if code == 0:
        code, said = run_logged(["cmake", "--build", build.resolve(), "-j"], out / "logs" / "build_make.log")
    report["project_build"] = {"ok": code == 0, "sdl": (build / "game").exists(),
                               "headless": (build / "game_headless").exists()}
    log(f"check: project build: {report['project_build']}")
    write_report(checks, report)
    return report


def write_report(checks, report):
    (checks / "report.json").write_text(json.dumps(report, indent=1) + "\n", encoding="utf-8")
    found, frames, diff = report["decompile"], report["frame_check"], report.get("diff", {})
    lines = [f"nes2c --check: {report['rom']}", "",
             f"functions: {found.get('written', '?')} written, {found.get('refused_emit', '?')} refused by the "
             f"writer, {found.get('refused_stack', '?')} by the stack pass ({found.get('core_calls', '?')} core_calls "
             f"in the C), {found.get('not_built', 0)} not built, gotos {found.get('gotos', '?')}",
             f"source tree: {'ok' if report['tree']['ok'] else 'NOT as it should be'}, functions by folder "
             + ", ".join(f"{folder} {count}" for folder, count in report["tree"]["functions"].items())
             + f" (files: {sum(report['tree']['files'].values())})"
             + "".join(f"; {problem}" for problem in report["tree"]["problems"]),
             f"input: {report['input']}, {report['frames']} frames"]
    lines += ["coverage: " + line for line in report["coverage_lines"]]
    if frames.get("frames_run") is not None:
        lines.append(f"frame check: {frames['equal_frames']} of {report['frames']} frames equal"
                     + ("" if frames["equal"] else f", first differing frame {frames['first_differing']}")
                     + f"; differing frames by kind: {frames.get('differ')}")
    else:
        lines.append(f"frame check: did not run ({frames.get('error')})")
    lines.append(f"instructions run on the core: {frames.get('core_instructions')}")
    for stop in frames.get("stops", []):
        lines.append(f"  {stop}")
    if "tested" in diff:
        lines.append(f"per-function test: {diff['tested']} tested, {diff['same']} the same in every trial, "
                     f"{diff['same_where_compared']} the same where compared, {diff['differ']} differ, not compared: "
                     f"{diff['not_compared']}")
        lines += ["  " + line for line in diff["differing"]]
    else:
        lines.append(f"per-function test: {diff.get('error')}")
    lines.append(f"project build: {report['project_build']}")
    (checks / "report.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")


def main():
    global LOG
    parser = argparse.ArgumentParser(description="nes2c: an NES ROM to a C project")
    parser.add_argument("rom")
    parser.add_argument("out")
    parser.add_argument("--names", help="names for functions: lines 'PLACE NAME'")
    parser.add_argument("--symbols", help="names for memory: symbols.txt's var lines")
    parser.add_argument("--tables", help="names for the ROM's tables: lines 'PLACE NAME'")
    parser.add_argument("--check", action="store_true", help="run the checks and write check/report.txt")
    parser.add_argument("--input", help="the input for the checks (default: autoplay.py's)")
    parser.add_argument("--recorded", help="a recorded input whose coverage the check's is compared with")
    parser.add_argument("--frames", type=int, default=9000)
    parser.add_argument("--diff-frames", default="600,3000,6000")
    parser.add_argument("--trials", type=int, default=4)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--skip-decompile", action="store_true",
                        help="keep OUT/c and OUT/tests as they are (the checks again)")
    arguments = parser.parse_args()
    out = Path(arguments.out)
    logs = out / "logs"
    logs.mkdir(parents=True, exist_ok=True)
    LOG = logs / "nes2c.log"
    log(f"nes2c {Path(arguments.rom).name} -> {out}")
    state = out / "logs" / "decompile.json"
    if arguments.skip_decompile and state.exists():
        found = json.loads(state.read_text(encoding="utf-8"))
    else:
        found = decompile(arguments.rom, out, arguments.names, arguments.symbols, arguments.tables, logs)
        state.write_text(json.dumps(found) + "\n", encoding="utf-8")
    copy_platform(out)
    (out / "CMakeLists.txt").write_text(CMAKE, encoding="utf-8")
    readme(arguments.rom, out, found, arguments.names, arguments.symbols, arguments.check)
    log(f"project written: {out}/CMakeLists.txt, README.txt")
    if arguments.check:
        check(arguments.rom, out, found, arguments)
        log(f"report: {out / 'check' / 'report.txt'}")
        print((out / "check" / "report.txt").read_text(encoding="utf-8"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
