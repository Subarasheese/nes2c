"""
Name:        diff_functions.py
Description: the per-function test of an NES game's readable C: each function run on the reference's 6502 core
             and as C, from the same states, compared (as tools/core/snes/diff_functions.py for the SNES)

The frame check compares the whole game with the reference, but only on the code its input reaches. This tests
every function on its own, reached or not. Two steps:

  python3 -u tools/core/nes/diff_functions.py decompile ROM --out DIR --tests FILE [--names FILE]
         [--symbols FILE] [--tables FILE] [--checks]
      decompile_6502.py's readable C (its write_c, run here), and the test's calls (FILE, a C file kept out of
      DIR): for each function the C has (not the interrupt handlers and the reset), game_test_call calls it with
      what the registers A, X, Y and the flags N V Z C hold and puts what it hands back in them, and whether it
      returned past its caller (left_caller); one with other ways in is called at its first instruction, and one
      that takes its return address with the core's ($FFFF: nes_diff.c's run returns to $0000).

  python3 -u tools/core/nes/diff_functions.py test ROM --c DIR --tests FILE --input FILE [--leaders FILE]
         [--frames 600,3000,6000] [--trials 4] [--frame-budget 600] [--out DIR]
      builds nesref with the C, the test's calls and reference/nes_diff.c (NES_READABLE, NES_DIFF), plays the input
      to each frame and tests every function from the state there (reference/nes_diff.c: what is compared, and
      the outcomes). A trial whose core runs past the budget with no interrupt to come (a loop that waits for the
      NMI) is run again with the interrupts as the state has them, both on the core and as C, for at most
      --frame-budget frames. It writes OUT/diff_FRAME.txt and says, for all frames together, how many functions
      were the same in every trial compared, how many differed (with what differed), how many were compared with
      interrupts, and how many could not be compared and why.
"""
import argparse
import os
import re
import subprocess
import sys
from collections import Counter, defaultdict
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

NES = Path(__file__).resolve().parent
CORE = NES.parent
REFERENCE = NES / "reference"
RUNTIME = NES / "runtime"

# the test's slots: r[0..2] A X Y, r[3..6] the flags N V Z C (the decompiler's s, ov, z, cy), r[7] whether the
# function returned past its caller (stack.LEFT_CALLER)
SLOTS = {("r", 0): 0, ("r", 1): 1, ("r", 2): 2, ("f", "s"): 3, ("f", "ov"): 4, ("f", "z"): 5, ("f", "cy"): 6,
         ("r", 33): 7}
TEST_RETURN_ADDRESS = 0xFFFF        # what nes_diff.c's run_core pushes as the function's return address


def chr_ram_define():
    """-DNES_CHR_RAM_POINTER where the cartridge keeps CHR-RAM in nes.cart.chrRam (board.h's boards)."""
    return ["-DNES_CHR_RAM_POINTER"] if "chrRamSize" in (REFERENCE / "ares" / "nes.h").read_text() else []


# ---- the readable C and the test's calls ----

def decompile_with_tests(rom, out, tests, names=None, symbols=None, tables=None, checks=True):
    """decompile_6502.write_c, with what the test's calls need kept from it (the emitter, the functions it could
    not write, the bits callers pass as zero); then the test's calls written to 'tests'. Returns write_c's
    result."""
    sys.path.insert(0, str(NES))
    sys.path.insert(0, str(CORE))
    import decompile_6502
    from decompiler import emit as decompiler_emit
    from decompiler import knownbits
    from m6502 import emit, cartridge

    sys.setrecursionlimit(100000)
    decompiler_emit.CHECKED_JUMPS = checks
    kept = {"emitter": None, "failed": set(), "passed": {}}
    base_emitter, base_write, base_across = emit.NesEmitter, emit.NesWriter.write, knownbits.across

    class Emitter(base_emitter):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            kept["emitter"] = self

    def write(self, *args, **kwargs):
        try:
            return base_write(self, *args, **kwargs)
        except Exception:
            kept["failed"].add(self.function.entry)
            raise

    def across(*args, **kwargs):
        found = base_across(*args, **kwargs)
        kept["passed"] = found[0]
        return found
    emit.NesEmitter, emit.NesWriter.write, knownbits.across = Emitter, write, across
    try:
        result = decompile_6502.write_c(rom, out, names, symbols, tables)
    finally:
        emit.NesEmitter, emit.NesWriter.write, knownbits.across = base_emitter, base_write, base_across
    emitter = kept["emitter"]
    cart = cartridge.load(Path(rom).read_bytes())
    vectors = cart.vectors()
    skipped = {decompile_6502.place_of(cart, vectors[name]) for name in ("nmi", "irq", "reset")}
    text, count, left_out = test_calls_c(emitter, kept["failed"] | skipped, kept["passed"])
    Path(tests).parent.mkdir(parents=True, exist_ok=True)
    Path(tests).write_text(text, encoding="ascii")
    decompile_6502.log(f"per-function test: {count} functions in {tests} ({left_out} the test calls leave out)")
    return result


def test_calls_c(emitter, skipped, passed):
    """The C of the test's calls: (text, functions listed, how many of them it leaves out)."""
    from decompiler.emit import register_bits
    lines = ["/* Generated by tools/core/nes/diff_functions.py: the per-function test's calls (nesref --diff, "
             "reference/nes_diff.c); do not edit, and do not commit */", '#include "game.h"', "",
             "/* each function: its place, 0 */", "const uint32_t game_tests[][2] = {"]
    listed = [entry for entry in sorted(emitter.functions) if entry not in skipped]
    for entry in listed:
        lines.append(f"\t{{0x{entry:06X}u, 0}},    /* {emitter.names[entry]} */")
    if not listed:
        lines.append("\t{0, 0},")
    lines += ["};", f"const unsigned game_test_count = {len(listed)};", "",
              "/* r: A X Y N V Z C, left_caller; returns the mask of the slots it hands back, -1 for a function "
              "left out */",
              "int game_test_call(unsigned number, uint32_t *r)", "{", "\tswitch (number)", "\t{"]
    left_out = 0
    for number, entry in enumerate(listed):
        by_value, by_pointer = list(emitter.by_value(entry)), list(emitter.by_pointer(entry))
        returned = emitter.returned(entry)
        values = by_value + by_pointer + ([returned] if returned is not None else [])
        why = next((f"takes or hands back {value}" for value in values if value not in SLOTS), None)
        if why:
            lines.append(f"\tcase {number}: return -1;    /* {why} */")
            left_out += 1
            continue
        widths = getattr(emitter, "param_widths", {}).get(entry, {})
        body, arguments, mask = [], [], 0
        if emitter.second_entries.get(entry):
            arguments.append("0u")          # (its first instruction)
        if entry in emitter.needs_return_address:
            arguments.append(f"0x{TEST_RETURN_ADDRESS:04X}u")
        for value in by_value:
            bits = widths.get(value[1], register_bits(value[1])) if value[0] == "r" else 32
            arguments.append(f"(uint{bits}_t)r[{SLOTS[value]}]")
        for k, value in enumerate(by_pointer):
            bits = register_bits(value[1]) if value[0] == "r" else 32
            body.append(f"uint{bits}_t v{k} = (uint{bits}_t)r[{SLOTS[value]}];")
            arguments.append(f"&v{k}")
        call = f"{emitter.names[entry]}({', '.join(arguments)})"
        if returned is not None:
            bits = emitter.result_bits.get(entry, register_bits(returned[1])) if returned[0] == "r" else 32
            body.append(f"uint{bits}_t result = {call};")
            body.append(f"r[{SLOTS[returned]}] = (uint32_t)result" + (" != 0;" if returned[0] == "f" else ";"))
            mask |= 1 << SLOTS[returned]
        else:
            body.append(f"{call};")
        for k, value in enumerate(by_pointer):
            body.append(f"r[{SLOTS[value]}] = (uint32_t)v{k}" + (" != 0;" if value[0] == "f" else ";"))
            mask |= 1 << SLOTS[value]
        lines += [f"\tcase {number}:", "\t{"] + ["\t\t" + line for line in body] + [f"\t\treturn 0x{mask:X};", "\t}"]
    lines += ["\tdefault: return -1;", "\t}", "}", "",
              "/* bits every caller passes as zero, and inputs no caller sets (which start at 0: "
              "decompiler/signatures.py): the C counts on them, zero in the trial's registers */",
              "void game_test_registers(unsigned number, uint32_t *r)", "{", "\tswitch (number)", "\t{"]
    flow = getattr(emitter, "flow", None)
    for number, entry in enumerate(listed):
        cuts = [f"r[{index}] &= ~0x{zero & 0xFF:X}u;" for index, zero in sorted((passed or {}).get(entry, {}).items())
                if index in (0, 1, 2) and zero & 0xFF]
        zeroed = set(getattr(emitter.signatures.get(entry), "zeroed", ()) or ()) | \
            set(flow.zeroed.get(entry, ()) if flow is not None else ())
        cuts += [f"r[{SLOTS[value]}] = 0;" for value in sorted(zeroed, key=str) if SLOTS.get(value, 7) < 7]
        if cuts:
            lines.append(f"\tcase {number}: " + " ".join(cuts) + " break;")
    lines += ["\tdefault: break;", "\t}", "}", ""]
    return "\n".join(lines), len(listed), left_out


# ---- the test ----

def build(c_dir, tests, out):
    """nesref with the C, the test's calls and nes_diff.c: the binary's path."""
    c_dir, tests, out = Path(c_dir).resolve(), Path(tests).resolve(), Path(out)
    objects = out / "objects"
    objects.mkdir(parents=True, exist_ok=True)
    includes = [f"-I{c_dir}", f"-I{RUNTIME}", f"-I{REFERENCE}", f"-I{REFERENCE / 'ares'}"]
    flags = ["-O1", "-std=gnu11", "-w", *includes]
    sources = sorted(c_dir.rglob("*.c")) + [tests]
    header = c_dir / "game.h"

    def compile_one(source):
        name = "_".join(source.relative_to(c_dir).with_suffix(".o").parts) if source != tests else "test_calls.o"
        target = objects / name
        if not target.exists() or target.stat().st_mtime < max(source.stat().st_mtime, header.stat().st_mtime):
            subprocess.run(["cc", *flags, "-c", str(source), "-o", str(target)], check=True)
        return target
    with ThreadPoolExecutor(min(16, os.cpu_count() or 4)) as pool:
        built = list(pool.map(compile_one, sources))
    wanted = {path.name for path in built}
    for old in objects.glob("*.o"):
        if old.name not in wanted:
            old.unlink()
    binary = out / "nesref_diff"
    board = sorted((REFERENCE / "ares").glob("*.c")) + [REFERENCE / "nes_machine.c"]
    subprocess.run(["cc", "-O2", "-std=gnu11", "-w", "-DNES_READABLE", "-DNES_DIFF", *chr_ram_define(), *includes,
                    str(REFERENCE / "nesref.c"), str(REFERENCE / "nes_diff.c"), *map(str, board),
                    *map(str, built), "-lm", "-o", str(binary)], check=True)
    return binary


def names_of(tests):
    """{place: name} from the test's calls (their comments)."""
    found = {}
    for line in Path(tests).read_text(encoding="ascii").splitlines():
        match = re.match(r"\s*\{0x([0-9A-F]{6})u, 0\},\s*/\* (\w+) \*/", line)
        if match:
            found[int(match.group(1), 16)] = match.group(2)
    return found


OTHER = ("core-runs-on", "c-runs-on", "c-stopped", "core-off-code", "bank-lost", "registers-lost", "stack-read",
         "rom-write", "bank-unmapped", "core-unwound", "left-out", "unmapped")


def summarise(results, tests):
    """{'tested', 'same', 'partly', 'differs': [places], 'other': Counter, 'examples': {place: text},
    'interrupts': [places compared in a trial with interrupts]}."""
    outcome = defaultdict(set)
    examples = {}
    interrupted = set()
    for result in results:
        if not Path(result).exists():
            continue
        for line in Path(result).read_text(encoding="ascii").splitlines():
            parts = line.split()
            if len(parts) < 3:
                continue
            place, rest = int(parts[0], 16), parts[2:]
            if rest[0] == "interrupts":
                rest = rest[1:]
                if rest[0] not in OTHER and ";" not in rest:
                    interrupted.add(place)
            if ";" in rest:
                # (what differs, then why it is not counted: out of the function's context)
                rest = rest[rest.index(";") + 1:]
            if rest == ["same"]:
                outcome[place].add("same")
            elif rest[0] in OTHER:
                outcome[place].add(rest[0])
            else:
                outcome[place].add("differs")
                examples.setdefault(place, f"{Path(result).stem[5:]} trial {parts[1]}: {' '.join(rest)}")
    differs = sorted(place for place, seen in outcome.items() if "differs" in seen)
    same = sorted(place for place, seen in outcome.items() if seen == {"same"})
    partly = sorted(place for place, seen in outcome.items() if "same" in seen and "differs" not in seen
                    and seen != {"same"})
    other = Counter(sorted(seen)[0] for place, seen in outcome.items() if "same" not in seen and "differs" not in seen)
    return {"tested": len(outcome), "same": same, "partly": partly, "differs": differs, "other": other,
            "examples": examples, "names": names_of(tests), "interrupts": sorted(interrupted)}


def report_lines(summary, shown=40):
    lines = [f"functions tested: {summary['tested']}; the same in every trial: {len(summary['same'])}; the same in "
             f"the trials compared (the others not): {len(summary['partly'])}; differ: {len(summary['differs'])}; "
             f"compared with interrupts: {len(summary['interrupts'])}; never compared: "
             + (", ".join(f"{reason} {count}" for reason, count in summary["other"].most_common()) or "none")]
    for place in summary["differs"][:shown]:
        lines.append(f"  {place:06X} {summary['names'].get(place, ''):40} {summary['examples'][place][:160]}")
    return lines


def run_test(rom, c_dir, tests, input_path, leaders=None, frames=(600, 3000, 6000), trials=4, out="build/diff",
             log=print, frame_budget=600):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    leaders = leaders or str(Path(c_dir) / "leaders.txt")
    log("building nesref with the C and the test's calls")
    binary = build(c_dir, tests, out)

    def run(frame):
        result = out / f"diff_{frame}.txt"
        if result.exists():
            result.unlink()
        done = subprocess.run([str(binary), str(rom), str(frame + 2), "--input", str(input_path), "--leaders",
                               str(leaders), "--lazy", "--diff", str(frame), str(result), str(trials),
                               str(frame_budget)],
                              capture_output=True, text=True)
        said = [line for line in done.stderr.splitlines() if "per-function test at" in line]
        log(f"frame {frame}: {said[-1] if said else (done.stderr.strip()[-300:] or 'no test ran')}")
        return result
    with ThreadPoolExecutor(len(frames)) as pool:
        results = list(pool.map(run, frames))
    summary = summarise(results, tests)
    for line in report_lines(summary):
        log(line)
    return summary


def main():
    parser = argparse.ArgumentParser()
    commands = parser.add_subparsers(dest="command", required=True)
    write = commands.add_parser("decompile", help="the readable C and the test's calls")
    write.add_argument("rom")
    write.add_argument("--out", required=True)
    write.add_argument("--tests", required=True)
    write.add_argument("--names")
    write.add_argument("--symbols")
    write.add_argument("--tables")
    write.add_argument("--checks", action="store_true")
    test = commands.add_parser("test", help="each function on the core and as C")
    test.add_argument("rom")
    test.add_argument("--c", required=True)
    test.add_argument("--tests", required=True)
    test.add_argument("--input", required=True)
    test.add_argument("--leaders")
    test.add_argument("--frames", default="600,3000,6000")
    test.add_argument("--trials", type=int, default=4)
    test.add_argument("--frame-budget", type=int, default=600, help="frames a trial with interrupts may run")
    test.add_argument("--out", default="build/diff")
    arguments = parser.parse_args()
    if arguments.command == "decompile":
        return decompile_with_tests(arguments.rom, arguments.out, arguments.tests, arguments.names,
                                    arguments.symbols, arguments.tables, arguments.checks)
    frames = [int(frame) for frame in arguments.frames.split(",")]
    summary = run_test(arguments.rom, arguments.c, arguments.tests, arguments.input, arguments.leaders, frames,
                       arguments.trials, arguments.out, frame_budget=arguments.frame_budget)
    return 1 if summary["differs"] else 0


if __name__ == "__main__":
    sys.exit(main())
