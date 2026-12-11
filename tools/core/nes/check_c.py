"""
Name:        check_c.py
Description: the frame check of a game's C: built into nesref, run on a recorded input, compared frame by frame
             with the lazy reference

The C (translate_6502.py's: tables of rt6502.h's entries) runs in place of the reference's 6502 core (nesref built
with NES_TRANSLATED, nes/reference/reference.cmake). Each frame's hashes (work RAM, cartridge RAM, the nametables,
the palette, OAM, CHR-RAM, the picture, the sound) must equal those of the lazy reference, which advances the board
and takes interrupts where the C can: where a block starts (nesref --lazy --leaders FILE). The translated build
says how many instructions still ran on the core, and which. Where a frame differs, both are run again over it and
the first block start that differs is shown, with the CPU's time at each.

Usage: python3 tools/core/nes/check_c.py ROM --c DIR --input FILE [--frames 9000] [--leaders FILE]
       [--reference HASHES] [--out DIR] [--blank LOW HIGH]... [--readable]
With --readable the C is decompile_6502.py's readable C, built with its runtime (nes/runtime/) into nesref_readable,
and the stack page ($0100-$01FF) is left out of both hashes.
The leaders are DIR/leaders.txt unless given. Without --reference, the lazy reference's hashes are made first
(OUT/reference_hashes.txt). The binaries are built with CMake in OUT/cmake and go to OUT/bin.
"""
import argparse
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

NES = Path(__file__).resolve().parent
COLUMNS = ["wram", "cram", "nametables", "palette", "oam", "chrram", "picture", "sound"]


def build(c_dir, out, readable=False):
    """nesref and nesref_translated (nesref_readable) with the C of c_dir: their paths."""
    cmake = out / "cmake"
    kind, target = ("NES_READABLE", "nesref_readable") if readable else ("NES_TRANSLATED", "nesref_translated")
    subprocess.run(["cmake", "-S", str(NES), "-B", str(cmake), "-G", "Ninja", "-DCMAKE_BUILD_TYPE=Release",
                    f"-D{kind}={c_dir.resolve()}"], check=True, stdout=subprocess.DEVNULL)
    # (a new or removed file of the C: the glob is read again)
    subprocess.run(["cmake", str(cmake)], check=True, stdout=subprocess.DEVNULL)
    subprocess.run(["cmake", "--build", str(cmake), "--target", "nesref", target], check=True,
                   stdout=subprocess.DEVNULL)
    return out / "bin" / "nesref", out / "bin" / target


def hashes(path):
    return [line.split() for line in Path(path).read_text(encoding="ascii").splitlines()]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("rom")
    parser.add_argument("--c", required=True, type=Path, help="the game's C (translate_6502.py's output)")
    parser.add_argument("--input", required=True, help="the recorded input")
    parser.add_argument("--leaders", help="where blocks start (default: the C's leaders.txt)")
    parser.add_argument("--frames", type=int, default=9000)
    parser.add_argument("--reference", help="the lazy reference's hashes, made if not given")
    parser.add_argument("--out", type=Path, default=Path("build/check"))
    parser.add_argument("--blank", nargs=2, action="append", metavar=("LOW", "HIGH"), default=[],
                        help="work RAM offsets the hashes take as zeros (hexadecimal; again for more ranges)")
    parser.add_argument("--readable", action="store_true",
                        help="the C is decompile_6502.py's readable C (nesref_readable): the stack page is left "
                             "out of the hashes (the C keeps what the 6502 pushes in its variables)")
    arguments = parser.parse_args()
    if arguments.readable:
        arguments.blank.append(("100", "1FF"))
    out = arguments.out
    out.mkdir(parents=True, exist_ok=True)
    leaders = arguments.leaders or str(arguments.c / "leaders.txt")
    blanks = [item for pair in arguments.blank for item in ("--blank", *pair)]
    run = ["--input", arguments.input, "--leaders", leaders, "--lazy", *blanks]
    print("building nesref with the C", flush=True)
    board, translated = build(arguments.c, out, arguments.readable)
    reference = arguments.reference
    jobs = []
    if reference is None:
        reference = out / "reference_hashes.txt"
        jobs.append([str(board), arguments.rom, str(arguments.frames), *run, "--hashes", str(reference)])
    jobs.append([str(translated), arguments.rom, str(arguments.frames), *run, "--hashes", str(out / "c_hashes.txt")])
    print(f"running {arguments.frames} frames", flush=True)
    with ThreadPoolExecutor() as pool:
        said = list(pool.map(lambda job: subprocess.run(job, capture_output=True, text=True), jobs))
    for line in said[-1].stderr.splitlines():
        if "run as C" in line or "core ran" in line or "on the core" in line or "the core ran" in line or "nes_readable" in line:
            print(line)
    a, b = hashes(reference)[:arguments.frames], hashes(out / "c_hashes.txt")
    print(f"{len(b)} frames of C against the lazy reference, frames that differ: "
          + ", ".join(f"{name} {sum(1 for x, y in zip(a, b) if x[k + 1] != y[k + 1])}"
                      for k, name in enumerate(COLUMNS)))
    first = next((k for k, (x, y) in enumerate(zip(a, b)) if x[1:] != y[1:]), None)
    if first is None and len(b) < len(a):
        first = len(b)
    print("first frame that differs:", first)
    if first is None:
        return 0
    blocks = []
    for binary, name in ((board, "reference"), (translated, "c")):
        path = out / f"{name}_blocks.txt"
        blocks.append(path)
        subprocess.run([str(binary), arguments.rom, str(first + 1), *run, "--blocks", str(path),
                        str(max(first - 1, 0)), str(first)], capture_output=True)
    x, y = (path.read_text(encoding="ascii").split("\n") for path in blocks)
    at = next((k for k, (p, q) in enumerate(zip(x, y)) if p != q), None)
    print("first block that differs in those frames:", at, "of", len(x))
    if at is not None:
        for k in range(max(0, at - 5), min(at + 4, len(x), len(y))):
            print(f"{k:8} reference {x[k]:30} C {y[k]}")
    return 1


if __name__ == "__main__":
    sys.exit(main())
