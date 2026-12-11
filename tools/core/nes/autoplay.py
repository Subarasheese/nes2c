"""
Name:        autoplay.py
Description: an input for any NES game, made with no knowledge of the game: Start and A pressed in patterns until
             the game answers the pad, then random play that keeps what reaches the most code not reached yet

The frame check needs an input that plays the game; a recorded one is made by hand for each game. This makes one
for any ROM. The board runs as a server (reference/nes_explore.c: the reference's board with states kept in memory
and a count of the places run). Two phases:

- Start: from the state reached, each of a few patterns (Start pressed and released, A pressed and released, the
  pad left alone) is tried; the one that reaches the most new code is kept (in turn Start, A when none does). The
  game "plays" once holding Right and holding Left, each followed by a release, leave different work RAM and a
  different picture: the pad moves something.
- Exploration: the run goes on in segments. For each, several random inputs are tried from the same state (held
  directions, A and B often, Start and Select rarely; each held for a few frames, now and then for up to a second:
  a long jump); the one that scores best is kept: the places it runs that no kept segment ran, and a place for
  each 8 pixels the screen scrolled (its net way, the PPU's scroll: going on through a level). A segment moves on
  when it finds a few new places or leaves the screen 96 pixels or more from where the last one that moved on
  left it (the scroll summed over the frames, a cut not counted); one that does neither (standing at a wall,
  going back and forth, finding a stray place or two) is quiet. After quiet segments Start comes more often (a
  pause, a game over), and after more the run goes back to where a segment last moved on (further back each
  time it goes back again, by more checkpoints each time), cutting what came after from the input, while the
  time allowed lasts (--patience times that of a run without going back).
- With --prefix, a recorded input is played first (to --prefix-frames), its places seen, and the exploration
  goes on from where it ends: an input that carries on from a recorded one.

Usage: python3 tools/core/nes/autoplay.py ROM --out FILE [--frames 9000] [--seed 1] [--segment 60] [--tries 5]
       [--patience 2] [--prefix FILE [--prefix-frames N]] [--log FILE] [--compare RECORDED] [--leaders FILE]
The input is written as nesref --input reads it ("FRAME BUTTONS" where the buttons change). With --compare, nesref
--trace runs both inputs and the places each reaches are counted (with --leaders, out of the instructions the
discovery found).
"""
import argparse
import random
import subprocess
import sys
import time
from pathlib import Path

NES = Path(__file__).resolve().parent
REFERENCE = NES / "reference"
ROOT = NES.parents[2]


def build_explorer(out_dir=None):
    """reference/nes_explore.c and the board (reference/ares/, nes_machine.c), compiled when older than them."""
    out_dir = Path(out_dir or ROOT / "build" / "nes_explore")
    out_dir.mkdir(parents=True, exist_ok=True)
    binary = out_dir / "nes_explore"
    sources = sorted((REFERENCE / "ares").glob("*.c")) + [REFERENCE / "nes_machine.c", REFERENCE / "nes_explore.c"]
    headers = sorted((REFERENCE / "ares").glob("*.h")) + [REFERENCE / "nes_machine.h"]
    if not binary.exists() or any(path.stat().st_mtime > binary.stat().st_mtime for path in sources + headers):
        made = subprocess.run(["cc", "-O2", "-std=gnu11", "-w", f"-I{REFERENCE}", f"-I{REFERENCE / 'ares'}",
                               *chr_ram_define(), *map(str, sources), "-lm", "-o", str(binary)],
                              capture_output=True, text=True)
        if made.returncode:
            if not binary.exists():
                raise SystemExit(f"nes_explore does not build:\n{made.stderr[-2000:]}")
            print("nes_explore does not build now (the board's sources changing?): the last build runs",
                  file=sys.stderr)
    return binary


def chr_ram_define():
    """-DNES_CHR_RAM_POINTER where the cartridge keeps CHR-RAM in nes.cart.chrRam (board.h's boards)."""
    return ["-DNES_CHR_RAM_POINTER"] if "chrRamSize" in (REFERENCE / "ares" / "nes.h").read_text() else []


class Board:
    """The explorer, over its pipes."""

    def __init__(self, rom, binary):
        self.process = subprocess.Popen([str(binary), str(rom)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                        text=True, bufsize=1)
        self.frame = 0

    def ask(self, line):
        self.process.stdin.write(line + "\n")
        self.process.stdin.flush()
        answer = self.process.stdout.readline().split()
        if not answer or answer[0] != "ok":
            raise SystemExit(f"nes_explore: {' '.join(answer) or 'no answer'} (to {line})")
        return answer[1:]

    def run(self, frames, pad):
        """Returns (new places since begin, places seen, RAM hash, picture hash, pixels scrolled across, down)."""
        frame, new, seen, ram, picture, dx, dy = self.ask(f"run {frames} {pad or '-'}")
        self.frame = int(frame)
        return int(new), int(seen), ram, picture, int(dx), int(dy)

    def play(self, chunks):
        """run's answer for the last chunk, the scrolling of all of them."""
        result, dx, dy = None, 0, 0
        for pad, frames in chunks:
            result = self.run(frames, pad)
            dx, dy = dx + result[4], dy + result[5]
        return result[:4] + (dx, dy)

    def save(self, slot):
        self.ask(f"save {slot}")

    def load(self, slot):
        self.ask(f"load {slot}")

    def begin(self):
        self.ask("begin")

    def commit(self):
        return int(self.ask("commit")[0])

    def close(self):
        try:
            self.process.stdin.write("quit\n")
            self.process.stdin.flush()
        except BrokenPipeError:
            pass
        self.process.wait()


BASE, TRY, PROBE = 0, 1, 2
REWIND_AFTER = 12                   # quiet segments before going back
NEW_ENOUGH = 8                      # new places that move a segment on
SCROLL_ENOUGH = 96                  # ... or pixels the screen is from where the last one that moved on left it
SCROLL_PLACE = 8                    # pixels scrolled that score as one new place


def score(result):
    """A try's score: its new places, and its scrolling."""
    return result[0] + (abs(result[4]) + abs(result[5])) // SCROLL_PLACE


def responsive(board):
    """Whether the pad moves something: Right held then released, and Left held then released, from the state in
    slot BASE, leave different work RAM and a different picture (the pad's own bytes released alike). The board is
    left at BASE; nothing is committed."""
    ends = []
    for direction in ("R", "L"):
        board.load(BASE)
        board.begin()
        board.run(40, direction)
        _, _, ram, picture, _, _ = board.run(20, "-")
        ends.append((ram, picture))
    board.begin()
    board.load(BASE)
    return ends[0][0] != ends[1][0] and ends[0][1] != ends[1][1]


def random_segment(rng, frames, start_weight):
    """Chunks (pad, frames) adding up to 'frames': each held 4 to 20 frames, one in five up to 60 (a jump's
    height often grows with how long A is held)."""
    chunks, left = [], frames
    directions = ["", "R", "R", "R", "L", "U", "D", "UR", "DR", "UL", "DL"]
    while left > 0:
        length = min(left, rng.randint(20, 60) if rng.random() < 0.2 else rng.randint(4, 20))
        pad = rng.choice(directions)
        if rng.random() < 0.45:
            pad += "A"
        if rng.random() < 0.45:
            pad += "B"
        if rng.random() < start_weight:
            pad += "S"
        elif rng.random() < 0.01:
            pad += "s"
        chunks.append((pad, length))
        left -= length
    return chunks


class Recorder:
    """The input as it is kept: the pad of every frame."""

    def __init__(self):
        self.pads = []

    def add(self, chunks):
        for pad, frames in chunks:
            self.pads += [pad] * frames

    def write(self, path, comment):
        order = "UDLRABsS"
        lines = [f"# {comment}"]
        last = None
        for frame, pad in enumerate(self.pads):
            pad = "".join(sorted(set(pad), key=order.index)) or "-"
            if pad != last:
                lines.append(f"{frame} {pad}")
                last = pad
        Path(path).write_text("\n".join(lines) + "\n", encoding="ascii")


def read_input(path, frames=None):
    """The pads of each frame of a recorded input (nesref --input's lines), to 'frames' or its last change."""
    changes = []
    for line in Path(path).read_text(encoding="ascii").splitlines():
        parts = line.split()
        if parts and not parts[0].startswith("#"):
            changes.append((int(parts[0]), "" if parts[1] == "-" else parts[1]))
    changes.sort()
    end = frames if frames is not None else (changes[-1][0] + 1 if changes else 0)
    pads, k, pad = [], 0, ""
    for frame in range(end):
        while k < len(changes) and changes[k][0] <= frame:
            pad = changes[k][1]
            k += 1
        pads.append(pad)
    return pads


def chunks_of(pads):
    """(pad, frames) for each run of equal pads."""
    chunks = []
    for pad in pads:
        if chunks and chunks[-1][0] == pad:
            chunks[-1][1] += 1
        else:
            chunks.append([pad, 1])
    return [tuple(chunk) for chunk in chunks]


def autoplay(rom, frames=9000, seed=1, segment=60, tries=5, log=print, binary=None, prefix=None, patience=2):
    """Plays 'rom' for 'frames' frames (after the pads of 'prefix', a recorded input's, when given): (the pads
    of each frame, places reached, the frame play began or None)."""
    rng = random.Random(seed)
    board = Board(rom, binary or build_explorer())
    recorder = Recorder()

    def keep(chunks):
        """From BASE: the chunks run again, committed, and the end is the new BASE."""
        board.load(BASE)
        board.begin()
        board.play(chunks)
        seen = board.commit()
        board.save(BASE)
        recorder.add(chunks)
        return seen

    board.save(BASE)
    playing_at = None
    patterns = [[("S", 4), ("", 26)], [("A", 4), ("", 26)], [("", 30)]]
    turn = 0
    seen = 0
    start_limit = min(frames // 3, 3600)
    if prefix:
        seen = keep(chunks_of(prefix))
        playing_at = len(prefix)
        log(f"prefix: {len(prefix)} frames of a recorded input played, seen {seen}")
    while len(recorder.pads) < start_limit and playing_at is None:
        if len(recorder.pads) >= 60 and responsive(board):
            playing_at = len(recorder.pads)
            break
        scores = []
        for pattern in patterns:
            board.load(BASE)
            board.begin()
            scores.append(board.play(pattern)[0])
        best = max(range(len(patterns)), key=lambda k: scores[k])
        if scores[best] == 0:
            best = turn % 2
            turn += 1
        seen = keep(patterns[best])
        log(f"start: frame {len(recorder.pads):5}, pattern {'SAW'[best]}, new places {scores[best]:5}, seen {seen}")
    log(f"play from frame {playing_at}" if playing_at is not None else "the pad moves nothing yet: exploring")
    quiet = 0
    checkpoints = []                # (frames of the input, slot) where a segment found new code
    free_slots = list(range(PROBE + 1, 64))
    allowed = patience * (frames - len(recorder.pads)) * (tries + 1)
    spent, back, rewinds = 0, 0, 0
    position, mark = (0, 0), (0, 0)     # the scroll summed over the kept frames; where the last checkpoint was
    while len(recorder.pads) < frames:
        length = min(segment, frames - len(recorder.pads))
        start_weight = 0.02 if quiet < 8 else 0.15
        candidates = [random_segment(rng, length, start_weight) for _ in range(tries)]
        results = []
        for chunks in candidates:
            board.load(BASE)
            board.begin()
            results.append(board.play(chunks))
        spent += (tries + 1) * length
        best = max(range(tries), key=lambda k: score(results[k]))
        position = (position[0] + results[best][4], position[1] + results[best][5])
        moved = results[best][0] >= NEW_ENOUGH or \
            abs(position[0] - mark[0]) + abs(position[1] - mark[1]) >= SCROLL_ENOUGH
        quiet = 0 if moved else quiet + 1
        seen = keep(candidates[best])
        if moved:
            back = 0
            mark = position
            if not free_slots:
                free_slots.append(checkpoints.pop(0)[1])
            slot = free_slots.pop()
            board.save(slot)
            checkpoints.append((len(recorder.pads), slot, position))
        if len(recorder.pads) % (segment * 10) < segment:
            log(f"explore: frame {len(recorder.pads):5}, new places {results[best][0]:5}, scrolled "
                f"{results[best][4]:+d},{results[best][5]:+d}, seen {seen}")
        if quiet >= REWIND_AFTER and checkpoints and spent < allowed:
            # back to a checkpoint: the last one, or further back each time nothing moved on since (by one more
            # checkpoint each time)
            for _ in range(back):
                if len(checkpoints) > 1:
                    free_slots.append(checkpoints.pop()[1])
            back += 1
            at, slot, position = checkpoints[-1]
            mark = position
            board.load(slot)
            board.save(BASE)
            del recorder.pads[at:]
            rewinds += 1
            quiet = 0
            log(f"explore: nothing new for {REWIND_AFTER} segments: back to frame {at} (going back {rewinds} times)")
    board.close()
    return recorder, seen, playing_at


def trace_places(nesref, rom, frames, input_path, out):
    """The places nesref --trace runs with an input."""
    subprocess.run([str(nesref), str(rom), str(frames), "--input", str(input_path), "--trace", str(out)], check=True,
                   stdout=subprocess.DEVNULL)
    return {int(line.split()[0], 16) for line in Path(out).read_text(encoding="ascii").splitlines() if line.strip()}


def compare(rom, frames, generated, recorded, out_dir, nesref=None, leaders=None):
    """{name: places} for the inputs, and a few lines saying how they compare."""
    nesref = nesref or ROOT / "build" / "bin" / "nesref"
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    found = {}
    for name, path in (("autoplay", generated), ("recorded", recorded)):
        if path:
            found[name] = trace_places(nesref, rom, frames, path, out_dir / f"trace_{name}.txt")
    known = None
    if leaders:
        known = {int(line.split()[0], 16) for line in Path(leaders).read_text(encoding="ascii").splitlines()
                 if line.strip()}
    lines = []
    for name, places in found.items():
        share = f" ({100 * len(places & known) / max(1, len(known)):.1f}% of the {len(known)} instructions found)" \
            if known else ""
        lines.append(f"{name}: {len(places)} places run in {frames} frames{share}")
    if len(found) == 2:
        a, b = found["autoplay"], found["recorded"]
        lines.append(f"both: {len(a & b)}, autoplay only: {len(a - b)}, recorded only: {len(b - a)}, "
                     f"autoplay reaches {100 * len(a & b) / max(1, len(b)):.1f}% of what the recorded input does")
    return found, lines


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("rom")
    parser.add_argument("--out", required=True, help="the input file written")
    parser.add_argument("--frames", type=int, default=9000)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--segment", type=int, default=60)
    parser.add_argument("--tries", type=int, default=5)
    parser.add_argument("--patience", type=float, default=2,
                        help="the frames tried, going back included, as many times those of a run without")
    parser.add_argument("--prefix", help="a recorded input played first: the exploration goes on from its end")
    parser.add_argument("--prefix-frames", type=int, help="the prefix's frames played (default: to its last change)")
    parser.add_argument("--log", help="the stage lines also go to this file")
    parser.add_argument("--compare", help="a recorded input: nesref --trace runs both, the places are counted")
    parser.add_argument("--leaders", help="the instructions the discovery found (leaders.txt), for --compare")
    arguments = parser.parse_args()
    started = time.monotonic()
    handle = open(arguments.log, "a", encoding="utf-8") if arguments.log else None

    def log(text):
        seconds = int(time.monotonic() - started)
        line = f"[{seconds // 60:3}:{seconds % 60:02}] {text}"
        print(line, flush=True)
        if handle:
            handle.write(line + "\n")
            handle.flush()
    prefix = read_input(arguments.prefix, arguments.prefix_frames) if arguments.prefix else None
    recorder, seen, playing_at = autoplay(arguments.rom, arguments.frames, arguments.seed, arguments.segment,
                                          arguments.tries, log, prefix=prefix, patience=arguments.patience)
    made = f"after {len(prefix)} frames of {Path(arguments.prefix).name}" if prefix else \
        f"play from frame {playing_at}"
    recorder.write(arguments.out, f"made by tools/core/nes/autoplay.py (seed {arguments.seed}, {arguments.frames} "
                                  f"frames, {made}): no knowledge of the game")
    log(f"{arguments.out}: {arguments.frames} frames, {seen} places run")
    if arguments.compare or arguments.leaders:
        _, lines = compare(arguments.rom, arguments.frames, arguments.out, arguments.compare,
                           Path(arguments.out).parent, leaders=arguments.leaders)
        for line in lines:
            log(line)
    return 0


if __name__ == "__main__":
    sys.exit(main())
