"""
Name:        translate_6502.py
Description: translates an NES game's 6502 code into C, one function per instruction, from its lift
             (m6502/lift.py): the first C of the game, checked frame by frame against the lazy reference

Usage: python3 tools/core/nes/translate_6502.py ROM OUTPUT_DIR [--trace trace.txt ...] [--files N] [--no-discover]

Which instructions: those the code discovery (m6502/discover.py) finds from the ROM alone, at their places (the
8 KB bank << 16 | the address, m6502/cartridge.py: code in a switchable window once per bank it is found in), and
every ROM place a reference trace lists (nesref --trace). Code run from RAM is left to the core. It also writes
leaders.txt, where the blocks start (nesref --leaders: the board catches up and interrupts are taken only there).
Each instruction becomes

    static void i_BBAAAA(M6502 *cpu)

which makes the instruction's bus cycles through the core's callbacks (nes/reference/rt6502.h) in the order the
lift gives them, changes the registers and flags in the core's M6502, and leaves PC at the next instruction. Its
bytes are the ROM's at the place: an operand in the same window is read from the same bank, one in a fixed window
from that window's bank (an instruction whose bytes go on into a switchable window is left to the core). The
tables rt_table_N, sorted by place, are what nesref runs instead of its core when it is built with
NES_TRANSLATED (nes/reference/reference.cmake).

Besides the bus cycles, the C samples the interrupt lines where the core does (rt6502.h's rt_poll_*), which the
lift does not say: the lazy model notes where the sampling falls among the accesses and decides at the next
block's start whether an interrupt comes. Where the 2A03 samples them (ares's lastCycle and its two variants):
    every instruction       before its last access (LAST)
    BRK                     before its last access, the NMI left out (CANCEL_NMI); I is set before the vector is
                            read, and the vector is the NMI's when one is pending (the NMI takes over the BRK)
    a branch not taken      before its last access, the operand's read (LAST)
    a branch taken          before the operand's read (the IRQ's early look, BRANCH), then before the last access:
                            LAST when the page is crossed, else LAST if the early look saw an IRQ, DELAY_IRQ if not
KIL and the unstable unofficial opcodes (ANE LXA LAS SHA SHX SHY SHS: the lift has MAME's model of them, the
reference ares's) are left to the core, which counts them.

The C is cycle-exact because the lift is (nes/oracle/compare_6502_lift.py checks it access by access), so the board
advances as with the core and the frames' hashes equal the lazy reference's (nes/check_c.py).
"""
import argparse
import sys
from pathlib import Path

CORE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(CORE))
from v60 import ir  # noqa: E402
from m6502 import cartridge, lift  # noqa: E402
from m6502 import disassembler as dis  # noqa: E402

REGISTER_FIELDS = ("a", "x", "y", "s", "pc")
OPERATORS = {"add": "+", "sub": "-", "and": "&", "or": "|", "xor": "^", "shl": "<<", "shr": ">>"}
COMPARISONS = {"eq": "==", "ne": "!=", "ult": "<", "ule": "<="}
TO_CORE = {"kil", "ane", "lxa", "las", "sha", "shx", "shy", "shs"}
VECTOR = ir.Temp("vector", 16)          # BRK's vector (rt_brk_vector)


class Unsupported(Exception):
    pass


def mask(bits):
    return (1 << bits) - 1


def masked(text, bits):
    return f"(({text}) & 0x{mask(bits):X}u)"


def expression(node):
    """C for an IR expression: every value an uint32_t kept within its width."""
    if isinstance(node, ir.Const):
        return f"0x{node.value:X}u"
    if isinstance(node, ir.Reg):
        return f"(uint32_t)cpu->{REGISTER_FIELDS[node.index]}"
    if isinstance(node, ir.Flag):
        return f"(uint32_t)cpu->{node.name}"
    if isinstance(node, ir.Temp):
        return node.name
    if isinstance(node, ir.Load):
        return f"rt_read(cpu, (uint16_t){expression(node.address)})"
    if not isinstance(node, ir.Op):
        raise TypeError(f"not an expression: {node!r}")
    name, args, bits = node.name, node.args, node.bits
    if name in OPERATORS:
        return masked(f"{expression(args[0])} {OPERATORS[name]} {expression(args[1])}", bits)
    if name in COMPARISONS:
        return f"(uint32_t)({expression(args[0])} {COMPARISONS[name]} {expression(args[1])})"
    if name == "not":
        return masked(f"~{expression(args[0])}", bits)
    if name == "zext":
        return expression(args[0])
    if name == "trunc":
        return masked(expression(args[0]), bits)
    if name == "select":
        return f"({expression(args[0])} ? {expression(args[1])} : {expression(args[2])})"
    raise ValueError(f"unknown operator {name}")


def statement(node):
    if isinstance(node, ir.SetTemp):
        return f"const uint32_t {node.temp.name} = {masked(expression(node.value), node.temp.bits)};"
    if isinstance(node, ir.SetReg):
        return f"cpu->{REGISTER_FIELDS[node.index]} = (uint8_t){expression(node.value)};"
    if isinstance(node, ir.SetFlag):
        return f"cpu->{node.name} = {expression(node.value)} & 1;"
    if isinstance(node, ir.Store):
        return f"rt_write(cpu, (uint16_t){expression(node.address)}, (uint8_t){expression(node.value)});"
    if isinstance(node, ir.Effect):
        if node.name == "poll":
            return node.args[0]
        args = [expression(a) for a in node.args]
        if node.name in ("fetch", "dummy_read"):
            return f"rt_fetch(cpu, (uint16_t){args[0]});"
        if node.name == "dummy_read_if":
            return f"if ({args[0]}) rt_fetch(cpu, (uint16_t){args[1]});"
    raise TypeError(f"not a statement: {node!r}")


def accesses(node):
    """Whether a statement makes a bus access."""
    if isinstance(node, ir.Store):
        return True
    if isinstance(node, ir.Effect):
        return node.name in ("fetch", "dummy_read", "dummy_read_if")
    if isinstance(node, ir.SetTemp):
        return any(isinstance(e, ir.Load) for e in ir.walk(node.value))
    return False


def poll(text):
    """A statement that samples the interrupt lines (C text, kept in an Effect)."""
    return ir.Effect("poll", (text,))


def with_polls(lifter):
    """The lift's statements with the samplings of the interrupt lines where the core makes them."""
    statements = list(lifter.statements)
    at = [k for k, s in enumerate(statements) if accesses(s)]
    mnemonic = lifter.instruction.mnemonic
    if lifter.control.kind == "branch":
        condition = expression(lifter.control.condition)
        # the accesses: the opcode, the operand, then, taken, the next opcode and (page crossed) the target in
        # the old page
        operand, last = at[1], at[-1]
        crossed = len(at) == 4
        statements.insert(last, poll(f"if ({condition}) rt_poll_last(cpu);" if crossed else
                                     f"if ({condition}) {{ if (irq) rt_poll_last(cpu); else rt_poll_delay_irq(cpu); }}"))
        statements.insert(operand, poll(f"if ({condition}) {{ rt_poll_branch(cpu); irq = m6502_irq_pending(cpu); }} "
                                        f"else rt_poll_last(cpu);"))
        statements.insert(0, poll("bool irq = false;"))
        return statements
    if mnemonic == "brk":
        # I set and the vector chosen before the vector's first read; the NMI left out of the last sampling
        first = next(k for k, s in enumerate(statements) if isinstance(s, ir.SetTemp) and isinstance(s.value, ir.Load)
                     and s.value.address == ir.Const(lift.VECTOR_IRQ, 16))
        statements[first] = ir.SetTemp(statements[first].temp, ir.Load(VECTOR, 8))
        statements[first + 1] = ir.SetTemp(statements[first + 1].temp,
                                           ir.Load(ir.op("add", (VECTOR, ir.const(1, 16)), 16), 8))
        statements.insert(first + 1, poll("rt_poll_cancel_nmi(cpu);"))
        statements.insert(first, poll("const uint32_t vector = rt_brk_vector(cpu);\n\tcpu->i = 1;"))
        return statements
    statements.insert(at[-1], poll("rt_poll_last(cpu);"))
    return statements


def control(lifter):
    """C that leaves PC at the next instruction."""
    c = lifter.control
    if c.kind == "next":
        return f"cpu->pc = 0x{lifter.next_address:04X}u;"
    if c.kind in ("goto", "call"):
        return f"cpu->pc = 0x{c.target:04X}u;"
    if c.kind == "branch":
        return f"cpu->pc = {expression(c.condition)} ? 0x{c.target:04X}u : 0x{lifter.next_address:04X}u;"
    if c.kind in ("jump", "return"):
        return f"cpu->pc = (uint16_t){expression(c.address)};"
    raise Unsupported(c.kind)


class PlaceView:
    """The CPU's view of the ROM from an instruction at 'place': its window holds the place's bank, a fixed window
    its own; any other address is not known (Unsupported)."""

    def __init__(self, cart, place):
        self.cart = cart
        self.place = place
        self.window = cart.window_of(place & 0xFFFF)
        self.base = cart.unit_bank(place) * cart.unit

    def read8(self, address):
        address &= 0xFFFF
        if address >= 0x8000 and self.cart.window_of(address) == self.window:
            return self.cart.prg[(self.base + (address & (self.cart.unit - 1))) % len(self.cart.prg)]
        if self.cart.fixed(address):
            return self.cart.read_place(self.cart.place(self.cart.reset_banks, address))
        raise Unsupported(f"{address:04X} is in another switchable window")


def function_name(place):
    return f"i_{place:06X}"


def translate(cart, place):
    """The C function of the instruction at 'place' (Unsupported: left to the core)."""
    if place & 0xFFFF < 0x8000:
        raise Unsupported("code in RAM")
    instruction = dis.decode(PlaceView(cart, place), place & 0xFFFF, place >> 16)
    if instruction.mnemonic in TO_CORE:
        raise Unsupported(instruction.mnemonic)
    lifter = lift.lift_instruction(instruction)
    lines = [f"// {place:06X} {instruction.text}", f"static void {function_name(place)}(M6502 *cpu)", "{"]
    lines += ["\t" + statement(s) for s in with_polls(lifter)]
    lines += ["\t" + control(lifter), "}", ""]
    return "\n".join(lines)


def leaders(result):
    """Where blocks start, among the instructions found: function entries, what follows a jump, a call, a return
    or a branch (the targets, and the instruction after it), and any instruction reached from more than one place
    or from none."""
    preds = {}
    for a, following in result.successors.items():
        for b in following:
            preds.setdefault(b, set()).add(a)
    starts = {key[0] for key in result.functions}
    for a, instruction in result.instructions.items():
        if instruction.flow != dis.FLOW_NORMAL:
            starts.update(result.successors.get(a, ()))
            if instruction.flow in (dis.FLOW_BRANCH, dis.FLOW_CALL):
                starts.add((a & 0xFF0000) | ((a + instruction.length) & 0xFFFF))
    for a in result.instructions:
        if len(preds.get(a, ())) != 1:
            starts.add(a)
    return starts


def places_to_translate(cart, traces, use_discovery=True):
    """The places to translate, and (instruction places, block starts) for leaders.txt."""
    places, inside, starts = set(), set(), set()
    if use_discovery:
        from m6502 import discover
        result = discover.discover(cart).result
        places |= set(result.instructions)
        inside |= set(result.instructions)
        starts |= leaders(result)
    for trace in traces:
        for line in trace.read_text().splitlines():
            place = int(line.split()[0], 16)
            if place & 0xFFFF < 0x8000:
                continue
            places.add(place)
            if place not in inside:
                inside.add(place)
                starts.add(place)       # code only a trace found: every instruction a block of its own
    return sorted(places), inside, starts


HEADER = """// Generated by tools/core/nes/translate_6502.py from the game's ROM: do not edit, and do not commit
#include "rt6502.h"

"""


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("rom", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--trace", type=Path, action="append", default=[])
    parser.add_argument("--files", type=int, default=8)
    parser.add_argument("--no-discover", action="store_true", help="the traces' places only")
    arguments = parser.parse_args()

    cart = cartridge.load(arguments.rom.read_bytes())
    places, inside, starts = places_to_translate(cart, arguments.trace, not arguments.no_discover)
    arguments.output.mkdir(parents=True, exist_ok=True)
    for old in arguments.output.glob("*.c"):
        old.unlink()
    with open(arguments.output / "leaders.txt", "w") as out:
        for place in sorted(inside):
            out.write(f"{place:06X} {'L' if place in starts else '-'}\n")
    done, skipped = [], {}
    for place in places:
        try:
            done.append((place, translate(cart, place)))
        except (Unsupported, lift.Unsupported) as why:
            skipped[str(why)] = skipped.get(str(why), 0) + 1
    files = max(1, min(arguments.files, len(done)))
    chunks = [done[n * len(done) // files:(n + 1) * len(done) // files] for n in range(files)]
    for n, chunk in enumerate(chunks):
        with open(arguments.output / f"code_{n}.c", "w") as out:
            out.write(HEADER)
            for _, text in chunk:
                out.write(text + "\n")
            out.write(f"const rt_entry rt_table_{n}[] = {{\n")
            for place, _ in chunk:
                out.write(f"\t{{ 0x{place:06X}u, {function_name(place)} }},\n")
            out.write("\t{ 0xFFFFFFFFu, 0 }\n};\n")
    with open(arguments.output / "table.c", "w") as out:
        out.write("// Generated by tools/core/nes/translate_6502.py: do not edit, and do not commit\n"
                  '#include "rt6502.h"\n\n')
        for n in range(files):
            out.write(f"extern const rt_entry rt_table_{n}[];\n")
        out.write("const rt_entry *const rt_tables[] = { "
                  + ", ".join(f"rt_table_{n}" for n in range(files)) + " };\n")
        out.write(f"const int rt_table_count = {files};\n")
    print(f"{len(done)} instructions translated into {files} files, "
          f"{sum(skipped.values())} left to the core ({', '.join(f'{k}: {v}' for k, v in sorted(skipped.items()))}); "
          f"{len(starts & inside)} blocks over {len(inside)} instructions")


if __name__ == "__main__":
    main()
