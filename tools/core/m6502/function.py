"""
Name:        function.py
Description: an NES game's 6502 code split into functions, each a control-flow graph of IR blocks for the
             decompiler (decompiler/function.py), from the code discovery alone (m6502/discover.py)

w65816/function.py for the 2A03. Program takes what the discovery finds and splits it into functions:
  - a function starts at each entry the analysis finds (the vectors, call targets, the targets of jumps through
    tables and of the tables after a table call's JSR), keyed by its place (the 8 KB bank << 16 | the address,
    m6502/cartridge.py), one function however many bank settings it is entered with;
  - code two functions run into becomes a function of its own (where the ways meet), so that no instruction
    belongs to two functions: the others reach it with a tail call.

Builder lifts every instruction (m6502/lift.py) and says the CPU's ways of calling and returning as C has them:
  - JSR is a call, RTS and RTI returns: the return addresses they push and pull are gone (a call leaves S where it
    was: the profile's return_address_bytes is 0, decompiler/cpu.py M6502);
  - a JSR of a table-call routine (one that pulls its return address to read the table after the call: Super
    Mario Bros.'s JumpEngine, m6502/discover.py) runs the routine's own code in the caller, the return address it
    pulls a constant, and ends in a switch on the entry number (A at the call, as the routine reads it) whose cases
    are tail calls of the table's targets; a jump through memory is a switch on the computed address over the
    targets the discovery found;
  - S is the decompiler's 32-bit stack pointer, the address of the last byte pushed ($0100 + S + 1); the flags N V
    Z C are the decompiler's s ov z cy; I and D are the runtime's (Effect set_i and set_d, helper:i_flag and
    helper:d_flag): they only steer the interrupts and what PHP pushes.
The timing is the lazy model the reference keeps with --leaders --lazy (nes/reference/nes_machine.h): every bus
cycle of the 6502 is an access, so an instruction's time is its accesses, made as the lift gives them:
  - an access the C makes as a plain variable or a table (work RAM, cartridge RAM, the ROM, the stack, the
    fetches of code) takes its cycle without the board seeing it: Effect("cycle") marks it, and segments() adds
    them up, the cost of each run of code between two points the board may run (a block's start, a call, an
    access over the bus), charged where it starts: Effect("nes_block", (place, cycles)) where a block of
    leaders.txt starts, Effect("cycles", (n,)) after such a point;
  - an access that may reach the board's registers ($2000-$5FFF, and $8000-$FFFF writes on a board with a mapper)
    goes over the bus (nes_read8, nes_write8: the runtime catches the board up and takes the cycle), the dummy
    reads too where their address may be one (Effect dummy_read, dummy_read_if);
  - a cycle only some values make stays where it is: an indexed read that crosses a page (Effect cycles_if); a
    taken branch's one or two cycles go on its way (Effect branch_taken, with whether it crosses a page: the
    lazy model samples the interrupt lines there as the 2A03 does, nes_runtime.h).
"""
from dataclasses import dataclass, field

from decompiler.function import Block, Function
from v60 import ir

from . import cartridge as cartridge_module
from . import disassembler as dis
from . import lift

FLAG_NAMES = {"n": "s", "v": "ov", "z": "z", "c": "cy"}
I_FLAG = ir.op("helper:i_flag", (), 1)
D_FLAG = ir.op("helper:d_flag", (), 1)
S32 = ir.Reg(lift.S, 32)
CORE_REGISTERS = (lift.A, lift.X, lift.Y)
CORE_FLAGS = ("s", "ov", "z", "cy")
# the instructions that write X, and those that leave N and Z alone (but the branches): Builder.x_at
X_WRITERS = {"ldx", "tax", "tsx", "inx", "dex", "lax", "lxa", "las", "sbx"}
FLAG_KEEPERS = {"sta", "stx", "sty", "sax", "sha", "shx", "shy", "shs", "pha", "php", "txs", "nop", "cli", "sei",
                "cld", "sed", "clv", "jmp", "jsr", "brk", "kil", "clc", "sec"}
# effects that only add to the CPU's time, or change nothing the board sees before the next point it may run
TIME_ONLY = {"cycle", "cycles", "cycles_if", "set_i", "set_d", "branch_taken"}


def near(cart, place, address):
    """The place of CPU address 'address' in the bank 'place' is in, where both are in one window (the other 8 KB
    of a 16 KB window too: its 8 KB bank is not the place's), else in the bank's 8 KB as the place's."""
    address &= 0xFFFF
    here = place & 0xFFFF
    if here >= 0x8000 and address >= 0x8000 and cart.window_of(address) == cart.window_of(here):
        offset = (cart.unit_bank(place) * cart.unit + (address & (cart.unit - 1))) % len(cart.prg)
        return (offset >> 13) << 16 | address
    return (place & 0xFF0000) | address


def following_place(cart, place, length):
    """The place of the instruction after one 'length' bytes long at 'place'."""
    return near(cart, place, place + length)


class Unsupported(Exception):
    pass


def unreached():
    """The end of a block the code never leaves by (after a call that never returns, KIL): a Return marked so,
    which no return of the function goes through (decompiler/stack.py)."""
    end = ir.Return()
    end.unreached = True
    return end


# ---- the program's memory, as the C reaches it ----

def interval(node, temps):
    """(low, high) of the values 'node' may have, or None when it may be anything of its width (w65816/timing.py)."""
    if isinstance(node, ir.Const):
        return node.value, node.value
    if isinstance(node, ir.Temp):
        return temps.get(node.name) or (0, (1 << node.bits) - 1)
    if isinstance(node, (ir.Reg, ir.Flag, ir.Load, ir.Stack)):
        return 0, (1 << node.bits) - 1
    if not isinstance(node, ir.Op):
        return None
    top = (1 << node.bits) - 1
    args = [interval(arg, temps) for arg in node.args]
    if any(arg is None for arg in args):
        return 0, top
    if node.name == "zext":
        return args[0]
    if node.name == "trunc":
        low, high = args[0]
        return (low, high) if high <= top else (0, top)
    if node.name == "add":
        low, high = args[0][0] + args[1][0], args[0][1] + args[1][1]
        return (low, high) if high <= top else (0, top)
    if node.name == "sub" and args[1][0] == args[1][1]:
        low, high = args[0][0] - args[1][0], args[0][1] - args[1][0]
        return (low, high) if low >= 0 else (0, top)
    if node.name == "and" and args[1][0] == args[1][1]:
        mask = args[1][0]
        low, high = args[0]
        if high <= mask and (mask + 1) & mask == 0:
            return low, high
        if low == high:
            return low & mask, low & mask
        return 0, mask
    if node.name == "or" and all(a[0] == a[1] for a in args):
        return args[0][0] | args[1][0], args[0][0] | args[1][0]
    if node.name == "or":
        # a page and an offset in it: (page << 8) | low, or a constant ORed with a smaller value
        (a_low, a_high), (b_low, b_high) = args
        for (c_low, c_high), (r_low, r_high) in (((a_low, a_high), (b_low, b_high)), ((b_low, b_high), (a_low, a_high))):
            if c_low == c_high and r_high < (c_low & -c_low if c_low else 1):
                return c_low | r_low, c_low | r_high
        return 0, top
    if node.name == "shl" and args[1][0] == args[1][1]:
        low, high = args[0][0] << args[1][0], args[0][1] << args[1][0]
        return (low, high) if high <= top else (0, top)
    if node.name == "shr" and args[1][0] == args[1][1]:
        return args[0][0] >> args[1][0], args[0][1] >> args[1][0]
    return 0, top


class Map:
    """What an access at an address is to the timing model: 'owed' (work RAM, cartridge RAM, the ROM: its cycle is
    owed, the board does not see it) or 'bus' (the board's registers, a mapper's, or a range the C cannot place:
    the runtime makes it, nes_read8 and nes_write8)."""

    def __init__(self, cart):
        self.cart = cart

    def region(self, address, write):
        address &= 0xFFFF
        if address < 0x2000:
            return "ram"
        if address < 0x6000:
            return "register"
        if address < 0x8000:
            return "cram" if self.cart.wram else "register"
        if write:
            # (a write to ROM goes to the board: its registers, or nothing at all on NROM, through the bus)
            return "register"
        return "rom"

    def kind(self, address, temps, write):
        found = interval(address, temps)
        low, high = found if found is not None else (0, 0xFFFFFFFF)
        if high > 0xFFFF:
            return "bus"
        edges = {low, high} | {a for a in (0x2000, 0x6000, 0x8000) if low <= a <= high}
        regions = {self.region(a, write) for a in edges}
        if regions & {"register"} or len(regions) != 1:
            return "bus"
        return "owed"


# ---- the stack pointer and the flags, for the decompiler ----

def s_offset(node):
    """k where 'node' is S32 plus k (at 32 bits), else None."""
    if node == S32:
        return 0
    if isinstance(node, ir.Op) and node.name in ("add", "sub") and node.bits == 32 and node.args[0] == S32 \
            and isinstance(node.args[1], ir.Const):
        value = node.args[1].value
        if value >= 1 << 31:
            value -= 1 << 32
        return value if node.name == "add" else -value
    return None


def s_plus(k):
    if k == 0:
        return S32
    return ir.op("add", (S32, ir.const(k, 32)), 32) if k > 0 else ir.op("sub", (S32, ir.const(-k, 32)), 32)


def s_byte(node):
    """k where 'node' is the 6502's S plus k: trunc(S32 - 1 + k, 8)."""
    if isinstance(node, ir.Op) and node.name == "trunc" and node.bits == 8:
        inner = s_offset(node.args[0])
        if inner is not None:
            return inner + 1
    return None


def fold(node):
    """The foldings the stack pointer needs: S plus or minus a constant at 8 bits stays S's; the stack's address
    $0100 | S, at 16 or 32 bits, is S32 - 1 plus what was added to S (the stack never wraps in the code the C
    takes); a select on a constant."""
    if node.name == "select" and isinstance(node.args[0], ir.Const):
        return node.args[1] if node.args[0].value else node.args[2]
    if node.name in ("add", "sub") and node.bits == 8 and s_byte(node.args[0]) is not None \
            and isinstance(node.args[1], ir.Const):
        k = s_byte(node.args[0]) + (node.args[1].value if node.name == "add" else -node.args[1].value)
        return ir.trunc(s_plus(k - 1), 8)
    if node.name == "or" and node.bits == 16 and node.args[0] == ir.const(0x100, 16) \
            and isinstance(node.args[1], ir.Op) and node.args[1].name == "zext" and s_byte(node.args[1].args[0]) is not None:
        return ir.trunc(s_plus(s_byte(node.args[1].args[0]) - 1), 16)
    if node.name == "zext" and node.bits == 32 and isinstance(node.args[0], ir.Op) and node.args[0].name == "trunc" \
            and node.args[0].bits == 16 and s_offset(node.args[0].args[0]) is not None:
        return node.args[0].args[0]
    return node


def rewrite(node, change):
    """'node' with change(n) in place of each n it returns something for, bottom up otherwise."""
    replaced = change(node)
    if replaced is not None:
        return replaced
    if isinstance(node, ir.Load):
        return ir.Load(rewrite(node.address, change), node.bits)
    if isinstance(node, ir.Op):
        return fold(ir.op(node.name, tuple(rewrite(arg, change) for arg in node.args), node.bits))
    return node


def is_stack_address(node):
    """$0100 | S (a push's or pull's address), as the lift gives it."""
    return isinstance(node, ir.Op) and node.name == "or" and node.args[0] == ir.const(0x100, 16) \
        and isinstance(node.args[1], ir.Op) and node.args[1].name == "zext" \
        and node.args[1].args[0] == ir.Reg(lift.S, 8)


def canonical(node, prefix):
    """An expression of the lift for the decompiler: the temporaries renamed with the instruction's prefix, S as
    S32's byte, the flags by the decompiler's names, I and D the runtime's."""
    def change(n):
        if isinstance(n, ir.Temp):
            return ir.Temp(prefix + n.name, n.bits)
        if isinstance(n, ir.Flag):
            if n.name == "i":
                return I_FLAG
            if n.name == "d":
                return D_FLAG
            return ir.Flag(FLAG_NAMES[n.name])
        if isinstance(n, ir.Reg) and n.index == lift.S:
            return ir.trunc(s_plus(-1), 8)
        return None
    return rewrite(node, change)


def address32(node, prefix):
    """A memory address of the lift (16 bits) as the decompiler's (32 bits): S32 - 1 + k on the stack."""
    return fold(ir.zext(canonical(node, prefix), 32)) if not isinstance(node, ir.Const) else ir.const(node.value, 32)


def stack_value(value):
    """What S32 is set to when the 6502's S is set to 'value' (8 bits, canonical)."""
    k = s_byte(value)
    if k is not None:
        return s_plus(k)
    if isinstance(value, ir.Const):
        return ir.const(0x101 + value.value, 32)
    return ir.op("add", (ir.zext(value, 32), ir.const(0x101, 32)), 32)


def write_mask(writes, count):
    """A run's write bits (bit n: its cycle n is a write) as 64-bit constants, the lowest first (a run may be longer
    than 64 cycles); mask_value reads them back."""
    return tuple(ir.const(writes >> shift, 64) for shift in range(0, max(count, 1), 64))


def mask_value(constants):
    """The write bits of write_mask's constants."""
    return sum(constant.value << (64 * n) for n, constant in enumerate(constants))


# (instructions the lifter has no C for)
UNLIFTED = frozenset({"kil", "ane", "lxa", "las", "sha", "shx", "shy", "shs", "brk"})


def core_call(target, uses=None, back=None, after=None):
    """Statements that run code on the reference's core from 'target' until it returns (a function the decompiler
    cannot take, code in RAM): Effect core_call with A, X, Y and the flags the C has, then A, X, Y and the flags
    set from what the core leaves. Called by a JSR whose return address 'back' (the JSR's place + 2) and the place
    the C goes on at 'after' are known: Effect core_call_at, which pushes that return address, as the JSR does (a
    routine that reads what follows its call reads it there), and runs until the core comes to 'after' with the
    stack where it was."""
    regs = tuple(ir.Reg(index, 8) for index in CORE_REGISTERS) + tuple(ir.Flag(name) for name in CORE_FLAGS)
    if back is not None and after is not None:
        statements = [ir.Effect("core_call_at", (ir.const(target, 32), ir.const(back & 0xFFFF, 32),
                                                 ir.const(after & 0xFFFF, 32)) + regs)]
    else:
        statements = [ir.Effect("core_call", (ir.const(target, 32),) + regs)]
    for number, index in enumerate(CORE_REGISTERS):
        statements.append(ir.SetReg(index, ir.op("helper:core_register", (ir.const(number, 8),), 8)))
    for number, name in enumerate(CORE_FLAGS):
        statements.append(ir.SetFlag(name, ir.op("helper:core_flag", (ir.const(number, 8),), 1)))
    return statements


# ---- the program split into functions ----

@dataclass
class Program:
    """The functions of the discovered code: entries {entry place: name}, bodies {entry: set of places}, edges
    {place: set of places} (in the whole program; a call's: the instruction after it), tail_switches {place of a
    jump or a table call: [target places]}, table_calls {place of a JSR: the table-call routine's place}."""
    cart: object
    found: object
    entries: dict = field(default_factory=dict)
    bodies: dict = field(default_factory=dict)
    edges: dict = field(default_factory=dict)
    tail_switches: dict = field(default_factory=dict)
    table_calls: dict = field(default_factory=dict)
    # a table call after two pushes of a constant address (LDA #hi or a fixed ROM byte, PHA, the same for the low
    # byte): its targets return there, past the address pushed: {place of the JSR: the place they return to}, and
    # the PHAs, whose pushes the C leaves out
    pushed_returns: dict = field(default_factory=dict)
    return_pushes: set = field(default_factory=set)

    @classmethod
    def build(cls, cart, found, kept_inside=frozenset(), kept_into=frozenset()):
        """kept_inside: the places where functions meet that stay part of each function that runs into them (code
        that pulls what the functions pushed before it: the stack pass refuses it alone). kept_into: pairs (entry,
        target) of a function that jumps on to another function's entry with bytes still pushed, which that code
        pulls: the target's code is part of that function too (and stays a function of its own for the rest)."""
        program = cls(cart, found)
        program.kept_inside = set(kept_inside)
        program.kept_into = set(kept_into)
        result = found.result
        for key_edges in result.edges.values():
            for (place, _), following in key_edges.items():
                program.edges.setdefault(place, set()).update(place for place, _ in following)
        program.drop_impossible_ways()
        program.drop_unlikely_banks()
        # a call the discovery knows no callee of (into a window of unknown bank) comes back after it all the same:
        # the core runs the callee (Builder.lift)
        for place, instruction in result.instructions.items():
            if instruction.flow == dis.FLOW_CALL and not program.edges.get(place) and place not in found.table_calls:
                after = following_place(cart, place, instruction.length)
                if after in result.instructions:
                    program.edges.setdefault(place, set()).add(after)
        routines = set(found.table_calls)
        entries = {key[0] for key in result.functions if key[0] not in routines}
        # table calls: the JSR ends its function's way; the table's targets are functions
        # (a call of the routine the discovery found no targets after, its table's index not known there, too:
        # the core runs the code at each entry the table gives, Builder.table_call)
        calls = set(program.edges) | {place for place, instruction in result.instructions.items()
                                      if instruction.flow == dis.FLOW_CALL}
        for place in sorted(calls):
            instruction = result.instructions.get(place)
            if instruction is None or instruction.flow != dis.FLOW_CALL:
                continue
            routine = program.callee(place)
            if routine in routines:
                targets = program.edges.pop(place, set())
                program.tail_switches[place] = sorted(targets)
                program.table_calls[place] = routine
                entries.update(targets)
                pushed = program.pushed_return(place)
                if pushed is not None and all(program.balanced(target) for target in targets):
                    returned, pushes = pushed
                    program.pushed_returns[place] = returned
                    program.return_pushes |= pushes
                    program.edges[place] = {returned}
        # jumps through memory (switches): their targets are functions
        for place in list(program.edges):
            instruction = result.instructions.get(place)
            if instruction is None or place not in found.dispatch:
                continue
            if instruction.flow == dis.FLOW_JUMP or instruction.flow == dis.FLOW_RETURN:
                targets = program.edges.pop(place)
                kept = {t for t in targets if t in program.kept_inside and t not in entries}
                if kept:
                    program.edges[place] = kept
                program.tail_switches[place] = sorted(targets)
                entries.update(targets - kept)
        # code two functions run into is a function of its own, where the ways meet
        kept_into_targets = {target for _, target in program.kept_into}
        while True:
            owners, bodies = {}, {}
            for entry in entries:
                seen, work = {entry}, [entry]
                while work:
                    node = work.pop()
                    for following in program.edges.get(node, ()):
                        if following not in seen and (following not in entries
                                                      or (entry, following) in program.kept_into):
                            seen.add(following)
                            work.append(following)
                bodies[entry] = seen
                for node in seen:
                    owners.setdefault(node, set()).add(entry)
            covered = set()
            for head in set(kept_inside) | {target for _, target in program.kept_into}:
                work = [head] if head in owners and (head not in entries or head in kept_into_targets) else []
                while work:
                    node = work.pop()
                    if node in covered:
                        continue
                    covered.add(node)
                    work.extend(n for n in program.edges.get(node, ()) if n not in entries)
            shared = {node for node, who in owners.items() if len(who) > 1} - covered
            if not shared:
                break
            heads = set()
            predecessors = program.predecessors()
            for node in shared:
                for before in predecessors.get(node, ()):
                    if owners.get(before) != owners[node]:
                        heads.add(node)
            if not heads:
                heads = {min(shared)}
            entries |= heads
        program.bodies = bodies
        program.entries = {entry: f"sub_{entry:06X}" for entry in entries}
        return program

    def balanced(self, entry):
        """Whether the code from 'entry' pulls no more than it pushes before it returns (a table call's target that
        pulls the address its caller pushed, to go on elsewhere, is not a call); but a way that pulls just the two
        bytes of that address (PLA PLA) and jumps (JMP abs: the code its caller goes on at instead) is one: the
        stack pass makes it a call of the code it jumps to, which returns for the caller too (decompiler/stack.py,
        link_caller_exits)."""
        result = self.found.result
        seen, work = set(), [(entry, 0)]
        while work:
            node, depth = work.pop()
            if (node, depth) in seen:
                continue
            seen.add((node, depth))
            if len(seen) > 20000:
                return False
            instruction = result.instructions.get(node)
            if instruction is None:
                return False
            depth += {"pha": 1, "php": 1, "pla": -1, "plp": -1}.get(instruction.mnemonic, 0)
            if depth < 0:
                # (pulled past what it pushed: only the pushed address's two bytes, by PLA, then on to a JMP)
                if depth < -2 or instruction.mnemonic == "plp" or instruction.flow in (dis.FLOW_CALL, dis.FLOW_RETURN) \
                        or instruction.flow == dis.FLOW_JUMP and (depth != -2 or instruction.target is None):
                    return False
                if instruction.flow == dis.FLOW_JUMP:
                    continue
            if instruction.mnemonic in ("tsx", "txs") or instruction.flow == dis.FLOW_RETURN and depth:
                return False
            for following in self.edges.get(node, ()):
                work.append((following, depth))
        return True

    def pushed_return(self, place):
        """(the place the targets of the table call at 'place' return to, the two PHAs) where the code before it
        pushed a constant address (pushed_returns), else None."""
        result = self.found.result
        before = self.predecessors()
        values, pushes, node = [], [], place
        for _ in range(16):
            previous = before.get(node, set())
            if len(previous) != 1:
                return None
            (node,) = previous
            instruction = result.instructions.get(node)
            if instruction is None or instruction.flow != dis.FLOW_NORMAL:
                return None
            if instruction.mnemonic in ("pla", "php", "plp", "tsx", "txs"):
                return None
            if instruction.mnemonic != "pha":
                continue
            loads = before.get(node, set())
            if len(loads) != 1:
                return None
            load = result.instructions.get(next(iter(loads)))
            if load is None or load.mnemonic != "lda":
                return None
            if load.operand.mode in ("imm", "immediate"):
                value = load.operand.value
            elif load.operand.mode in ("abs", "absolute") and load.operand.value >= 0x8000 and self.cart.fixed(load.operand.value):
                value = self.cart.read_place(self.cart.place(self.cart.reset_banks, load.operand.value))
            else:
                return None
            values.append(value)
            pushes.append(node)
            if len(values) == 2:
                break
        if len(values) != 2:
            return None
        low, high = values[0], values[1]        # (pushed high first: met second going back)
        address = ((high << 8 | low) + 1) & 0xFFFF
        if address < 0x8000 or not self.cart.fixed(address):
            return None
        returned = self.cart.place(self.cart.reset_banks, address)
        if returned not in result.instructions:
            return None
        return returned, set(pushes)

    def drop_impossible_ways(self):
        """A branch only reached where the branch before it on the same flag went on (BCC X then BCS Y: the second
        is always taken) does not go on: the way after it is left out (the analysis follows it, and the code
        there, another routine's, pulls what this one did not push)."""
        result = self.found.result
        predecessors = self.predecessors()
        for place, instruction in result.instructions.items():
            if instruction.flow != dis.FLOW_BRANCH or place not in self.edges:
                continue
            before = predecessors.get(place, set())
            if len(before) != 1:
                continue
            (first,) = before
            previous = result.instructions.get(first)
            if previous is None or previous.flow != dis.FLOW_BRANCH or previous.opcode != instruction.opcode ^ 0x20:
                continue
            if following_place(self.cart, first, previous.length) != place:
                continue
            on = following_place(self.cart, place, instruction.length)
            if instruction.target != on & 0xFFFF:
                self.edges[place] = {node for node in self.edges[place] if node != on}

    def drop_unlikely_banks(self):
        """A jump to one address the analysis follows into several banks (a window whose bank it holds more than
        one value of there) does not go into a bank where the bytes at the address do not read as code: a BRK, KIL
        or an instruction that is not the 6502's within the first instructions on any way, in that bank's window
        (where a way leaves the window or calls, it is not followed). The C leaves that way out, while at least one bank's
        does read as code."""
        cart = self.cart

        class View:
            def __init__(self, target):
                self.target = target

            def read8(self, address):
                return cart.read_place(near(cart, self.target, address & 0xFFFF))

        def reads_as_code(target):
            window = cart.window_of(target & 0xFFFF)
            view = View(target)
            seen, work = set(), [target & 0xFFFF]
            while work and len(seen) < 24:
                address = work.pop()
                if address in seen or address < 0x8000 or cart.fixed(address) \
                        or cart.window_of(address) != window:
                    continue
                seen.add(address)
                instruction = dis.decode(view, address)
                if instruction.mnemonic in ("kil", "brk") or not instruction.official:
                    return False
                following = (address + instruction.length) & 0xFFFF
                # (not past a call: the bytes after it may be the table a table call reads)
                if instruction.flow == dis.FLOW_NORMAL:
                    work.append(following)
                elif instruction.flow == dis.FLOW_BRANCH:
                    work += [following, instruction.target & 0xFFFF]
            return True

        verdicts = {}
        result = self.found.result
        for place, following in self.edges.items():
            instruction = result.instructions.get(place)
            if instruction is None or instruction.flow != dis.FLOW_JUMP or len(following) < 2:
                continue
            by_address = {}
            for target in following:
                by_address.setdefault(target & 0xFFFF, []).append(target)
            dropped = set()
            for address, targets in by_address.items():
                if len(targets) < 2 or address < 0x8000 or cart.fixed(address):
                    continue
                for target in targets:
                    if target not in verdicts:
                        try:
                            verdicts[target] = reads_as_code(target)
                        except Exception:                       # noqa: BLE001 (bytes that do not decode)
                            verdicts[target] = False
                bad = {target for target in targets if not verdicts[target]}
                if bad and len(bad) < len(targets):
                    dropped |= bad
            if dropped:
                self.edges[place] = following - dropped

    def callee(self, place):
        """The place a JSR at 'place' calls (the routine's; the same bank's where the target is in the JSR's own
        window, the place the discovery found otherwise)."""
        instruction = self.found.result.instructions[place]
        target = instruction.target
        for routine in self.found.table_calls:
            if routine & 0xFFFF == target and (self.cart.unit_bank(routine) == self.cart.unit_bank(place)
                                               or self.cart.fixed(target)
                                               or self.cart.mapper == cartridge_module.NROM):
                return routine
        return None

    def shared_heads(self):
        """The entries that are places where functions meet (not the analysis's own entries)."""
        own = {key[0] for key in self.found.result.functions}
        return {entry for entry in self.entries if entry not in own and entry not in self.table_targets()}

    def table_targets(self):
        found = set()
        for targets in self.tail_switches.values():
            found.update(targets)
        return found

    def predecessors(self):
        found = {}
        for node, following in self.edges.items():
            for other in following:
                found.setdefault(other, set()).add(node)
        return found


class Builder:
    def __init__(self, program, leaders):
        self.program = program
        self.cart = program.cart
        self.result = program.found.result
        self.leaders = leaders                    # places where a block of the timing model starts
        self.strict_banks = False                 # by_bank: a jump's bank none of its ways holds stops the program
        self.stopped_ways = set()                 # by_bank: (node, place) of the ways that stop the program
        self.map = Map(program.cart)
        self.call_targets = self.find_call_targets()

    def function_id(self, node):
        return node

    def label(self, node):
        return node

    def interrupt_side(self):
        """The places the code of an interrupt comes to: from the NMI and IRQ vectors, on the program's edges and
        into the functions it calls."""
        if getattr(self, "_interrupt_side", None) is None:
            vectors = self.cart.vectors()
            work = [self.cart.place(self.cart.reset_banks, vectors[name]) for name in ("nmi", "irq")]
            seen = set()
            while work:
                node = work.pop()
                if node in seen:
                    continue
                seen.add(node)
                work.extend(self.program.edges.get(node, ()))
                work.extend(self.call_targets.get(node, ()))
            self._interrupt_side = seen
        return self._interrupt_side

    def find_call_targets(self):
        """{JSR place: callee place} from the analysis's functions: a JSR into a switchable window calls the place
        the discovery found it calling (one bank; several: Unsupported when built)."""
        calls = {}
        entries = {key[0] for key in self.result.functions}
        for place, instruction in self.result.instructions.items():
            if instruction.flow != dis.FLOW_CALL or instruction.target is None:
                continue
            target = instruction.target
            if target >= 0x8000:
                candidates = {entry for entry in entries if entry & 0xFFFF == target}
                if self.cart.window_of(target) == self.cart.window_of(place & 0xFFFF) and not self.cart.fixed(target):
                    candidates = {entry for entry in candidates
                                  if self.cart.unit_bank(entry) == self.cart.unit_bank(place)}
                elif self.cart.fixed(target):
                    candidates = {self.cart.place(self.cart.reset_banks, target)} & candidates or candidates
                calls[place] = candidates
            else:
                calls[place] = {target}
        return calls

    def build(self, entry):
        body = self.program.bodies[entry]
        function = Function(self.function_id(entry), self.program.entries[entry])
        self.entry = entry
        self.current = function
        predecessors = {}
        for node in body:
            for following in self.program.edges.get(node, ()):
                if following in body:
                    predecessors.setdefault(following, set()).add(node)
        starts = {entry}
        for node in body:
            if node in self.leaders or len(predecessors.get(node, ())) != 1:
                starts.add(node)
            following = self.program.edges.get(node, set())
            instruction = self.result.instructions.get(node)
            if instruction is None:
                starts.add(node)            # (the core runs it: lift)
                continue
            if len(following) != 1 or instruction.flow != dis.FLOW_NORMAL:
                starts.update(n for n in following if n in body)
        for start in sorted(starts & body):
            block = Block(self.label(start))
            function.blocks[block.label] = block
            node = start
            while True:
                block.addresses.append(node & 0xFFFF)
                following = self.lift(function, block, node)
                if block.end is not None:
                    break
                if following is None or following not in body or following in starts:
                    block.end = self.transfer(following)
                    break
                node = following
        first = function.blocks.pop(self.label(entry))
        function.blocks = {first.label: first, **function.blocks}
        reached, work = set(), [first.label]
        while work:
            label = work.pop()
            if label not in reached:
                reached.add(label)
                work.extend(function.blocks[label].successors())
        function.blocks = {label: block for label, block in function.blocks.items() if label in reached}
        for block in function.blocks.values():
            self.segments(block)
        return function

    def x_at(self, place):
        """The one value X holds at 'place' on every way the function's code gets there, or None: X followed from
        LDX #, INX and DEX alone (anything else that writes X, and a call, makes it unknown), with the branches that
        test the flags those set (BPL, BMI, BEQ, BNE) keeping on each way only the values that go that way. A
        countdown that ends when X goes negative (LDX #1; ...; DEX; BPL) leaves X at $FF."""
        body = self.program.bodies[self.entry]
        states = {self.entry: (None, False)}       # node: (X's values or None: unknown, whether N Z are X's)
        work = [self.entry]
        visits = 0
        while work:
            node = work.pop()
            visits += 1
            if visits > 50000:
                return None
            values, flags_x = states[node]
            instruction = self.result.instructions.get(node)
            if instruction is None:
                return None
            name = instruction.mnemonic
            outgoing = []
            if name == "ldx" and instruction.operand.mode in ("imm", "immediate"):
                values, flags_x = frozenset({instruction.operand.value & 0xFF}), True
            elif name in ("inx", "dex"):
                step = 1 if name == "inx" else -1
                values = None if values is None else frozenset((v + step) & 0xFF for v in values)
                flags_x = True
            elif name in X_WRITERS or instruction.flow == dis.FLOW_CALL:
                values, flags_x = None, False
            elif instruction.flow != dis.FLOW_BRANCH and name not in FLAG_KEEPERS:
                flags_x = False
            following = [n for n in self.program.edges.get(node, ()) if n in body]
            test = {"bpl": lambda v: v < 0x80, "bmi": lambda v: v >= 0x80,
                    "beq": lambda v: v == 0, "bne": lambda v: v != 0}.get(name)
            for after in following:
                kept = values
                if test is not None and flags_x and values is not None and instruction.target is not None \
                        and instruction.target != (instruction.pc + instruction.length) & 0xFFFF:
                    taken = after & 0xFFFF == instruction.target
                    kept = frozenset(v for v in values if test(v) == taken)
                outgoing.append((after, kept))
            for after, kept in outgoing:
                old = states.get(after)
                if old is None:
                    new = (kept, flags_x)
                else:
                    joined = None if old[0] is None or kept is None else old[0] | kept
                    new = (joined, old[1] and flags_x)
                if new != old:
                    states[after] = new
                    work.append(after)
        found = states.get(place, (None, False))[0]
        return next(iter(found)) if found is not None and len(found) == 1 else None

    def core_stub(self, entry):
        """A function the C cannot be written for: its code runs on the core from its entry until it returns."""
        function = Function(self.function_id(entry), self.program.entries[entry])
        block = Block(self.label(entry))
        block.addresses.append(entry & 0xFFFF)
        block.statements = core_call(entry & 0xFFFF)
        block.end = ir.Return()
        function.blocks[block.label] = block
        function.core_stub = True
        return function

    def transfer(self, node):
        """How execution gets to 'node': a jump in this function or a tail call."""
        if node is None:
            raise Unsupported("a way out to no code")
        if node in self.program.bodies[self.entry] and node != self.entry:
            return ir.Goto(self.label(node))
        if node in self.program.entries:
            if node == self.entry:
                return ir.Goto(self.label(node))
            call = ir.TailCall(self.function_id(node))
            call.never_returns = not self.may_return(node) or self.sets_stack(node)
            return call
        raise Unsupported(f"no code at {node:06X}")

    def by_bank(self, function, block, node, places, make, after_core=None):
        """Ends 'block' with a choice among 'places' (one CPU address in a switchable window, each in its own bank)
        by the bank mapped there now: a byte of the window that each of their banks holds a different value of,
        read as the code runs (ROM8), picks the way; make(place) gives a way's (statements, end). A byte no way
        holds: the core runs the code from the address, then the way goes on at 'after_core' (a call's), or returns
        (a jump's). False where no byte tells the banks apart."""
        address = places[0] & 0xFFFF
        if address < 0x8000 or self.cart.fixed(address) or any(p & 0xFFFF != address for p in places):
            return False
        banks = [self.cart.unit_bank(p) for p in places]
        if len(set(banks)) != len(banks):
            return False
        unit = self.cart.unit
        base = address & ~(unit - 1)
        told = None
        for step in range(unit):
            at = base + ((address - base + step) & (unit - 1))
            held = [self.cart.prg[(b * unit + (at & (unit - 1))) % len(self.cart.prg)] for b in banks]
            if len(set(held)) == len(held):
                told = at, held
                break
        if told is None:
            return False
        at, held = told
        otherwise = ("core", node, "bank")
        if after_core is None and self.strict_banks:
            # (a function that pushed what the code it jumps to pulls: the core cannot run that code for it, so a
            # bank the discovery did not find there stops the program, as a jump through a table to a target it
            # did not find does)
            stop = ir.Effect("no_bank", (ir.const(address, 32),))
            stop.origin = node & 0xFFFF
            function.blocks[otherwise] = Block(otherwise, [stop], unreached())
        else:
            statements = core_call(address)
            for statement in statements:
                statement.origin = node & 0xFFFF
            function.blocks[otherwise] = Block(otherwise, statements,
                                               self.transfer(after_core) if after_core is not None else ir.Return())
        for place, byte in reversed(list(zip(places, held))):
            if (node, place) in self.stopped_ways:
                # (a bank's way the code there cannot be C for in this function: it stops the program)
                stop = ir.Effect("no_bank", (ir.const(place & 0xFFFF, 32),))
                stop.origin = node & 0xFFFF
                statements, end = [stop], unreached()
            else:
                statements, end = make(place)
            way = ("bank", node, place)
            function.blocks[way] = Block(way, statements, end)
            test = ("bank test", node, place)
            # (a temporary lives in its block: each test reads the byte itself, a ROM read without effects)
            temp = ir.Temp(f"bank{node:06X}_{place:06X}", 8)
            read = ir.SetTemp(temp, ir.Load(ir.const(at, 32), 8))
            read.origin = node & 0xFFFF
            function.blocks[test] = Block(test, [read], ir.Branch(ir.op("eq", (temp, ir.const(byte, 8)), 1), way,
                                                                  otherwise))
            otherwise = test
        block.end = ir.Goto(otherwise)
        return True

    def transfer_label(self, function, node):
        end = self.transfer(node)
        if isinstance(end, ir.Goto):
            return end.target
        label = ("tail", node)
        function.blocks[label] = Block(label, end=end)
        return label

    def sets_stack(self, node):
        """Whether code from 'node' sets SP (TXS) on every way before anything reads the stack (a pull, a return,
        TSX, a call): a jump there leaves nothing for its own code to come back to (a game's soft reset, which
        jumps to the reset code with bytes pushed)."""
        seen, work = set(), [node]
        while work:
            here = work.pop()
            if here in seen:
                continue
            seen.add(here)
            if len(seen) > 64:
                return False
            instruction = self.result.instructions.get(here)
            if instruction is None:
                return False
            if instruction.mnemonic == "txs":
                continue
            if instruction.mnemonic in ("pla", "plp", "tsx", "rts", "rti", "brk") or instruction.flow in (
                    dis.FLOW_CALL, dis.FLOW_RETURN):
                return False
            following = self.program.edges.get(here, ())
            if not following:
                return False
            work.extend(following)
        return True

    def may_return(self, node):
        """Whether code from 'node' may come to a return (RTS, RTI), on the program's edges."""
        if not hasattr(self, "_returning"):
            back = self.program.predecessors()
            nodes = set().union(*self.program.bodies.values())
            # (a place the discovery found no instruction at, a jump's into a window it does not know the bank of:
            # the core runs it, core_stub, and it may return)
            work = [n for n in nodes if (n not in self.result.instructions
                                         or self.result.instructions[n].flow == dis.FLOW_RETURN
                                         or self.result.instructions[n].mnemonic in UNLIFTED)
                    and n not in self.program.found.dispatch]
            self._returning = set(work)
            while work:
                for before in back.get(work.pop(), ()):
                    if before not in self._returning:
                        self._returning.add(before)
                        work.append(before)
        return node in self._returning

    def find(self, following, address):
        for node in following:
            if node & 0xFFFF == address & 0xFFFF:
                return node
        return None

    # ---- one instruction ----

    def convert(self, block, statement, prefix, temps, drop_stack, place):
        """Appends the decompiler's form of a statement of the lift, with its cycles marked."""
        def owe(write=False):
            block.statements.append(ir.Effect("cycle", (ir.const(int(write), 1),) if write else ()))

        if isinstance(statement, ir.Effect):
            if statement.name == "fetch":
                owe()
                return
            if statement.name == "dummy_read":
                address = statement.args[0]
                if is_stack_address(address) or self.map.kind(address, temps, False) == "owed":
                    owe()
                else:
                    block.statements.append(ir.Effect("dummy_read", (address32(address, prefix),)))
                return
            if statement.name == "dummy_read_if":
                condition, address = statement.args
                if self.map.kind(address, temps, False) == "owed":
                    block.statements.append(ir.Effect("cycles_if", (canonical(condition, prefix), ir.const(1, 32))))
                else:
                    block.statements.append(ir.Effect("dummy_read_if", (canonical(condition, prefix),
                                                                        address32(address, prefix))))
                return
            raise Unsupported(f"{place:06X}: effect {statement.name}")
        if isinstance(statement, ir.SetTemp):
            value = statement.value
            temp = ir.Temp(prefix + statement.temp.name, statement.temp.bits)
            if isinstance(value, ir.Load):
                stack = is_stack_address(value.address)
                owed = stack or self.map.kind(value.address, temps, False) == "owed"
                if owed:
                    owe()
                if drop_stack and stack:
                    return
                made = ir.SetTemp(temp, ir.Load(address32(value.address, prefix), 8))
                made.bus = not owed
            else:
                made = ir.SetTemp(temp, canonical(value, prefix))
            temps[statement.temp.name] = interval(statement.value, temps)
            known = self.known_value(block, statement.value)
            block.constants = getattr(block, "constants", {})
            if known is not None:
                block.constants[("t", statement.temp.name)] = known
            else:
                block.constants.pop(("t", statement.temp.name), None)
            made.origin = place & 0xFFFF
            block.statements.append(made)
            return
        if isinstance(statement, ir.Store):
            stack = is_stack_address(statement.address)
            owed = stack or self.map.kind(statement.address, temps, True) == "owed"
            if owed:
                owe(True)
            if drop_stack and stack:
                return
            made = ir.Store(address32(statement.address, prefix), canonical(statement.value, prefix), 8)
            made.bus = not owed
            made.origin = place & 0xFFFF
            block.statements.append(made)
            return
        if isinstance(statement, ir.SetReg):
            value = canonical(statement.value, prefix)
            if statement.index == lift.S:
                if drop_stack:
                    return
                known = self.known_value(block, statement.value)
                if known is None and self.result.instructions[place].mnemonic == "txs":
                    known = self.x_at(place)
                if known is not None:
                    # TXS of a register this block has just set to a constant (or the code before it, x_at): a new
                    # stack
                    made = ir.SetReg(lift.S, ir.const(0x101 + known, 32))
                else:
                    made = ir.SetReg(lift.S, stack_value(value))
            else:
                made = ir.SetReg(statement.index, value)
                block.constants = getattr(block, "constants", {})
                known = self.known_value(block, statement.value)
                if known is not None:
                    block.constants[("r", statement.index)] = known
                else:
                    block.constants.pop(("r", statement.index), None)
            made.origin = place & 0xFFFF
            block.statements.append(made)
            return
        if isinstance(statement, ir.SetFlag):
            value = canonical(statement.value, prefix)
            if statement.name == "i":
                made = ir.Effect("set_i", (value,))
            elif statement.name == "d":
                made = ir.Effect("set_d", (value,))
            else:
                made = ir.SetFlag(FLAG_NAMES[statement.name], value)
            made.origin = place & 0xFFFF
            block.statements.append(made)
            return
        raise Unsupported(f"{place:06X}: statement {statement!r}")

    @staticmethod
    def known_value(block, value):
        """The value of a lift's expression where the block set what it reads to constants, or None."""
        constants = getattr(block, "constants", {})

        def change(n):
            if isinstance(n, ir.Reg) and ("r", n.index) in constants:
                return ir.const(constants[("r", n.index)], n.bits)
            if isinstance(n, ir.Temp) and ("t", n.name) in constants:
                return ir.const(constants[("t", n.name)], n.bits)
            return None
        return _evaluate(ir.rebuild(value, change))

    def lift(self, function, block, node):
        """Lifts 'node' into 'block'; returns the node that follows it, or None when the block has ended."""
        instruction = self.result.instructions.get(node)
        address = node & 0xFFFF
        if not block.statements and node in self.leaders:
            block.statements.append(ir.Effect("nes_block", (ir.const(node, 32),)))
        if instruction is None or instruction.mnemonic in UNLIFTED:
            # code the C does not take on one way through the function (no instruction found: a guess of the bank
            # in a switchable window; an instruction the lifter has no C for): the core runs it from there, until
            # the function returns, as by_bank's way that no bank tells apart
            for statement in core_call(address):
                statement.origin = address
                block.statements.append(statement)
            block.end = ir.Return()
            return None
        lifter = lift.lift_instruction(instruction)
        control = lifter.control
        prefix = f"t{node:06X}_"
        kind = control.kind
        drop_stack = kind == "call" or (kind == "return" and node not in self.program.tail_switches) \
            or node in self.program.return_pushes
        temps = {}
        following = self.program.edges.get(node, set())
        if instruction.mnemonic == "rti" and node not in self.interrupt_side():
            # (an RTI no interrupt's code comes to: bytes of a bank the discovery guessed at, or a return through
            # a frame the code built itself; the core runs it, as lift does an instruction it has no C for)
            for statement in core_call(address):
                statement.origin = address
                block.statements.append(statement)
            block.end = ir.Return()
            return None
        if instruction.mnemonic == "rti":
            # the interrupted code's registers and flags are its own C's: RTI only takes its time (the runtime
            # gives I back)
            for statement in lifter.statements:
                if isinstance(statement, ir.Effect) or isinstance(statement, ir.SetTemp) \
                        and isinstance(statement.value, ir.Load):
                    block.statements.append(ir.Effect("cycle", ()))
            block.end = ir.InterruptReturn(ir.const(0, 32))
            block.end.origin = address
            return None
        late = 0
        if instruction.mnemonic in ("sei", "cli", "plp"):
            # (the 2A03 samples the interrupt lines before I changes: where a block starts right after, the
            # sampling saw the old I, set_i's second argument)
            after = next(iter(following), None)
            late = 1 if after is None or after in self.leaders else 0
        for statement in lifter.statements:
            if kind == "branch" and isinstance(statement, ir.Effect) and statement.name == "dummy_read_if":
                continue            # (a taken branch's cycles: on the way it is taken, below)
            self.convert(block, statement, prefix, temps, drop_stack, node)
            if block.statements and isinstance(block.statements[-1], ir.Effect) \
                    and block.statements[-1].name == "set_i":
                made = block.statements[-1]
                if len(made.args) == 1:
                    made.args = (made.args[0], ir.const(late, 1))
        if node in self.program.table_calls:
            return self.table_call(function, block, node, lifter)
        if node in self.program.tail_switches:
            targets = self.program.tail_switches[node]
            subject = canonical(control.address, prefix)
            if kind == "return":
                subject = ir.op("add", (subject, ir.const(0, 16)), 16)
            cases = {}
            for target in targets:
                cases[target & 0xFFFF] = self.transfer_label(function, target)
            block.end = ir.Switch(ir.zext(subject, 32), cases)
            return None
        if kind == "next" or kind == "goto":
            if len(following) == 1:
                return next(iter(following))
            if not following and kind == "goto":
                raise Unsupported(f"{node:06X}: {instruction.text}: a jump to no code")
            if kind == "goto" and self.by_bank(function, block, node, sorted(following),
                                               lambda target: ([], self.transfer(target))):
                return None
            raise Unsupported(f"{node:06X}: followed by {len(following)} ways")
        if kind == "branch":
            condition = canonical(control.condition, prefix)
            taken = self.find(following, control.target)
            on = self.find(following, lifter.next_address)
            if control.target == lifter.next_address:
                taken = on
            crossed = int(bool((control.target ^ lifter.next_address) & 0xFF00))
            # (the runtime knows a taken branch by the block that follows it, timing.c, but for one to the next
            # instruction, which goes there either way: that one says it)
            said = int(control.target == lifter.next_address)
            if taken is None or on is None:
                only = taken if taken is not None else on
                if only is None:
                    raise Unsupported(f"{node:06X}: a branch to no code")
                if only is taken:
                    block.statements.append(ir.Effect("branch_taken", (ir.const(crossed, 1), ir.const(said, 1))))
                block.end = self.transfer(only)
                return None
            label = ("taken", node)
            function.blocks[label] = Block(label, [ir.Effect("branch_taken", (ir.const(crossed, 1), ir.const(said, 1)))],
                                           self.transfer(taken))
            block.end = ir.Branch(condition, label, self.transfer_label(function, on))
            return None
        if kind == "call":
            targets = self.call_targets.get(node, set())
            if len(targets) > 1 and len(following) == 1 and all(t in self.program.entries for t in targets):
                after = next(iter(following))

                def calling(target):
                    call = ir.Call(target=self.function_id(target), return_address=(address + 2) & 0xFFFF)
                    call.origin = address
                    call.after = after
                    return [call], self.transfer(after)
                if self.by_bank(function, block, node, sorted(targets), calling, after):
                    return None
            unknown = len(targets) != 1
            if unknown:
                # a call into a window whose bank the discovery does not know (or knows several of): the core runs it
                # with the banks mapped there now
                targets = {instruction.target}
                if not following:
                    after = following_place(self.cart, node, instruction.length)
                    following = {after} & set(self.result.instructions)
            callee = next(iter(targets))
            # (a callee that is no function of the program, a guessed bank's middle of code: the core runs the call)
            after = next(iter(following)) if len(following) == 1 else None
            if callee < 0x8000 or unknown or callee not in self.program.entries:
                for statement in core_call(callee & 0xFFFF, back=address + 2, after=after):
                    statement.origin = address
                    block.statements.append(statement)
            else:
                if callee not in self.program.entries:
                    raise Unsupported(f"{node:06X}: {instruction.text}: no function {callee:06X}")
                call = ir.Call(target=self.function_id(callee), return_address=(address + 2) & 0xFFFF)
                call.origin = address
                call.after = after          # (where the C goes on: through_core's, for a call the core runs)
                block.statements.append(call)
            if not following:
                block.end = unreached()
                return None
            if len(following) == 1:
                return next(iter(following))
            raise Unsupported(f"{node:06X}: a call followed by {len(following)} ways")
        if kind == "return":
            block.end = ir.Return()
            block.end.origin = address
            block.end.pops = 2
            return None
        if kind == "jump":
            raise Unsupported(f"{node:06X}: {instruction.text}: a jump through memory with no targets")
        if kind == "halt":
            block.end = unreached()
            return None
        raise Unsupported(f"{node:06X}: control {kind}")

    def table_call(self, function, block, node, lifter):
        """A JSR of a table-call routine: the routine's own code, run here with the return address it pulls a
        constant, then a switch on the entry number over the table's targets (tail calls)."""
        self.read_near = node
        try:
            return self.table_call_here(function, block, node, lifter)
        finally:
            self.read_near = None

    def table_call_here(self, function, block, node, lifter):
        routine = self.program.table_calls[node]
        reader = self.program.found.table_calls[routine]
        d = getattr(reader, "dispatch", None)
        if d is None or not d.index or not d.stride or len(d.index) != 1:
            raise Unsupported(f"{node:06X}: a table call whose entry number is not known")
        (name, part), coefficient = d.index[0]
        if name not in ("A", "X", "Y") or part != "lo" or coefficient != d.stride:
            raise Unsupported(f"{node:06X}: a table call whose entry number is not known")
        register = {"A": lift.A, "X": lift.X, "Y": lift.Y}[name]
        number = ir.Temp(f"t{node:06X}_entry", 8)
        block.statements.append(ir.SetTemp(number, ir.Reg(register, 8)))
        # the routine's own instructions, straight on to its jump; the bytes the JSR pushed are constants, and so
        # is what those instructions store in zero page from them and read back (the table's address)
        pushed = [((node & 0xFFFF) + 2) >> 8 & 0xFF, ((node & 0xFFFF) + 2) & 0xFF]   # (high, then low: pulled low first)
        place = routine
        known = {}
        stack = list(pushed)
        for _ in range(64):
            instruction = self.result.instructions.get(place)
            if instruction is None:
                raise Unsupported(f"{node:06X}: the table-call routine {routine:06X} runs out of its code")
            if place != routine and place in self.leaders:
                raise Unsupported(f"{node:06X}: the table-call routine {routine:06X} has a block start inside")
            if place == routine and routine in self.leaders:
                block.statements.append(ir.Effect("nes_block", (ir.const(routine, 32),)))
            routine_lifter = lift.lift_instruction(instruction)
            prefix = f"t{node:06X}_{place:06X}_"
            temps = {}
            pulled = {}
            if instruction.flow not in (dis.FLOW_NORMAL, dis.FLOW_JUMP):
                raise Unsupported(f"{node:06X}: the table-call routine {routine:06X} branches")
            for statement in routine_lifter.statements:
                if isinstance(statement, ir.SetTemp) and isinstance(statement.value, ir.Load) \
                        and is_stack_address(statement.value.address):
                    if not stack:
                        raise Unsupported(f"{node:06X}: the table-call routine pulls more than the return address")
                    block.statements.append(ir.Effect("cycle", ()))
                    pulled[statement.temp.name] = stack.pop()
                    continue
                if isinstance(statement, ir.SetReg) and statement.index == lift.S:
                    continue
                if isinstance(statement, ir.Store) and is_stack_address(statement.address):
                    raise Unsupported(f"{node:06X}: the table-call routine pushes")

                def constants(n, pulled=pulled):
                    if isinstance(n, ir.Temp) and n.name in pulled:
                        return ir.const(pulled[n.name], n.bits)
                    if isinstance(n, ir.Reg) and ("r", n.index) in known:
                        return ir.const(known[("r", n.index)], 8)
                    return None
                statement = _substituted(statement, constants)
                if isinstance(statement, ir.SetTemp) and isinstance(statement.value, ir.Load):
                    where = _evaluate(statement.value.address)
                    if where is not None and ("m", where) in known:
                        # (a byte this code stored a constant in: read back, it is that constant; the read
                        # still takes its cycle)
                        block.statements.append(ir.Effect("cycle", ()))
                        pulled[statement.temp.name] = known[("m", where)]
                        continue
                if isinstance(statement, ir.SetReg):
                    value = _evaluate(statement.value)
                    if value is not None:
                        known[("r", statement.index)] = value
                    else:
                        known.pop(("r", statement.index), None)
                if isinstance(statement, ir.Store):
                    where, value = _evaluate(statement.address), _evaluate(statement.value)
                    if where is not None and value is not None:
                        known[("m", where)] = value
                    elif where is not None:
                        known.pop(("m", where), None)
                    else:
                        known = {k: v for k, v in known.items() if k[0] == "r"}
                self.convert(block, statement, prefix, temps, False, place)
            if instruction.flow == dis.FLOW_JUMP:
                break
            place = following_place(self.cart, place, instruction.length)
        else:
            raise Unsupported(f"{node:06X}: the table-call routine {routine:06X} is too long")
        if stack:
            raise Unsupported(f"{node:06X}: the table-call routine leaves the return address")
        numbered = {}
        r = (node + 2) & 0xFFFF
        ret = (r & 0xFF, r >> 8 & 0xFF)
        # (an entry's address in a window of unknown bank may be a target in each of several banks: the C chooses
        # among them by the bank mapped there as it runs, by_bank)
        by_address = {}
        for target in self.program.tail_switches[node]:
            by_address.setdefault(target & 0xFFFF, []).append(target)
        every = set(self.program.tail_switches[node])
        for n in range(256):
            try:
                found, _ = d.entry(n, ret, self.cart_read8, None)
            except Exception:                   # noqa: BLE001 (an entry the table cannot give ends it)
                break
            if found is not None and found & 0xFFFF in by_address:
                numbered[n] = tuple(sorted(by_address[found & 0xFFFF]))
            elif {t for ts in numbered.values() for t in ts} >= every:
                break
        if {t for ts in numbered.values() for t in ts} != every:
            raise Unsupported(f"{node:06X}: the table after the call is not read whole")
        cases = {}
        returned = self.program.pushed_returns.get(node)
        # the table's entries the discovery found no code for (the game may use them all the same): the core runs
        # the code there, as the table says; the table ends where its bytes would be code the discovery found (the
        # code after an inline table is no entry of it)
        for n in range(128):
            if n in numbered:
                continue
            try:
                found, addresses = d.entry(n, ret, self.cart_read8, None)
            except Exception:                   # noqa: BLE001 (an entry the table cannot give ends it)
                break
            if found is None or found & 0xFFFF < 0x8000:
                break
            if any(near(self.cart, node, a) in self.code_bytes() for a in addresses or ()):
                break
            label = ("core", node, n)
            statements = core_call(found & 0xFFFF)
            for statement in statements:
                statement.origin = node & 0xFFFF
            function.blocks[label] = Block(label, statements,
                                           self.transfer(returned) if returned is not None else ir.Return())
            cases[n] = label
        for n, targets in numbered.items():
            if len(targets) > 1:
                cases[n] = self.table_entry_by_bank(function, node, n, targets, returned)
                continue
            target = targets[0]
            if returned is not None:
                # (the targets return where the code pushed: a call, then on from there)
                label = ("called", node, target)
                if label not in function.blocks:
                    call = ir.Call(target=self.function_id(target), return_address=returned & 0xFFFF)
                    call.origin = node & 0xFFFF
                    function.blocks[label] = Block(label, [call], self.transfer(returned))
                cases[n] = label
                continue
            label = ("tail", target)
            if label not in function.blocks:
                function.blocks[label] = Block(label, end=ir.TailCall(self.function_id(target)))
            cases[n] = label
        block.end = ir.Switch(ir.zext(number, 32), cases)
        block.end.table_call = True
        return None

    def table_entry_by_bank(self, function, node, n, targets, returned):
        """The label of a table call's entry 'n' whose address is a target in each of several banks: a choice by the
        bank mapped there now (by_bank), else the core runs the code at the address."""
        label = ("bank case", node, n)
        case = Block(label)
        function.blocks[label] = case

        def make(target):
            if returned is not None:
                call = ir.Call(target=self.function_id(target), return_address=returned & 0xFFFF)
                call.origin = node & 0xFFFF
                return [call], self.transfer(returned)
            return [], ir.TailCall(self.function_id(target))
        # (by_bank names its blocks by the node: one of its own for each entry)
        if not self.by_bank(function, case, node | (n + 1) << 24, list(targets), make, returned):
            statements = core_call(targets[0] & 0xFFFF)
            for statement in statements:
                statement.origin = node & 0xFFFF
            case.statements = statements
            case.end = self.transfer(returned) if returned is not None else ir.Return()
        return label

    def code_bytes(self):
        """The places of every byte of the instructions the discovery found."""
        if getattr(self, "_code_bytes", None) is None:
            self._code_bytes = {near(self.cart, place, place + k)
                                for place, instruction in self.result.instructions.items()
                                for k in range(instruction.length)}
        return self._code_bytes

    def cart_read8(self, address):
        # (a byte of the ROM as the code at 'read_near' sees it: by default the function's entry; a table after a
        # call is read in the call's own bank)
        at = getattr(self, "read_near", None) or self.entry
        return self.cart.read_place(self.cart.place(self.cart.reset_banks, address & 0xFFFF)) \
            if self.cart.fixed(address & 0xFFFF) else self.cart.read_place(near(self.cart, at, address))

    # ---- the time ----

    @staticmethod
    def observes(statement):
        """Whether the board may run at 'statement': a call, an effect of the runtime's, an access over the bus
        (convert() marks those)."""
        if isinstance(statement, ir.Call):
            return True
        if isinstance(statement, ir.Effect) and statement.name == "core_stack":
            return False        # (the core's S, which the board never sees)
        if isinstance(statement, ir.Effect):
            # (a page crossing's cycle comes where it does among the block's: the runtime owes the cycles between)
            return statement.name not in TIME_ONLY or statement.name == "cycles_if"
        return getattr(statement, "bus", False)

    def segments(self, block):
        """Charges each run of code between two points the board may run with its owed cycles, where it starts
        (in place): in the block's nes_block effect, else in a cycles effect."""
        out, start, count, writes = [], (0, None), 0, 0

        def charge():
            # (which of the cycles are writes: bit n the n-th, as the board runs them; a DMC fetch waits for a read)
            at, effect = start
            if effect is not None:
                effect.args = (effect.args[0], ir.const(count, 32)) + write_mask(writes, count)
            elif count:
                out.insert(at, ir.Effect("cycles", (ir.const(count, 32),) + write_mask(writes, count)))

        for statement in block.statements:
            if isinstance(statement, ir.Effect) and statement.name == "cycle":
                if statement.args and statement.args[0].value:
                    writes |= 1 << count
                count += 1
                continue
            if isinstance(statement, ir.Effect) and statement.name == "nes_block":
                charge()
                out.append(statement)
                start, count, writes = (len(out), statement), 0, 0
                continue
            out.append(statement)
            if self.observes(statement):
                charge()
                start, count, writes = (len(out), None), 0, 0
        charge()
        block.statements = out


def _evaluate(node):
    """The value of an expression of constants, or None."""
    if isinstance(node, ir.Const):
        return node.value
    if not isinstance(node, ir.Op):
        return None
    args = [_evaluate(arg) for arg in node.args]
    if any(arg is None for arg in args):
        return None
    mask = (1 << node.bits) - 1
    operations = {"add": lambda a, b: a + b, "sub": lambda a, b: a - b, "and": lambda a, b: a & b,
                  "or": lambda a, b: a | b, "xor": lambda a, b: a ^ b, "shl": lambda a, b: a << b,
                  "shr": lambda a, b: a >> b}
    if node.name in ("zext", "trunc"):
        return args[0] & mask
    if node.name in operations:
        return operations[node.name](*args) & mask
    return None


def _substituted(statement, change):
    import copy
    statement = copy.copy(statement)
    ir.map_statement(statement, change)
    if isinstance(statement, ir.SetTemp):
        statement.value = ir.rebuild(statement.value, change)
    return statement
