"""
Name:        values.py
Description: where a 2A03 jump through memory goes, from the code before it: a symbolic run of the lifted
             instructions (m6502/lift.py) that leaves the target as an expression

The 65816's (w65816/values.py) for the 6502, whose affine values (Lin), resolved jumps (Dispatch) and the reading
of a target (classify) it shares. A window is the straight-line code that leads to the jump: back from it, one
predecessor at a time, up to the function's entry or to a place several paths meet. It runs on symbols instead of
values: what A, X, Y and S hold where the window starts is unknown, each its own symbol (('A', 'lo')...); at a
function's entry the stack holds its return address, the bytes ret0 ret1 above S (JSR pushes the address of its
own last byte). A read from the ROM at a constant address (in a window whose bank the window's Banks know) is its
byte; a read anywhere else that nothing in the window wrote is a symbol that remembers its address (a table byte,
or a byte of RAM).

S is kept without its 8-bit wrap (the stack's page is $0100 + S): pushes and pulls then meet at the same
addresses, which is what matters to read a return address off the stack.

What the target says:
    constant                    one target
    table bytes at base + k*i   a jump table: entry n is the target with i = n; the push-and-return form (LDA hi,X;
                                PHA; LDA lo,X; PHA; RTS) is one too, its target the pulled word plus one
    table bytes at ret + k*i    a table call: the routine reads a table placed after each call to it (Super Mario
                                Bros.'s JumpEngine: ASL A; TAY; PLA; STA $04; PLA; STA $05; INY; LDA ($04),Y...)
    table bytes at P + k*i,     a table of tables: each pointer P of the outer table (read as a table of data:
    P read from a table         discover.read_pointers) is a jump table's base
A compare with a constant whose carry the path then tests (CMP #N; BCS away) bounds the value compared: run()
leaves them in 'bounds', and a table indexed by one of them has at most N entries.
anything else (a pointer the game wrote in RAM elsewhere) is left to discover.py's writers.
A branch the window goes one way at sets the flag it tested (BCS taken: C is 1). AND with a run of bits not at bit
0 (AND #$30) is a new symbol times the run's low bit; a shift right that drops a symbol's bits is a new symbol. A
JSR the window passes over to the code after it returns with S as it was: the registers, the flags and what the
window wrote outside the stack above S are unknown after it.
"""
from itertools import count

from v60 import ir
from w65816.values import Dispatch, Lin, classify, largest, register_bytes, substitute, \
    substitute_symbols, sym  # noqa: F401 (shared with the 65816)

from . import lift

MAX_WINDOW = 48
# a branch: the flag it tests and the value that takes it
BRANCH_FLAGS = {"bcs": ("c", True), "bcc": ("c", False), "beq": ("z", True), "bne": ("z", False),
                "bmi": ("n", True), "bpl": ("n", False), "bvs": ("v", True), "bvc": ("v", False)}


def register(name):
    return sym(name, "lo")


def has_stack(value):
    return any(s[0] == "S" for s in value.terms)


def keep(value, bits):
    """'value' modulo 2^bits, but a stack address (S in it) as it is: S has no wrap here."""
    return value if has_stack(value) else value.masked(bits)


def wram(address):
    """The RAM a constant address Lin names (the index registers' terms left out): the 2 KB of work RAM (and its
    mirrors up to $1FFF) by their offset, $6000-$7FFF (cartridge RAM) by the address; None for the rest."""
    if any(s[0] not in ("A", "X", "Y") for s in address.terms):
        return None
    low = address.const & 0xFFFF
    if low < 0x2000:
        return low & 0x7FF
    if 0x6000 <= low < 0x8000:
        return low
    return None


def classify_any(target, at_entry):
    """classify(), and where it finds nothing, again with every unknown byte an entry's address is indexed by (a
    byte read from a table or RAM: LDY index,X; LDA table,Y) taken as the index: entry n where that byte is n."""
    found = classify(target, at_entry)
    if found is not None or target is None or target.is_const:
        return found
    renamed = {}
    terms = {}
    for s, coefficient in target.terms.items():
        if s[0] == "tb":
            const, address_terms = s[1]
            inner = {}
            for t, k in address_terms:
                if t[0] in ("tb", "ram"):
                    t = renamed.setdefault(t, ("i", len(renamed)))
                inner[t] = k
            s = ("tb", Lin(const, inner).key())
        terms[s] = coefficient
    if not renamed:
        return None
    return classify(Lin(target.const, terms), at_entry)


def substitute_deep(value, replacements):
    """'value' with symbols replaced by Lins, in the addresses of its table bytes too."""
    result = Lin(value.const)
    for s, coefficient in value.terms.items():
        if s in replacements:
            result = result + replacements[s].scale(coefficient)
            continue
        if s[0] == "tb":
            const, terms = s[1]
            s = ("tb", substitute_deep(Lin(const, dict(terms)), replacements).key())
        result = result + Lin(0, {s: coefficient})
    return result


def pointer_of_table(target):
    """For a target read from a table whose base is itself read from a table of pointers (LDA lo,X; STA ptr;
    LDA hi,X; STA ptr+1; ... JMP through (ptr),Y): (the pointer's Lin, its low byte symbol, its high byte
    symbol), or None."""
    if target is None:
        return None
    inner = {}
    for s in target.terms:
        if s[0] != "tb":
            continue
        const, terms = s[1]
        for t, coefficient in terms:
            if t[0] == "tb":
                inner.setdefault(coefficient, set()).add(t)
    if len(inner.get(1, ())) != 1 or len(inner.get(256, ())) != 1:
        return None
    low, high = next(iter(inner[1])), next(iter(inner[256]))
    return Lin(0, {low: 1, high: 256}), low, high


def live_stack(key, s_value):
    """Whether a memory key is a byte of the stack above S (s_value, a Lin): 0x100 + S + k with k > 0, the S of the
    window's start the symbol both are counted from (what the window pushed and a call leaves alone)."""
    const, terms = key
    return s_value is not None and dict(terms) == {("S", "lo"): 1} == dict(s_value.terms) and \
        const - 0x100 > s_value.const


class Evaluator:
    def __init__(self, cartridge):
        self.cartridge = cartridge
        self.fresh = count()

    def new(self, hint="u"):
        return sym(hint, next(self.fresh))

    def run(self, view_of, window, at_entry):
        """The target Lin of the window's last instruction (a jump or return), or None. view_of(place) gives the
        cartridge View each instruction is decoded and its ROM reads are made in."""
        regs = [register("A"), register("X"), register("Y"), register("S"), Lin(0)]
        values = {name: self.new("f") for name in lift.FLAGS}
        memory = {}
        self.addresses = {}                 # memory key -> the address Lin of what the window wrote
        if at_entry:
            for j in range(2):
                memory[Lin(0x101 + j, {("S", "lo"): 1}).key()] = sym("ret", j)
        target = None
        self.memory = memory
        self.bounds = []                    # (Lin, N): a value the window's path knows is below N
        compared = None
        for position, place in enumerate(window):
            view = view_of(place)
            self.view = view
            lifter = lift.lift(view, place & 0xFFFF, place >> 16)
            instruction = lifter.instruction
            following = window[position + 1] & 0xFFFF if position + 1 < len(window) else None
            if instruction.mnemonic in ("cmp", "cpx", "cpy") and instruction.operand.mode == "immediate":
                compared = (regs[{"cmp": 0, "cpx": 1, "cpy": 2}[instruction.mnemonic]], instruction.operand.value)
            elif instruction.mnemonic in ("bcs", "bcc") and compared is not None and following is not None:
                taken = following == instruction.target and following != (place + 2) & 0xFFFF
                if (instruction.mnemonic == "bcs") != taken and compared[0] is not None:
                    self.bounds.append(compared)    # (BCS not taken, BCC taken: below the constant)
            if instruction.mnemonic == "jsr" and following == (place + 3) & 0xFFFF:
                # (a call the window passes over to the code after it: the callee returns with S as it was and
                # what it pushed pulled; the registers, the flags and what the window wrote outside the stack it
                # may have changed. Its own bytes below S are gone.)
                s_value = regs[3]
                regs = [self.new(), self.new(), self.new(), s_value, regs[4]]
                values = {name: self.new("f") for name in lift.FLAGS}
                memory = {k: v for k, v in memory.items() if live_stack(k, s_value)}
                self.memory = memory
                compared = None
                self.regs = regs
                continue
            temps = {}
            for statement in lifter.statements:
                if isinstance(statement, ir.SetTemp):
                    temps[statement.temp.name] = keep(self.value(statement.value, regs, values, temps, memory),
                                                      statement.temp.bits)
                elif isinstance(statement, ir.SetReg):
                    regs[statement.index] = keep(self.value(statement.value, regs, values, temps, memory),
                                                 lift.REGISTER_BITS[statement.index])
                elif isinstance(statement, ir.SetFlag):
                    values[statement.name] = self.value(statement.value, regs, values, temps, memory).masked(1)
                elif isinstance(statement, ir.Store):
                    a = keep(self.value(statement.address, regs, values, temps, memory), 16)
                    memory[a.key()] = self.value(statement.value, regs, values, temps, memory).masked(8)
                    self.addresses[a.key()] = a
            self.regs = regs
            if instruction.mnemonic in BRANCH_FLAGS and following is not None:
                # the way the window goes says the flag the branch tested (BCS taken: the carry is set)
                fall = (place + instruction.length) & 0xFFFF
                if fall != instruction.target & 0xFFFF and following in (fall, instruction.target & 0xFFFF):
                    taken = following != fall
                    flag, when_taken = BRANCH_FLAGS[instruction.mnemonic]
                    values[flag] = Lin(int(when_taken == taken))
            if position == len(window) - 1:
                control = lifter.control
                if control.address is not None:
                    target = keep(self.value(control.address, regs, values, temps, memory), 16)
                elif control.target is not None:
                    target = Lin(control.target)
        self.regs = regs
        return target

    def rom(self, address):
        return address >= 0x8000 and self.view.known(address)

    def read_constant(self, address, memory):
        """The byte at a constant address: what the window wrote there, the ROM's, or a RAM symbol."""
        known = memory.get(Lin(address).key())
        if known is not None:
            return known
        if self.rom(address):
            return Lin(self.view.read8(address))
        return sym("ram", wram(Lin(address)) if wram(Lin(address)) is not None else address)

    def value(self, node, regs, values, temps, memory):
        if isinstance(node, ir.Const):
            return Lin(node.value)
        if isinstance(node, ir.Reg):
            return regs[node.index] if regs[node.index] is not None else self.new()
        if isinstance(node, ir.Flag):
            return values[node.name]
        if isinstance(node, ir.Temp):
            return temps[node.name]
        if isinstance(node, ir.Load):
            a = keep(self.value(node.address, regs, values, temps, memory), 16)
            known = memory.get(a.key())
            if known is not None:
                return known
            if a.is_const:
                return self.read_constant(a.const, memory)
            return Lin(0, {("tb", a.key()): 1})
        name, args, bits = node.name, node.args, node.bits
        if name == "select":
            condition = self.value(args[0], regs, values, temps, memory)
            if condition.is_const:
                return self.value(args[1] if condition.const else args[2], regs, values, temps, memory)
            return self.new()
        vals = [self.value(a, regs, values, temps, memory) for a in args]
        if all(v.is_const for v in vals):
            return Lin(self.constant(name, [v.const for v in vals], node))
        if name == "add":
            return keep(vals[0] + vals[1], bits)
        if name == "sub":
            return keep(vals[0] + vals[1].scale(-1), bits)
        if name == "or":
            if vals[0].is_const and vals[0].const == 0:
                return vals[1]
            if vals[1].is_const and vals[1].const == 0:
                return vals[0]
            return keep(vals[0] + vals[1], bits)        # combining bytes into a word, $0100 | S: disjoint bits
        if name == "zext":
            return vals[0]
        if name == "trunc":
            return keep(vals[0], bits)
        if name == "shl" and vals[1].is_const:
            return vals[0].scale(1 << vals[1].const).masked(bits)
        if name == "shr" and vals[1].is_const:
            shift = 1 << vals[1].const
            if any(c % shift for c in vals[0].terms.values()):
                return self.new()                       # (bits of a symbol shifted out: not affine in it)
            return Lin(vals[0].const // shift, {s: c // shift for s, c in vals[0].terms.items()}).masked(bits)
        if name == "and":
            value, mask = (vals[0], vals[1]) if vals[1].is_const else (vals[1], vals[0])
            if mask.is_const and mask.const and (mask.const + 1) & mask.const == 0:
                most = largest(value)
                if most is not None and (value.const & ~mask.const) == 0 and value.const + most <= mask.const:
                    return value                        # (a mask that keeps every value: a byte as a word)
                return value.masked(mask.const.bit_length())
            if mask.is_const and mask.const:
                low = mask.const & -mask.const
                if (mask.const // low + 1) & (mask.const // low) == 0:
                    return self.new().scale(low)        # (AND #$30: a symbol times 16, its low bits clear)
            return self.new()
        return self.new()

    @staticmethod
    def constant(name, args, node):
        bits = node.bits
        full = (1 << bits) - 1
        if name in ("add", "sub", "and", "or", "xor", "shl", "shr"):
            a, b = args
            return {"add": a + b, "sub": a - b, "and": a & b, "or": a | b, "xor": a ^ b,
                    "shl": a << (b & 31), "shr": a >> (b & 31)}[name] & full
        if name == "not":
            return ~args[0] & full
        if name in ("eq", "ne", "ult", "ule"):
            a, b = args
            return int({"eq": a == b, "ne": a != b, "ult": a < b, "ule": a <= b}[name])
        if name in ("zext", "trunc"):
            return args[0] & full
        raise ValueError(name)


__all__ = ["Lin", "Dispatch", "Evaluator", "classify", "substitute", "substitute_symbols", "substitute_deep",
           "pointer_of_table", "wram", "MAX_WINDOW"]
