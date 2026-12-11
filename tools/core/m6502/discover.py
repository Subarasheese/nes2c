"""
Name:        discover.py
Description: finds an NES game's code from its ROM alone: the static analysis (m6502/analysis.py) and the
             resolution of its jumps through memory (m6502/values.py), in turn until neither finds more

The 65816's (w65816/discover.py) for the 2A03 and the NES's banked windows. Each round analyses the program from
the vectors with what the rounds before resolved (the jumps' targets, the table calls, the routines that switch
banks by an argument, the bytes of RAM that keep the bank: analysis.py), then takes every jump through memory
(JMP (abs)) and every return whose window pushed what it returns to (PHA ... RTS) and runs the window of code
that leads to it (values.py), once for each setting of the bank registers the jump is reached with. What resolves:
    one target                          followed from the jump
    a jump table (ROM, base + k*i)      read entry by entry, each followed from the jump; the push-and-return
                                        form (LDA hi,X; PHA; LDA lo,X; PHA; RTS) as well
    a table call (the table after       the routine becomes a table call: at each call to it the table after
    each call to the routine)           the call is read, and the code after the call is not followed
    a table of tables (the jump         each pointer of the outer table (read_pointers) is a jump table's base,
    table's base read from a table)     read as one
A target read from a table is taken under the Banks the table was read under (a table in a switchable window
holds other addresses in another bank).

A jump through a pointer the game keeps in RAM (its target made of RAM bytes) is resolved from the code that
writes the pointer: every store to those bytes anywhere in the code found so far is run in its own window, and
where one window writes all the pointer's bytes, what it writes takes their place in the jump's target (a
constant, or entries of a ROM table it was read from). When what it writes is a register as the window found
it, the register is taken from each way into the window: each call to the routine when the window starts at its
entry, else each instruction that leads to where it starts.

Tables have no stated length. One is read from its first entry while every entry:
    - lies in the ROM, on bytes no instruction was decoded from (but the first entries may: an index that
      starts at 1 puts the table's base before its first entry; up to four such entries are passed, and so
      are first entries whose target is not in the ROM: an unused slot 0; and up to four entries that fail them
      and point into the table itself, at most 255 bytes on from its start, unused slots, are passed anywhere);
    - lies before the first target in the table's own bank that comes after the table's start (code that
      follows a table is usually one of its targets);
    - does not point inside an instruction the analysis decoded (past its first byte; not BIT's operand, which a
      skip jumps into);
    - when the low and the high bytes are two tables, lies before the next table's start;
    - is a target whose code reads as code up to its first jump, return or branch (analysis.plausible_code: no
      unofficial opcode, KIL or BRK, no unused fill); an entry whose 16-bit address is 0 is an unused slot and is
      passed;
and there are at most 256 entries. A table read from a base below its first entry (LDA $7FFF+1,Y) starts at the
first entry in the ROM; a read that finds nothing is tried again from the base of the indexed loads of the window
(read_rebased). A table of tables' inner tables end where the next one starts; a pointer of the outer table may be
one the game keeps in RAM (pointer_values: from its writers).

A target pulled from bytes the code pushed before a call (PHA PHA; JSR; ... PLA STA ptr; JMP (ptr)) is read again
from windows that pass over calls (values.py: a call returns with S as it was).

Between rounds (each change runs another):
    - switchers whose bank writes take no register: called with A, X, Y unknown (one analysis for all callers);
    - routines whose work needs no bank (bank_free): called with the banks unknown, the caller's back after;
    - the Banks interrupts are entered with (interrupted_banks: the windows every path agrees on);
    - the tables code reads (a branch that runs into one is always taken), the code found (a guessed bank for a
      call into a window of unknown bank is not taken into the middle of an instruction: analysis.kept_banks).
"""
from dataclasses import dataclass, field

from . import analysis
from . import cartridge as cartridge_module
from . import disassembler as dis
from . import probe
from . import values

MAX_ENTRIES = 256
SKIP_FIRST = 4
STORES = {"sta", "stx", "sty", "sax"}
MAX_DEPTH = 3
MAX_WRITERS = 64
BUDGET = 1500           # window runs to resolve one jump
PUSHES = {"pha", "php", "txs"}


@dataclass
class Discovery:
    result: object
    dispatch: dict = field(default_factory=dict)       # jump place -> [(target, Banks or None)]
    table_calls: dict = field(default_factory=dict)    # routine place -> reader
    unresolved: dict = field(default_factory=dict)     # jump place -> why
    ram_bytes: dict = field(default_factory=dict)      # work RAM address -> the one number code stores there
    skips: dict = field(default_factory=dict)          # call place -> bytes after it its routine returns past
    probed: dict = field(default_factory=dict)         # (call place, Banks) -> probe.return_skip's answer
    retried: set = field(default_factory=set)          # (call place, Banks) probed again from the call itself
    probed_jumps: dict = field(default_factory=dict)   # jump place -> {(target, None)} probe runs all took
    probed_banks: dict = field(default_factory=dict)   # jump place -> {(target, Banks)} the probe runs took
    kinds: dict = field(default_factory=dict)          # jump place -> 'constant', 'table', 'table call',
                                                       # 'RAM pointer'
    switchers: set = field(default_factory=set)
    shadows: dict = field(default_factory=dict)
    taken: set = field(default_factory=set)            # branches that are always taken (analysis.retract)
    inputs: dict = field(default_factory=dict)         # switcher place -> the work RAM bytes it may read
    shadow_values: dict = field(default_factory=dict)  # shadow -> the numbers code stores in it
    carried: frozenset = frozenset()                   # RAM bytes switchers save a bank's byte in and pass on
    read_as_data: frozenset = frozenset()              # places code reads as a table's start (analysis.Result.
                                                       # data_reads): a branch that runs into one is always taken
    interrupt_banks: tuple = None                      # the Banks interrupt handlers are entered with
                                                       # (interrupted_banks; None: the reset's)
    starts: frozenset = frozenset()                    # ROM offsets where the tables of pointers read start
    rounds: int = 0


def bank_free(cart, result, table_calls=(), dispatch=()):
    """The entry places of routines whose work depends on no bank: all their code, the ROM they read and the
    routines they call in windows whose bank never changes, no write to a bank register, no jump through memory,
    no table call. The analysis calls them with the banks unknown and the caller's back after: one analysis of each
    for all its callers' banks (a routine of the fixed bank called from every bank)."""
    places, callees = {}, {}
    for key, body in result.bodies.items():
        places.setdefault(key[0], set()).update(p for p, _ in body)
    for key, targets in result.calls.items():
        callees.setdefault(key[0], set()).update(targets)
    unknown = set(result.unknown_bank) | set(result.guessed) | set(result.indirect) | set(result.writes) | \
        set(dispatch)
    free = set()
    for entry, body in places.items():
        if entry in result.switchers:
            continue
        for p in body:
            instruction = result.instructions.get(p)
            if instruction is None or p in unknown or not cart.fixed(p & 0xFFFF):
                break
            operand = instruction.operand
            if operand.mode in ("absolute", "absolute_x", "absolute_y") and operand.value is not None:
                value = operand.value & 0xFFFF
                last = value + (0xFF if operand.mode != "absolute" else 0)
                if instruction.mnemonic in ("jsr", "jmp") and cart.place(cart.board_model.probe, value) in table_calls:
                    break
                if value >= 0x8000 and not (cart.fixed(value) and cart.fixed(min(last, 0xFFFF))):
                    break
                if cart.register_write(value) or cart.register_write(min(last, 0xFFFF)):
                    break
        else:
            free.add(entry)
    while True:
        drop = {e for e in free if not callees.get(e, set()) <= free}
        if not drop:
            return frozenset(free)
        free -= drop


def predecessors(result):
    preds = {}
    for a, following in result.successors.items():
        for b in following:
            preds.setdefault(b, set()).add(a)
    return preds


def window(result, preds, entries, jump):  # noqa: D401 (the one path that has no meeting place)
    """The straight-line instructions that end at 'jump', and whether they start at a function's entry."""
    chain = [jump]
    current = jump
    while len(chain) < values.MAX_WINDOW:
        if current in entries:
            return chain, True
        before = preds.get(current, ())
        if len(before) != 1:
            return chain, False
        (previous,) = before
        instruction = result.instructions.get(previous)
        if instruction is None or instruction.flow == dis.FLOW_CALL:
            return chain, False
        chain.insert(0, previous)
        current = previous
    return chain, False


MAX_PATHS = 16


def windows(result, preds, entries, jump, through_calls=False):
    """Every straight-line path of instructions that ends at 'jump' (up to MAX_PATHS): back from it through each
    predecessor where several meet, to a function's entry, a call, or MAX_WINDOW instructions; with whether each
    starts at a function's entry. Code that several places jump into after setting up what it jumps through
    (each caller stores the pointer's low byte, then jumps to a shared tail that stores the high byte and jumps)
    is read once per way in. 'through_calls': back over a call to the code before it too (the evaluator takes the
    call as returning with the stack as it was: a target pulled from what the code pushed before it)."""
    found = []
    stack = [[jump]]
    while stack and len(found) < MAX_PATHS:
        chain = stack.pop()
        current = chain[0]
        if current in entries and len(chain) > 1 or len(chain) >= values.MAX_WINDOW:
            found.append((chain, current in entries))
            continue
        if current in entries:
            found.append((chain, True))
            continue
        before = [b for b in sorted(preds.get(current, ())) if b not in chain]
        before = [b for b in before if result.instructions.get(b) is not None
                  and (result.instructions[b].flow != dis.FLOW_CALL or through_calls and
                       result.instructions[b].mnemonic == "jsr" and (b + 3) & 0xFFFF == current & 0xFFFF)]
        if not before:
            found.append((chain, False))
            continue
        for previous in before:
            stack.append([previous] + chain)
    return found


class Context:
    """The cartridge, its Views, and the code found this round."""

    def __init__(self, cart, result, starts=()):
        self.cart = cart
        self.result = result
        self.views = {}
        self.code = result.code_bytes(cart)
        self.starts = frozenset(starts)     # ROM offsets where tables of pointers start (the rounds before)
        self.found_starts = set()
        self.tables_read = set()            # places of the entries of the tables read: data

    def view(self, banks):
        view = self.views.get(banks)
        if view is None:
            view = self.views[banks] = cartridge_module.View(self.cart, banks)
        return view

    def table_bytes(self, banks, addresses):
        for a in addresses:
            place = self.cart.place(banks, a & 0xFFFF)
            if place is not None:
                self.tables_read.add(place)

    def view_of(self, banks):
        """view_of(place) for a window run under the jump's Banks: each instruction in the bank of its place."""
        def view_of(place):
            address = place & 0xFFFF
            window = self.cart.window_of(address) if address >= 0x8000 else None
            if window is None or self.cart.windows(banks)[window] == self.cart.unit_bank(place):
                return self.view(banks)
            # (the place's own bank in its window: the code runs there whatever the jump's Banks say)
            return PlacedView(self.view(banks), self.cart, place)
        return view_of

    def offset(self, banks, address):
        """The ROM offset a 16-bit address reads under 'banks', or None (not the ROM, or unknown)."""
        place = self.cart.place(banks, address)
        return None if place is None else self.cart.rom_offset(place)

    def plausible(self, banks, target):
        return analysis.plausible_code(self.view(banks), target & 0xFFFF)


class PlacedView:
    """A View with one window set to the bank of a place."""

    def __init__(self, view, cart, place):
        self.inner, self.cart = view, cart
        self.window = cart.window_of(place & 0xFFFF)
        self.bank = cart.unit_bank(place)

    def known(self, address):
        address &= 0xFFFF
        if address >= 0x8000 and self.cart.window_of(address) == self.window:
            return True
        return self.inner.known(address)

    def read8(self, address):
        address &= 0xFFFF
        if address >= 0x8000 and self.cart.window_of(address) == self.window:
            return self.cart.prg[(self.bank * self.cart.unit + (address & (self.cart.unit - 1))) % len(self.cart.prg)]
        return self.inner.read8(address)


class TableCallReader:
    """A table call's reader: called with the address after a JSR of the routine and the banks the call is made
    with, the routine's targets for the table there (read_dispatch). A class, not a closure, so that the
    discovery's result can be kept (decompile_6502.py --cache)."""

    def __init__(self, cart, found, dispatch, banks):
        self.cart, self.found, self.dispatch, self.banks = cart, found, dispatch, banks

    def __getstate__(self):
        state = dict(self.__dict__)
        state["cart"] = None            # (the cartridge's board does not keep: decompile_6502.py gives it back)
        return state

    # (the Context of the result read last, made once for all the readers: a reader runs at every call)
    shared = (None, None)

    def __call__(self, following, call_banks):
        r = (following - 1) & 0xFFFF
        ret = ((r & 0xFF), (r >> 8) & 0xFF)
        result = self.found.result
        if TableCallReader.shared[0] is not result:
            TableCallReader.shared = (result, Context(self.cart, result, self.found.starts))
        return read_dispatch(TableCallReader.shared[1], call_banks, self.dispatch, ret)


def read_dispatch(context, banks, d, ret=None, end=None):
    """The 16-bit targets of a table Dispatch read under 'banks' (see the module's notes); 'end': an address the
    table's entries lie before (where the next table its siblings point at starts)."""
    view = context.view(banks)
    code = context.code
    if d.index is None:                             # a pointer at a fixed place in the ROM
        target, addresses = d.entry(0, ret, view.read8)
        offsets = [context.offset(banks, a) for a in (addresses or ())]
        ok = target is not None and all(o is not None for o in offsets)
        ok = ok and not any(o in code for o in offsets)
        return [target & 0xFFFF] if ok and context.plausible(banks, target) else []
    targets, limit, start, skipped, holes = [], None, None, 0, 0
    most = MAX_ENTRIES
    first = d.entry(0, ret, view.read8)[1]
    if first and len(first) > 1 and d.stride:
        # split tables (the low bytes at one base, the high bytes at another): one ends where the next starts
        bases = sorted(set(first))
        gaps = [b - a for a, b in zip(bases, bases[1:]) if b - a > 1]
        if gaps:
            most = min(most, min(gaps) // d.stride)
    n = 0
    while n < MAX_ENTRIES + SKIP_FIRST and len(targets) < most:
        target, addresses = d.entry(n, ret, view.read8)
        n += 1
        if target is None or past(addresses, end):
            break
        offsets = [context.offset(banks, a & 0xFFFF) for a in addresses]
        if any(o is None for o in offsets):
            if not targets and skipped < SKIP_FIRST and \
                    all(o is not None or a & 0xFFFF < 0x8000 for o, a in zip(offsets, addresses)):
                skipped += 1                        # (a base just below the ROM: an index that starts past 0)
                continue
            break
        if any(o in code for o in offsets):
            if not targets and skipped < SKIP_FIRST:
                skipped += 1
                continue
            break
        if start is None:
            start = min(offsets)
        if limit is not None and max(offsets) >= limit:
            break
        if len(targets) >= MAX_ENTRIES:
            break
        target &= 0xFFFF
        if target == 0:
            continue                                # an unused slot
        t = context.offset(banks, target)
        bad = not context.plausible(banks, target) or t in code.inside
        if bad and t is None and ret is not None and target >= 0x8000 and \
                context.cart.windows(banks)[context.cart.window_of(target)] is None:
            bad = False                             # (a table call's entry in a window of unknown bank: the
                                                    # analysis takes it into the banks a shadow keeps)
        first = min(offsets) if start is None else start
        if bad and t is not None and first <= t < first + 0x100 and holes < SKIP_FIRST:
            holes += 1                              # (a slot that points into the table itself: unused)
            continue
        if bad:
            if not targets and skipped < SKIP_FIRST and t is None:
                skipped += 1                        # (an unused first slot, outside the ROM)
                continue
            break                                   # (into the middle of an instruction: data past the table)
        targets.append(target)
        context.table_bytes(banks, addresses)
        if t is not None and t // context.cart.unit == start // context.cart.unit and t > start:
            limit = t if limit is None else min(limit, t)
    return targets


MAX_POINTERS = 64


def read_rebased(context, banks, d, chain):
    """A jump table whose index has a constant in it (SBC #$3C; ASL; TAY; LDA table,Y: the first entry is the one
    for $3C, at the table's base): read from the base the window's indexed loads name instead. The longest read."""
    lowest = min(a.const for a in d.bytes_.values())
    best = []
    for place in chain:
        instruction = context.result.instructions.get(place)
        if instruction is None or instruction.operand.mode not in ("absolute_x", "absolute_y") or \
                instruction.operand.value < 0x8000:
            continue
        delta = lowest - instruction.operand.value
        if not delta or abs(delta) >= 0x200:
            continue
        shifted = values.Dispatch(table=d.table, bytes_={s: a + values.Lin(-delta) for s, a in d.bytes_.items()},
                                  index=d.index, stride=d.stride, inline=d.inline)
        read = read_dispatch(context, banks, shifted)
        if len(read) > len(best):
            best = read
    return best


def bound_entries(address, stride, bounds):
    """At most how many entries a table whose byte is read at 'address' (a Lin: base + index) has, by the bounds
    the window's path checked ([(Lin, N)]: the value is below N), or None."""
    index = values.Lin(0, address.terms)
    if not index.terms or not stride:
        return None
    for value, n in bounds:
        if value is None or value.const or set(value.terms) != set(index.terms):
            continue
        ratios = {index.terms[s] / value.terms[s] for s in value.terms if value.terms[s]}
        if len(ratios) == 1:
            k = ratios.pop()
            if k > 0 and k == int(k):
                return int((n - 1) * k) // stride + 1
    return None


def past(addresses, end):
    """Whether an entry's bytes reach 'end' (None: no end)."""
    return end is not None and min(a & 0xFFFF for a in addresses) >= end


def next_start(bases, p):
    """The first of 'bases' (tables read through one table of pointers) after 'p', or None: where p's table
    ends, the tables being laid out one after another."""
    later = [b for b in bases if b > p]
    return min(later) if later else None


def read_pointers(context, banks, d, most=MAX_POINTERS, end=None):
    """The 16-bit pointers of a table of pointers to data (no code at its entries to judge them by): read while
    its bytes are in the ROM and no instruction's, each pointer is in the ROM (but the first entries, up to
    SKIP_FIRST: an unused slot 0), and, for split tables, the bytes lie before the next table's start."""
    view = context.view(banks)
    first = d.entry(0, None, view.read8)[1]
    if first and len(first) > 1 and d.stride:
        bases = sorted(set(first))
        gaps = [b - a for a, b in zip(bases, bases[1:]) if b - a > 1]
        if gaps:
            most = min(most, min(gaps) // d.stride)
    pointers, skipped, own = [], 0, None
    for n in range(most):
        pointer, addresses = d.entry(n, None, view.read8)
        if pointer is None or past(addresses, end):
            break
        offsets = [context.offset(banks, a & 0xFFFF) for a in addresses]
        if any(o is None or o in context.code for o in offsets):
            break
        if own is None:
            own = min(offsets)
            context.found_starts.add(own)
        elif min(offsets) in context.starts:
            break                                   # (another table of pointers starts here)
        pointer &= 0xFFFF
        # ((ptr),Y reaches 255 bytes on: a pointer just below the ROM reads it)
        if context.offset(banks, pointer) is None and context.offset(banks, (pointer + 0xFF) & 0xFFFF) is None:
            if not pointers and skipped < SKIP_FIRST:      # (an unused first slot: index 0 means none)
                skipped += 1
                continue
            break
        pointers.append(pointer)
        context.table_bytes(banks, addresses)
    return pointers


def ram_pointer(value):
    """In the addresses of a value's table bytes, a 16-bit pointer kept in RAM (the byte at R times 1, the byte at
    R+1 times 256: LDA (ptr),Y): {symbol: RAM offset} of its two bytes, or None."""
    for s in value.terms:
        if s[0] != "tb":
            continue
        terms = dict(s[1][1])
        lows = [t for t, k in terms.items() if t[0] == "ram" and k == 1]
        for t in lows:
            high = ("ram", (t[1] + 1) & 0xFFFF)
            if terms.get(high) == 256:
                return {t: t[1], high: high[1]}
    return None


def starts(p, offset):
    """Where to read a table that a pointer 'p' points at, through an 8-bit index ((ptr),Y) to which a constant
    'offset' is added: from the constant on; but a constant of $80 or more is a subtraction that wrapped (Y = 2 *
    (n - 1) reads as 254 + 2n, TYA; SBC #$20 as 224 + A), and the table is read from the pointer on."""
    return ((p - offset) & 0xFFFF,) if offset & 0xFF >= 0x80 else (p,)


def pointer_values(context, banks, pointer, at_entry, bounds, writers, depth=0):
    """The 16-bit values a pointer Lin read from tables (low byte + 256 * high byte) takes: the entries of its
    table, where the table's base is a constant, a pointer read from another table (pointer_values again), or a
    pointer the game keeps in RAM (taken from the code that writes it: discover's writers)."""
    if pointer.is_const:
        return [pointer.const & 0xFFFF]
    if depth > MAX_DEPTH:
        return []
    found = values.pointer_of_table(pointer)
    if found is None and writers is not None:
        cells = ram_pointer(pointer)
        if cells is not None:
            values_found = []
            for written in writers.writes(cells):
                if any(any(k[0] in ("A", "X", "Y") for k in v.terms) for v in written.values()):
                    continue
                inner = values.substitute_deep(pointer, written)
                for p in pointer_values(context, banks, inner, at_entry, bounds, writers, depth + 1):
                    if p not in values_found:
                        values_found.append(p)
            return values_found
    if found is None:
        outer = values.classify_any(pointer, at_entry)
        if outer is None or outer.index is None:
            return []
        low = next(s for s, k in pointer.terms.items() if k == 1)
        most = bound_entries(values.Lin(low[1][0], dict(low[1][1])), outer.stride, bounds) or MAX_POINTERS
        return read_pointers(context, banks, outer, min(most, MAX_POINTERS))
    base, low, high = found
    offset = min(s[1][0] for s in pointer.terms if s[0] == "tb")
    pointers = []
    bases = pointer_values(context, banks, base, at_entry, bounds, writers, depth + 1)
    for p in bases:
        best = []
        for start in starts(p, offset):
            inner = values.substitute_deep(pointer, {low: values.Lin(start & 0xFF), high: values.Lin(start >> 8)})
            d = values.classify_any(inner, at_entry)
            if d is None or d.inline or d.index is None:
                continue
            read = read_pointers(context, banks, d, end=next_start(bases, p))
            if len(read) > len(best):
                best = read
        pointers += [q for q in best if q not in pointers]
    return pointers


def table_of_tables(context, banks, target, at_entry, bounds=(), writers=None):
    """The 16-bit targets of a jump through a table whose base is read from a table of pointers (itself a
    constant table, one whose base is read from another table, or one a pointer in RAM points at), or None."""
    found = values.pointer_of_table(target)
    if found is None:
        return None
    pointer, low, high = found
    offset = min(s[1][0] for s in target.terms if s[0] == "tb")
    targets = []
    if writers is not None:
        writers.budget = BUDGET
    bases = pointer_values(context, banks, pointer, at_entry, bounds, writers)
    for p in bases:
        best = []
        for start in starts(p, offset):
            inner = values.substitute_deep(target, {low: values.Lin(start & 0xFF), high: values.Lin(start >> 8)})
            d = values.classify_any(inner, at_entry)
            if d is None or d.inline:
                continue
            read = read_dispatch(context, banks, d, end=next_start(bases, p))
            if len(read) > len(best):
                best = read
        targets += [t for t in best if t not in targets]
    return targets


def ram_cells(value):
    """The value's RAM bytes: ({symbol: RAM offset}, {symbol: address Lin} for bytes read through an address that
    itself depends on RAM), or None when it holds an unknown that is no RAM byte (nor a register where a window
    starts)."""
    cells, inner = {}, {}
    for s in value.terms:
        if s[0] == "ram":
            offset = s[1]
        elif s[0] == "tb":
            address = values.Lin(s[1][0], dict(s[1][1]))
            if any(k[0] in ("ram", "tb") for k in address.terms):
                inner[s] = address
                continue
            if address.is_const and address.const >= 0x8000:
                return None
            offset = values.wram(address)
        elif s[0] in ("A", "X", "Y"):
            continue
        else:
            return None
        if offset is None:
            return None
        cells[s] = offset
    return cells, inner


def call_sites(cart, result):
    """routine place -> the JSRs to it."""
    sites = {}
    for place, instruction in result.instructions.items():
        if instruction.flow == dis.FLOW_CALL:
            for banks in result.banks.get(place, ()):
                target = cart.place(banks, instruction.target)
                if target is not None:
                    sites.setdefault(target, set()).add(place)
    return sites


WRITES_REGISTER = {
    "A": {"lda", "pla", "txa", "tya", "adc", "sbc", "and", "ora", "eor", "asl", "lsr", "rol", "ror", "lax"},
    "X": {"ldx", "tax", "tsx", "inx", "dex", "lax"},
    "Y": {"ldy", "tay", "iny", "dey"},
}
LOADS = {"A": "lda", "X": "ldx", "Y": "ldy"}
MAX_BACK = 12
ARGUMENT_DEPTH = 2


def loaded_before(result, preds, site, register):
    """The number an immediate load put in 'register' on the straight-line way into the call at 'site', or None
    (another write, a call, a join first)."""
    current = site
    for _ in range(MAX_BACK):
        before = preds.get(current, ())
        if len(before) != 1:
            return None
        (current,) = before
        instruction = result.instructions.get(current)
        if instruction is None or instruction.flow != dis.FLOW_NORMAL:
            return None
        if instruction.mnemonic in WRITES_REGISTER[register]:
            if instruction.mnemonic == LOADS[register] and instruction.operand.mode == "immediate":
                return instruction.operand.value
            if instruction.mnemonic in ("asl", "lsr", "rol", "ror") and instruction.operand.mode != "accumulator":
                continue
            return None
    return None


def entry_of(result, preds, entries, place):
    """The entry of the function 'place' is in, on its straight-line way back, or None."""
    current = place
    for _ in range(4 * MAX_BACK):
        if current in entries:
            return current
        before = preds.get(current, ())
        if len(before) != 1:
            return None
        (current,) = before
    return None


def register_arguments(cart, result, preds, entries, sites, routine, registers, depth=ARGUMENT_DEPTH):
    """The numbers the registers hold where 'routine' starts, by the immediate loads before its calls: where a
    call's registers were loaded otherwise (from memory: a compiler's own stack), by the loads before the calls
    of the function making that call, 'depth' calls up. A list of {register: number}."""
    found = []
    for site in sorted(sites.get(routine, ())):
        numbers = {r: loaded_before(result, preds, site, r) for r in registers}
        if all(n is not None for n in numbers.values()):
            found.append(numbers)
        elif depth > 0:
            caller = entry_of(result, preds, entries, site)
            if caller is not None and caller != routine:
                found += register_arguments(cart, result, preds, entries, sites, caller, registers, depth - 1)
    return found


def register_targets(cart, result, preds, entries, routine, target):
    """The targets of a jump to an address made of the registers where its routine starts ('A' + 256 * 'X':
    a jump to the address a caller passes), by register_arguments."""
    registers = set()
    for symbol in target.terms:
        if not (isinstance(symbol, tuple) and len(symbol) == 2 and symbol[0] in ("A", "X", "Y")
                and symbol[1] == "lo"):
            return []
        registers.add(symbol[0])
    if not registers:
        return []
    sites = call_sites(cart, result)
    targets = set()
    for numbers in register_arguments(cart, result, preds, entries, sites, routine, sorted(registers)):
        value = target.const + sum(c * numbers[s[0]] for s, c in target.terms.items())
        targets.add(value & 0xFFFF)
    return sorted(targets)


class Writers:
    """Resolves values made of RAM bytes from the code that writes them (see the module's notes)."""

    def __init__(self, context, evaluator, preds, entries):
        self.context, self.evaluator = context, evaluator
        self.result = context.result
        self.preds, self.entries = preds, entries
        self.stores = None
        self.callers = None
        self.cache = {}
        self.budget = 0

    def banks_of(self, place):
        return sorted(self.result.banks.get(place, ()), key=repr)

    def run(self, chain):
        """The evaluator on a window under its last instruction's first Banks; False when spent or it fails."""
        if self.budget <= 0:
            return False
        self.budget -= 1
        banks = self.banks_of(chain[-1])
        if not banks:
            return False
        try:
            self.evaluator.run(self.context.view_of(banks[0]), chain, False)
        except Exception:               # noqa: BLE001
            return False
        return True

    def targets(self, target, banks):
        """16-bit addresses a jump with this target Lin may go to, under 'banks'."""
        constants, tables = set(), []
        self.budget = BUDGET
        self.resolve(target, 0, constants, tables)
        found = {c & 0xFFFF for c in constants}
        for d in tables:
            found.update(read_dispatch(self.context, banks, d))
        return sorted(t for t in found if self.context.plausible(banks, t))

    def resolve(self, value, depth, constants, tables):
        value = value.masked(16)
        key = value.key()
        if key in self.cache:
            found_constants, found_tables = self.cache[key]
            constants.update(found_constants)
            tables.extend(found_tables)
            return
        mine_constants, mine_tables = set(), []
        self.cache[key] = (mine_constants, mine_tables)     # a value that leads back to itself adds nothing
        self.resolve_uncached(value, depth, mine_constants, mine_tables)
        constants.update(mine_constants)
        tables.extend(mine_tables)

    def resolve_uncached(self, value, depth, constants, tables):
        if value.is_const:
            constants.add(value.const)
            return
        if depth > MAX_DEPTH:
            return
        d = values.classify(value, False)
        if d is not None and d.table is None:
            constants.update(d.targets)
            return
        if d is not None and d.table is not None and not any(s[0] in ("ram", "A", "X", "Y") for s in value.terms):
            address = next(iter(d.bytes_.values()))
            base = values.substitute(address, d.index, 0, None, None, stride=d.stride)
            if base is not None and (base & 0xFFFF) >= 0x8000:
                tables.append(d)
                return
        cells = ram_cells(value)
        if cells is None:
            return
        cells, inner = cells
        if inner:
            pointer_cells = {}
            for address in inner.values():
                found = ram_cells(address)
                if found is None or found[1]:
                    return
                pointer_cells.update(found[0])
            for written in self.writes(pointer_cells):
                replacements = {}
                for symbol, address in inner.items():
                    a = values.substitute_symbols(address, written).masked(16)
                    if not a.is_const:
                        break
                    replacements[symbol] = self.evaluator.read_constant(a.const, {})
                else:
                    self.resolve(values.substitute_symbols(value, replacements), depth + 1, constants, tables)
            return
        if not cells:
            return
        for written in self.writes(cells):
            self.resolve(values.substitute_symbols(value, written), depth + 1, constants, tables)

    def store_index(self):
        """RAM offset -> the stores that may write it."""
        index = {}
        for place, instruction in self.result.instructions.items():
            if instruction.mnemonic not in STORES:
                continue
            if not self.run([place]):
                continue
            for a in self.evaluator.addresses.values():
                offset = values.wram(a)
                if offset is not None:
                    index.setdefault(offset, set()).add(place)
        return index

    def writes(self, cells):
        """For each window that writes all the cells ({symbol: RAM offset}), {symbol: what it writes}; what a
        window writes from the registers it starts with is taken from each way into it."""
        if self.stores is None:
            saved, self.budget = self.budget, 10 ** 9
            self.stores = self.store_index()
            self.budget = saved
        writers = set()
        for offset in cells.values():
            writers |= self.stores.get(offset, set())
        for store in sorted(writers)[:MAX_WRITERS]:
            chain, at_entry = window(self.result, self.preds, self.entries, store)
            if not self.run(chain):
                continue
            written = {}
            for key, address in self.evaluator.addresses.items():
                offset = values.wram(address)
                if offset is not None and address.is_const:
                    written[offset] = self.evaluator.memory[key]
            if not all(offset in written for offset in cells.values()):
                continue
            found = {s: written[o] for s, o in cells.items()}
            if any(k[0] in ("A", "X", "Y") for v in found.values() for k in v.terms):
                yield from self.from_sources(found, chain, at_entry)
            else:
                yield found

    def from_sources(self, found, chain, at_entry):
        """What a window wrote from the registers it starts with, with them taken from each path into where it
        starts: at a routine's entry, the calls to it and the jumps into it."""
        if self.callers is None:
            self.callers = call_sites(self.context.cart, self.result)
        sources = set(self.preds.get(chain[0], ()))
        if at_entry:
            sources |= set(self.callers.get(chain[0], ()))
        for source in sorted(sources)[:MAX_WRITERS]:
            source_chain, _ = window(self.result, self.preds, self.entries, source)
            if not self.run(source_chain):
                continue
            replacements = {}
            for number, name in enumerate(("A", "X", "Y")):
                replacements.update(values.register_bytes(name, self.evaluator.regs[number]))
            yield {s: values.substitute_symbols(v, replacements) for s, v in found.items()}


MAX_INPUTS = 8


MAX_INPUT_DEPTH = 1     # a routine's inputs: its own, and those of the switchers it calls itself


def switcher_inputs(result, before):
    """For each routine that switches banks, the work RAM bytes it and the switchers it calls read before writing
    them and pass on to a bank register or a switcher (Result.bank_reads) (at most MAX_INPUTS: its own reads first, then those of the switchers it calls, nearest first, the lowest
    addresses first among equals), with those of 'before' (a byte the caller gives drops out of what the routine
    reads: kept, the rounds settle)."""
    calls = {}
    for key, callees in result.calls.items():
        calls.setdefault(key[0], set()).update(callees)
    inputs = {}
    for routine in result.switchers:
        depth = {routine: 0}
        pending = [routine]
        rank = {}
        while pending:
            current = pending.pop(0)
            for address in result.ram_reads.get(current, set()) & result.bank_reads.get(current, set()):
                rank[address] = min(rank.get(address, depth[current]), depth[current])
            for callee in calls.get(current, ()):
                if callee in result.switchers and callee not in depth and depth[current] < MAX_INPUT_DEPTH:
                    depth[callee] = depth[current] + 1
                    pending.append(callee)
        for address in before.get(routine, ()):
            rank.setdefault(address, len(depth))
        if rank:
            chosen = sorted(rank, key=lambda a: (rank[a], a))[:MAX_INPUTS]
            inputs[routine] = tuple(sorted(chosen))
    for routine, kept in before.items():
        inputs.setdefault(routine, kept)
    return inputs


def interrupted_banks(cart, result):
    """The Banks an interrupt handler is entered with: the interrupted code's, of which only what holds under every
    setting the program's code runs with is known. A window that holds one bank wherever the code knows it (MMC3's
    $8000 when the program never leaves its PRG mode) is given by a register's value that maps it there and maps
    no other window to a bank the code does not always have (the lowest such value: the bank select's mode with
    no PRG register chosen); the other registers are unknown."""
    observed = {banks for found in result.banks.values() for banks in found}
    unknown = tuple(None for _ in cart.reset_banks)
    if not observed or not unknown:
        return None
    stable = {}
    for banks in observed:
        for window, bank in enumerate(cart.windows(banks)):
            if bank is not None:
                stable.setdefault(window, set()).add(bank)
    stable = {window: next(iter(b)) for window, b in stable.items() if len(b) == 1}

    def known(banks):
        windows = cart.windows(banks)
        if any(bank is not None and stable.get(window) != bank for window, bank in enumerate(windows)):
            return -1
        return sum(bank is not None for bank in windows)

    chosen = unknown
    for component in range(len(unknown)):
        numbers = sorted({banks[component] for banks in observed if is_number(banks[component])})
        for number in numbers:
            trial = chosen[:component] + (number,) + chosen[component + 1:]
            if known(trial) > known(chosen):
                chosen = trial
                break
    return None if chosen == unknown else chosen


MAX_TABLE = 32
MAX_REACH = 400


class Prober:
    """probe.py's runs for one cartridge: the work RAM its start sets (under the reset Banks) and the lifted
    instructions, kept between rounds."""

    def __init__(self, cart):
        self.cart = cart
        self.lifters = {}
        self.ram = None
        self.budget = probe.Budget()

    def start(self, result):
        """The work RAM the reset code sets the same under different made-up bytes (probe.start_ram): what the
        probes read there, the rest made up (and all of the runs must agree)."""
        if self.ram is None:
            banks = cart_reset_banks(self.cart)
            self.ram = probe.start_ram(self.cart, banks, self.cart.vector("reset"))
        return self.ram


def cart_reset_banks(cart):
    banks = cart.reset_banks
    return banks() if callable(banks) else banks


def pulls_stack(cart, result, entry, banks, cache, open_jumps):
    """Whether the code a routine runs (and the routines it calls) has a routine that pulls more from the stack
    than it pushes or reads the stack (TSX): one that may move its return address; or reaches a jump through
    memory whose targets the analysis does not settle ('open_jumps'): an address its caller may have passed."""
    if entry in cache:
        return cache[entry]
    cache[entry] = False
    routines, seen = [entry], set()
    while routines and len(seen) < MAX_REACH:
        routine = routines.pop()
        balance, work = 0, [routine]
        while work and len(seen) < MAX_REACH:
            place = work.pop()
            if place in seen:
                continue
            seen.add(place)
            instruction = result.instructions.get(place)
            if instruction is None:
                continue
            if instruction.mnemonic == "tsx" or place in open_jumps:
                cache[entry] = True
                return True
            balance += {"pla": 1, "plp": 1, "pha": -1, "php": -1}.get(instruction.mnemonic, 0)
            if instruction.flow == dis.FLOW_CALL and instruction.target is not None:
                target = cart.place(banks, instruction.target)
                if target is not None:
                    routines.append(target)
            if instruction.flow != dis.FLOW_RETURN:
                work += [p for p in result.successors.get(place, ()) if p != place]
        if balance > 0:
            cache[entry] = True
            return True
    return False


MAX_WAY = 16


def way_start(result, preds, place):
    """Where the straight-line way to the call at 'place' starts (one predecessor each, the calls on it included,
    after the call before of the same routine), at most MAX_WAY instructions back: the code that sets up what
    the call passes."""
    current = place
    callee = result.instructions[place].target
    for _ in range(MAX_WAY):
        before = preds.get(current, ())
        if len(before) != 1:
            break
        (previous,) = before
        instruction = result.instructions.get(previous)
        if previous >> 16 != place >> 16 or instruction is None or \
                (instruction.flow == dis.FLOW_CALL and instruction.target == callee):
            break
        current = previous
    return current


def return_skips(cart, result, found, prober):
    """The calls whose routine returns past the bytes after them (probe.return_skip): {call place: bytes}, and
    the indirect jumps those runs all took: {jump place: {(target address, Banks mapped then)}}."""
    skips, cache, jumps = {}, {}, {}
    preds = predecessors(result)
    routines = {key[0] for key in result.functions}
    # (a table call's own jump is not one: each call's table, read where the call is, gives its targets)
    open_jumps = {jump for jump in result.indirect
                  if (jump not in found.dispatch or jump in result.guessed
                      or found.kinds.get(jump) in ("passed address", "probed"))
                  and found.kinds.get(jump) != "table call"}
    for place, instruction in result.instructions.items():
        if instruction.target is None or not (instruction.mnemonic == "jsr" or instruction.opcode == 0x4C):
            continue
        for banks in sorted(result.banks.get(place, ()), key=repr):
            key = (place, banks)
            if key not in found.probed:
                target = cart.place(banks, instruction.target)
                skip = None
                answer = (None, frozenset())
                tail = instruction.mnemonic != "jsr"      # (a JMP to a routine: a call it returns from for its caller)
                if target is not None and (not tail or target in routines) and \
                        pulls_stack(cart, result, target, banks, cache, open_jumps):
                    ram = probe.with_shadows(cart, banks, prober.start(result), found.shadows)
                    answer = probe.return_skip(cart, banks, place & 0xFFFF, prober.lifters, ram,
                                               prober.budget, way_start(result, preds, place) & 0xFFFF)
                found.probed[key] = answer
    # (a call of a routine that returns past bytes after another call, whose runs from the way there do not agree
    # (it reads a status bit the runs made up): probed again from the call itself, for the skip only)
    skippers = {cart.place(banks, result.instructions[place].target) for (place, banks), (skip, _) in found.probed.items()
                if skip}
    for key, (skip, taken) in list(found.probed.items()):
        place, banks = key
        instruction = result.instructions.get(place)
        if skip is not None or key in found.retried or instruction is None or instruction.mnemonic != "jsr" or \
                cart.place(banks, instruction.target) not in skippers:
            continue
        found.retried.add(key)
        ram = probe.with_shadows(cart, banks, prober.start(result), found.shadows)
        again, _ = probe.return_skip(cart, banks, place & 0xFFFF, prober.lifters, ram, prober.budget, None)
        if again:
            found.probed[key] = (again, taken)
    for place, instruction in result.instructions.items():
        if instruction.target is None or not (instruction.mnemonic == "jsr" or instruction.opcode == 0x4C):
            continue
        for banks in sorted(result.banks.get(place, ()), key=repr):
            key = (place, banks)
            skip, taken = found.probed[key]
            if skip and instruction.mnemonic == "jsr":
                skips[place] = skip
            for jump_place, target, banks_then in taken:
                # (only a jump the analysis leaves open, to a place that reads as code: elsewhere what the runs
                # made up may have chosen an entry the game never does there)
                if jump_place in open_jumps and target >= 0x8000 and \
                        analysis.plausible_code(cartridge_module.View(cart, banks_then), target):
                    jumps.setdefault(jump_place, set()).add((target, banks_then))
    return skips, jumps


def table_bases(result):
    """The places of the ROM tables the code reads with an index (by the bank of the code that reads them)."""
    bases = set()
    for place, instruction in result.instructions.items():
        operand = instruction.operand
        if operand is not None and operand.mode in ("absolute_x", "absolute_y") and operand.value >= 0x8000:
            bases.add((place & ~0xFFFF) | operand.value)
    return bases


def table_values(cart, result, address, bases):
    """The bytes of the ROM tables code stores in RAM byte 'address' a byte of, read with an index it does not
    know (Result.table_stored): a bank number a game keeps per level or per world. A table ends where the next
    table the code reads with an index starts (tables laid out one after another), at most MAX_TABLE bytes on;
    only a table whose every byte is a bank number of the cartridge counts (a table of banks)."""
    places = result.table_stored.get(address)
    if not places:
        return ()
    found = set()
    for place in places:
        end = next_start({b for b in bases if b >> 16 == place >> 16}, place)
        if end is None or end - place > MAX_TABLE:
            continue
        bank, offset = place >> 16, place & (cart.unit - 1)
        if offset + (end - place) > cart.unit:
            continue
        table = cart.prg[bank * cart.unit + offset:bank * cart.unit + offset + (end - place)]
        if all(byte < cart.banks for byte in table):
            found |= set(table)
    return found


def is_number(value):
    return isinstance(value, int) and not isinstance(value, bool)


def discover(cart, max_rounds=64, labels=frozenset(), data=frozenset(), unofficial=False, log=None):
    evaluator = values.Evaluator(cart)
    found = Discovery(None)
    tried = {}
    jump_tables = {}        # jump place -> the places of the table entries its resolution read
    settled = False
    settled_targets = {}
    seen_bank_free, seen_register_free = [], []

    def again(jump, targets):
        """Takes a jump's targets: added to those it had, or once settled, in their place; whether they changed."""
        before = set(found.dispatch.get(jump, ()))
        after = set(targets) if settled else before | set(targets)
        after |= found.probed_jumps.get(jump, set())       # (taken by every probe run: always kept)
        if settled:
            # (targets that come back to a set they had once settled: the rounds alternate between the code each
            # set finds; all of them are kept, so that the rounds end)
            seen = settled_targets.setdefault(jump, [])
            if frozenset(after) in seen:
                after = set().union(*seen) | after
            seen.append(frozenset(after))
        if after == before:
            return False
        found.dispatch[jump] = sorted(after, key=repr)
        return True

    prober = Prober(cart)
    ram_vectors = {cart.vector(name) for name in ("nmi", "irq") if (cart.vector(name) or 0x8000) < 0x2000}
    known_code = None
    register_free = None
    bank_free_entries = None

    for found.rounds in range(1, max_rounds + 1):
        result = analysis.analyze(cart, dispatch=found.dispatch, table_calls=found.table_calls,
                                  switchers=found.switchers, shadows=found.shadows, labels=labels, data=data,
                                  unofficial=unofficial, taken=frozenset(found.taken), inputs=found.inputs,
                                  shadow_values=found.shadow_values, carried=found.carried,
                                  read_as_data=found.read_as_data, interrupt_banks=found.interrupt_banks,
                                  known_code=known_code, register_free=register_free,
                                  bank_free=bank_free_entries, ram_bytes=found.ram_bytes, skips=found.skips,
                                  probed_banks=found.probed_banks)
        found.result = result
        context = Context(cart, result, found.starts)
        # (every round's: a guess it rules out stays out, so that the rounds settle)
        known_code = tuple(frozenset(before) | frozenset(now) for before, now in
                           zip(known_code or ((), (), ()), ({key[0] for key in result.functions} -
                                                            {t for g in result.guessed.values() for t in g},
                                                            context.code.inside, context.code.starts)))
        preds = predecessors(result)
        entries = {key[0] for key in result.functions}
        changed = False
        reasons = []
        # (a set that comes back to one it was: the rounds alternate; the routines in all of them are kept, the
        # fewest, so that the rounds end)
        free_banks = frozenset(bank_free(cart, result, found.table_calls, found.dispatch))
        if free_banks in seen_bank_free:
            free_banks = frozenset.intersection(*seen_bank_free, free_banks)
        seen_bank_free.append(free_banks)
        if free_banks != bank_free_entries and not settled:
            bank_free_entries = free_banks
            changed = True
            reasons.append("routines by bank")
        free = frozenset(result.switchers - result.register_dependent)
        if free in seen_register_free:
            free = frozenset.intersection(*seen_register_free, free)
        seen_register_free.append(free)
        if free != register_free and not settled:
            register_free = free
            changed = True
            reasons.append("switchers by register")
        if result.switchers - found.switchers:
            found.switchers |= result.switchers
            changed = True
            reasons.append("switchers")
        written_by_switchers = set()
        for key, body in result.bodies.items():
            if key[0] in result.switchers:
                for place, _ in body:
                    instruction = result.instructions.get(place)
                    if instruction is not None and instruction.mnemonic in STORES and \
                            instruction.operand.mode in ("zero_page", "absolute") and instruction.operand.value < 0x2000:
                        written_by_switchers.add(instruction.operand.value & 0x7FF)
        inputs = switcher_inputs(result, found.inputs)
        passed = {a for key, reads in result.bank_reads.items() if key in result.switchers for a in reads}
        carried = frozenset(a for a in passed if a in written_by_switchers and a in result.bank_saves) | found.carried | frozenset(found.shadows) | frozenset(result.shadows)
        if carried != found.carried:
            found.carried = carried
            reasons.append("carried")
            changed = True
        if inputs != found.inputs:
            found.inputs = inputs
            changed = True
            reasons.append("inputs")
        if result.always_taken - found.taken:
            found.taken |= result.always_taken
            changed = True
            reasons.append("taken")
        bases = table_bases(result) if any(a in result.table_stored for a in result.shadows) else set()
        values_now = {address: frozenset(result.stored.get(address, ()))
                      | frozenset(table_values(cart, result, address, bases))
                      | found.shadow_values.get(address, frozenset())
                      for address in result.shadows}
        values_now = {a: v for a, v in values_now.items() if v}
        if values_now != found.shadow_values:
            found.shadow_values = values_now
            reasons.append("shadow values")
            changed = True
        skips, probed_jumps = return_skips(cart, result, found, prober)
        if skips != found.skips and not settled:
            found.skips = skips
            changed = True
            reasons.append("inline arguments")
        for jump, taken in sorted(probed_jumps.items()):
            if set(taken) - found.probed_banks.get(jump, set()):
                found.probed_banks[jump] = found.probed_banks.get(jump, set()) | set(taken)
                changed = True
                reasons.append("probed banks")
            targets = {(target, None) for target, _ in taken}
            if jump not in result.instructions or targets <= found.probed_jumps.get(jump, set()):
                continue
            found.probed_jumps[jump] = found.probed_jumps.get(jump, set()) | targets
            if again(jump, sorted(targets)):
                found.kinds.setdefault(jump, "probed")
                found.unresolved.pop(jump, None)
                changed = True
                reasons.append("probed jumps")
        # (the bytes of the code a jump into RAM may run: from its target on, for built_entry)
        near_code = set()
        for target in set(result.external.values()) | set(ram_vectors):
            near_code.update(((target & 0x7FF) + i) & 0x7FF for i in range(3 * analysis.MAX_BUILT))
        ram_bytes = {address & 0x7FF: next(iter(numbers)) for address, numbers in result.stored.items()
                     if address < 0x2000 and len(numbers) == 1 and (address & 0x7FF) in near_code}
        if ram_bytes != found.ram_bytes and not settled:
            found.ram_bytes = ram_bytes
            changed = True
            reasons.append("RAM bytes")
        if any(found.shadows.get(ram) != register for ram, register in result.shadows.items()):
            found.shadows.update(result.shadows)
            changed = True
            reasons.append("shadows")
        writers = Writers(context, evaluator, preds, entries)
        candidates = list(result.indirect)
        candidates += [a for a, i in result.instructions.items() if i.mnemonic in ("rts", "rti")]
        for jump in sorted(candidates):
            paths = windows(result, preds, entries, jump)
            banks_set = sorted(result.banks.get(jump, ()), key=repr)
            signature = (tuple(tuple(chain) for chain, _ in paths), len(context.code), tuple(banks_set),
                         len(found.starts))
            if tried.get(jump) == signature:
                continue
            tried[jump] = signature
            context.tables_read = jump_tables[jump] = set()
            instruction = result.instructions[jump]
            returning = instruction.flow == dis.FLOW_RETURN
            if returning:
                paths = [(chain, at_entry) for chain, at_entry in paths
                         if any(result.instructions[a].mnemonic in PUSHES for a in chain[:-1])]
                if not paths:
                    continue
            stacked = False
            for through_calls in (False, True):
                if through_calls:
                    # (a target pulled from bytes the code pushed before a call: read again from before it)
                    if targets or returning or not stacked:
                        break
                    paths = windows(result, preds, entries, jump, through_calls=True)
                under_any = len(banks_set) == 1 or cart.mapper == cartridge_module.NROM
                targets, kinds, why = [], set(), None
                for banks in banks_set:
                    tag = None if under_any else banks
                    for chain, at_entry in paths:
                        try:
                            target = evaluator.run(context.view_of(banks), chain, at_entry)
                        except Exception as error:      # noqa: BLE001 (a window the lift cannot take: unresolved)
                            why = f"lift: {error}"
                            continue
                        if isinstance(target, values.Lin) and values.pointer_of_table(target) is not None:
                            nested = table_of_tables(context, banks, target, at_entry, evaluator.bounds, writers)
                            if nested:
                                targets += [(t, tag) for t in nested]
                                kinds.add("table of tables")
                            else:
                                why = f"table of tables {target!r}"
                            continue
                        d = values.classify_any(target, at_entry)
                        stacked = stacked or "('S', 'lo')" in repr(target)
                        if d is None:
                            if not isinstance(target, values.Lin) or returning:
                                why = f"target {target!r}"
                                continue
                            read = writers.targets(target, banks)
                            if read:
                                targets += [(t, tag) for t in read]
                                kinds.add("RAM pointer")
                                continue
                            if at_entry:
                                read = [t for t in register_targets(cart, result, preds, entries, chain[0], target)
                                        if t >= 0x8000]
                                if read:
                                    targets += [(t, tag) for t in read]
                                    kinds.add("passed address")
                                    continue
                            why = f"target {target!r}"
                            continue
                        if d.inline and d.table is not None:
                            routine = chain[0]
                            if routine not in found.table_calls:
                                found.table_calls[routine] = TableCallReader(
                                    cart, found, d, sorted(result.banks.get(routine, ()), key=repr))
                                found.kinds[jump] = "table call"
                                found.unresolved.pop(jump, None)
                                changed = True
                                reasons.append("table call")
                            kinds.add("table call")
                            continue
                        if d.table is None:
                            read = [t & 0xFFFF for t in d.targets]
                            kind = "constant"
                        else:
                            read = read_dispatch(context, banks, d)
                            kind = "table"
                            if not read:
                                read = read_rebased(context, banks, d, chain)
                            if not read and not returning:
                                read = writers.targets(target, banks)
                                kind = "RAM pointer"
                        read = [t for t in read if context.plausible(banks, t)]
                        if read:
                            targets += [(t, tag) for t in read]
                            kinds.add(kind)
                        else:
                            why = f"{kind}: no target read"
            if targets and again(jump, targets):
                found.kinds[jump] = "/".join(sorted(kinds))
                found.unresolved.pop(jump, None)
                changed = True
                reasons.append("dispatch")
            elif not targets and not returning and "table call" not in kinds and why:
                found.unresolved[jump] = why
        interrupted = interrupted_banks(cart, result)
        if interrupted != found.interrupt_banks and not settled:
            found.interrupt_banks = interrupted
            changed = True
            reasons.append("interrupt banks")
        # (the tables read by this round's code alone: a table that code no longer found read is not one)
        tables_read = frozenset(result.data_reads.union(*(jump_tables.get(j, ()) for j in candidates)))
        if tables_read != found.read_as_data and not settled:
            found.read_as_data = tables_read
            changed = True
            reasons.append("tables read")
        if context.found_starts - found.starts:
            found.starts = found.starts | context.found_starts
            changed = True
            reasons.append("table starts")
        if log:
            log(f"round {found.rounds}: {len(result.instructions)} instructions, {len(found.dispatch)} jumps "
                f"resolved, {len(found.table_calls)} table calls, {len(found.unresolved)} unresolved; changed: "
                f"{', '.join(sorted(set(reasons))) or 'nothing'}")
        if not changed and settled:
            break
        if not changed:
            settled = True
            for jump, kind in found.kinds.items():
                if "table" in kind or "RAM pointer" in kind:
                    tried.pop(jump, None)
    # (jumps and branches of code a later round no longer found are no longer the program's)
    found.unresolved = {jump: why for jump, why in found.unresolved.items() if jump in found.result.instructions}
    found.taken = {branch for branch in found.taken if branch in found.result.instructions}
    return found
