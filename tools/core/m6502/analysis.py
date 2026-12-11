"""
Name:        analysis.py
Description: static analysis of an NES program: the code reachable from its vectors, at places (bank, address),
             with the board's bank registers followed by value

Recursive descent from entry points (the vectors, symbols), without traces, the 65816's (w65816/analysis.py) for
the 2A03 and its cartridge's windows (m6502/cartridge.py). What decides where code is, here, is the board: the
bytes at $8000-$BFFF (UxROM) or in MMC3's switchable windows are those of the bank the code last selected. So the
state followed along every path holds the bank registers (cartridge Banks; None for a register nothing says the
value of), and every instruction is decoded, and keyed, at its place: the bank of the window it is in, and its
CPU address. Code in a switchable window is analysed once for each bank it is entered with, as a 65816 routine is
for each setting of M and X.

Values: to follow a bank switch by value, the state also holds what A, X and Y are where it is known (an
immediate, a transfer, an increment, a byte of the ROM at a known address, a byte of work RAM the path stored a
known value in), what the path pushed (PHA, PLA), the Z, N and C flags where a known value decides them, and the
bytes of work RAM it wrote. A value is a number, None (unknown) or a symbol: what a register held where its
function was entered, which says nothing of the number but stays equal to itself through transfers, pushes and
stores (so a routine that stores its argument both in RAM and in the board's register shows which byte of RAM
keeps the bank).
- A write to the board's registers (a store to $8000-$FFFF on UxROM, to $8000-$9FFF on MMC3; the board decides,
  cartridge.write) changes the Banks the path goes on with, by the value written when it is known.
- A byte of work RAM a path stores a register in, with the same register unchanged written to a bank register
  (before or after), is that register's shadow (Result.shadows; the game keeps there the bank it chose).
  Shadows found by one analysis are given to the next ('shadows'). A byte loaded from RAM whose value the path
  does not know is a symbol of its address, kept through transfers and through a table of 0, 1, 2... (a
  bus-conflict table indexed by it): written to a bank register, it makes its byte a shadow too, and the write
  goes on once for each number code stores in that byte ('shadow_values': {address: numbers}, Result.stored by
  the analysis before) where the path does not know the bank the register holds: code that puts back the bank it
  keeps there (an interrupt handler) is followed into each bank it may have kept, when they are at most
  MAX_FORKS (more, and the paths multiply past what the analysis can follow: the bank is unknown). A bank switched to for a while, and back, may
  not go through the shadow: the shadow's numbers, not the bank last selected, are what a load of it gives.
- A call is analysed once per entry state: its target and the Banks it is called with, and for the routines that
  switch banks by an argument (Result.switchers: a routine that writes a bank register or calls one that does;
  'switchers', found by the analysis before) A, X and Y too, and the bytes of work RAM it reads (Result.ram_reads;
  'inputs': {routine: addresses}, from the analysis before) where the caller's path knows them (LDA #level;
  STA level; JSR switch, which reads the level to choose the bank). It records the Banks it returns with (RTS), and the
  code after the call is followed with each of those, A, X, Y and the flags unknown, and the bytes of RAM the
  switchers read ('inputs') as the callee left them where its path knows them (a routine that saves the bank in
  RAM, read from the ROM byte each bank holds at a fixed address, for another to restore it). A routine that never returns
  (it pops its return address to read the bytes after the call as a table, or loops forever) leaves the code
  after its calls unfollowed: those bytes are usually data.
- A branch a known flag decides (LDA #0 then BEQ, CLC then BCC) is followed only where it goes: the bytes after
  an always-taken branch are often data.
- Where one place is reached with more than MAX_STATES states in one function, the values are dropped (the Banks
  kept): a loop that counts in X would otherwise be walked once per count.

A branch given in 'taken' is always taken. Stops (Result.stops): an unofficial opcode (the 2A03 runs them, but code reached by the analysis that holds one
is far more often data read as code: 'unofficial' allows them), KIL, BRK, the vectors ($FFFA-$FFFF), an
instruction whose bytes are in a window of unknown bank. A conditional branch whose fall-through runs straight
into a stop of the first kinds is taken to be always taken: the instructions between are retracted (see
retract()) and the branch given back (Result.always_taken) for the next analysis. A jump or call to a switchable window whose bank is
unknown is recorded (Result.unknown_bank), as is one into RAM (Result.external: code the game copies there).
An interrupt vector (IRQ/BRK, NMI) is an entry only if the code there reads as code up to its first jump, return
or branch (an unused vector points at whatever the ROM holds there).

Jumps through memory (JMP (abs)) and returns used as jumps (the address pushed before RTS) have no target here:
they are recorded (Result.indirect) for the discovery (m6502/discover.py) to resolve, and given back in
'dispatch' {place of the jump: [(16-bit target, Banks or None)]}, each taken where the jump runs under those
Banks (None: under any). A routine that pulls its
return address to read a table placed after each call to it (Super Mario Bros.'s JumpEngine) is given in
'table_calls' {routine place: reader(place after the call, Banks) -> [16-bit targets]}: a call to it reads the
table instead of entering the routine, and each entry is followed in the caller's function.

Banks not known (rules that take no game's name):
- Power-on: where the board's model does not show the reset vector and the code it points at in known windows
  (UNROMA's switchable window with the vectors, MMC1's outer bank), each value of each bank register that decides
  them whose bytes there point at code (likely_code) is an entry (power_on_banks).
- A jump or call into a window of unknown bank: taken into each bank a shadow of the register keeps where the
  code at the address reads as code (kept_banks; Result.guessed), and not into the middle of an instruction found
  before ('known_code'); where the mode that decides the window is not known (MMC3's PRG mode at power-on), each
  mode that maps a fixed bank there (mode_banks). A jump to another window's bank whose bytes read as no code is
  not followed (Result.implausible).
- After a call, the code after it runs in its own bank: a bank the callee left unknown for that window is the
  caller's; a callee that would return with another bank there (where the bytes differ) is not taken.
- Interrupts are entered with 'interrupt_banks' (discover.interrupted_banks), the windows every path agrees on.
- Calls of 'register_free' switchers (their bank writes take no register) are made with A, X, Y unknown, and of
  'bank_free' routines (no bank needed) with the banks unknown and the caller's back after: one analysis each.
- A conditional branch whose fall-through is the start of a table code reads ('read_as_data') is always taken.

'labels' and 'data' (places from symbols.txt) bound this as for the 65816: data places are never decoded.
"""
from collections import deque
from dataclasses import dataclass, field
from typing import NamedTuple

from . import cartridge as cart_module
from . import disassembler as dis

MAX_FORKS = 4
MAX_STATES = 6          # states one place takes in one function before its values are dropped
MAX_STACK = 8
MAX_MEMORY = 16
TRIAL = 24              # instructions an interrupt vector's code is read for


class State(NamedTuple):
    banks: tuple
    a: object = None
    x: object = None
    y: object = None
    carry: object = None
    zero: object = None
    negative: object = None
    memory: tuple = ()          # ((work RAM address, value), ...): bytes this path stored
    stack: tuple = ()           # values this function pushed (PHA; 'P' for PHP), innermost last
    written: tuple = ()         # links: ('ram', source register, RAM address) for a store, ('bank', source
                                # register, bank register) for a bank register write, while the source is unchanged

    def widened(self):
        return State(self.banks, stack=tuple(None if v != "P" else v for v in self.stack))


ENTRY = State(())


def _symbol(name, key):
    return ("entry", name, key)


def is_number(value):
    return isinstance(value, int) and not isinstance(value, bool)


class Soft(int):
    """A value read from work RAM (what the path stored there, or a shadow's bank): good to choose a bank with,
    but an interrupt may change it between the store and the load, so a branch it decides is followed both ways
    when it goes back (a loop that waits for the NMI to change the byte)."""

    def __repr__(self):
        return f"Soft({int(self)})"


class BankByte(int):
    """A byte read in a switchable window where each bank holds its own number (a game that keeps it in each
    bank's first byte reads which bank is in from it)."""


def is_ram_symbol(value):
    return isinstance(value, tuple) and len(value) == 2 and value[0] == "ram"


def soft(value):
    return Soft(value) if is_number(value) else value


def softness(*values):
    return any(isinstance(v, Soft) or (isinstance(v, tuple) and v[:1] == ("soft",)) for v in values)


def make(value, *sources):
    """A number made from 'sources': Soft when any of them is."""
    if not is_number(value):
        return value
    return Soft(value & 0xFF) if softness(*sources) else int(value) & 0xFF


def make_flag(value, *sources):
    """A flag (True, False) from 'sources': ('soft', value) when any of them is soft."""
    if value is None:
        return None
    return ("soft", bool(value)) if softness(*sources) else bool(value)


def flag_value(flag):
    return flag[1] if isinstance(flag, tuple) else flag


@dataclass
class Result:
    instructions: dict = field(default_factory=dict)   # place -> Instruction
    banks: dict = field(default_factory=dict)          # place -> set of Banks it was decoded under
    stops: dict = field(default_factory=dict)          # place -> why a path stopped there
    indirect: dict = field(default_factory=dict)       # place -> Instruction: jumps through memory
    external: dict = field(default_factory=dict)       # place -> 16-bit target in RAM (code copied there)
    unknown_bank: dict = field(default_factory=dict)   # place -> 16-bit target in a window of unknown bank
    exits: dict = field(default_factory=dict)          # function key -> set of Banks it returns with
    unreturned: dict = field(default_factory=dict)     # call place -> callee key that never returned
    functions: set = field(default_factory=set)        # (entry place, Banks, registers or None)
    tables: dict = field(default_factory=dict)         # place of a table call's table -> its 16-bit targets
    refused: dict = field(default_factory=dict)        # place -> data label it would have gone to
    came_from: dict = field(default_factory=dict)      # (place, Banks) -> the place it was first reached from
    successors: dict = field(default_factory=dict)     # place -> places that follow it in its function (a call:
                                                       # the instruction after it)
    states: dict = field(default_factory=dict)         # place -> set of State
    bodies: dict = field(default_factory=dict)         # function key -> {(place, Banks)}
    edges: dict = field(default_factory=dict)          # function key -> {(place, Banks): {(place, Banks)}}
    shadows: dict = field(default_factory=dict)        # work RAM address -> bank register it keeps
    switchers: set = field(default_factory=set)        # entry places of routines that write a bank register,
                                                       # or call one that does
    writes: dict = field(default_factory=dict)         # place of a bank register write -> set of values
    calls: dict = field(default_factory=dict)          # function key -> set of callee entry places
    stored: dict = field(default_factory=dict)         # work RAM address -> the numbers code stores there
    built: dict = field(default_factory=dict)          # ROM place code built in RAM calls or jumps to -> the
                                                       # RAM address of that code (built_entry)
    table_stored: dict = field(default_factory=dict)   # work RAM address -> places of ROM tables code stores a
                                                       # byte of there (read with an index the path does not know)
    bank_saves: set = field(default_factory=set)       # RAM bytes code stores a BankByte in
    bank_reads: dict = field(default_factory=dict)     # entry place -> RAM bytes whose value it writes to a bank
                                                       # register or passes to a switcher (in A, X or Y)
    ram_reads: dict = field(default_factory=dict)      # entry place -> work RAM bytes its code reads before
                                                       # writing them (what a bank switch may depend on)
    always_taken: set = field(default_factory=set)     # conditional branches whose fall-through is data
    retracted: dict = field(default_factory=dict)      # place -> Instruction decoded on such a fall-through
    data_reads: set = field(default_factory=set)       # places of the ROM a load reads at a constant base (LDA
                                                       # table,Y): the start of a table
    guessed: dict = field(default_factory=dict)        # jump or call place -> the places it was followed to in a
                                                       # window of unknown bank, in each bank a shadow keeps
    register_dependent: set = field(default_factory=set)  # routines that write a bank register a value made from
                                                       # a register (or unknown), or call one that does
    copies: dict = field(default_factory=dict)         # RAM address -> (ROM address, Banks) code copied it from
    copied: dict = field(default_factory=dict)         # place of a copy's code in the ROM -> RAM address it runs at
    implausible: dict = field(default_factory=dict)    # jump or call place -> the place in another bank it would
                                                       # go on at, whose bytes read as no code: not followed

    def code_bytes(self, cart):
        """The program ROM offsets the instructions found cover; .starts: those an instruction starts at;
        .inside: offset -> place, for those inside an instruction (not its first byte; BIT's operand left out,
        a skip's)."""
        covered = CodeBytes()
        covered.inside = {}
        starts = set()
        for place, instruction in self.instructions.items():
            first = cart.rom_offset(place)
            starts.add(first)
            address = place & 0xFFFF
            for i in range(instruction.length):
                # (the bytes after the first in the same window follow it in the ROM, across an 8 KB bank too; in
                # the next window, they are where the Banks it was decoded under put them)
                if address >= 0x8000 and cart.window_of(address) != cart.window_of((address + i) & 0xFFFF):
                    banks = next(iter(self.banks.get(place, ())), None)
                    following = cart.place(banks, address + i) if banks is not None else None
                    if following is None:
                        continue
                    offset = cart.rom_offset(following)
                else:
                    offset = (first + i) % len(cart.prg)
                covered.add(offset)
                if i and instruction.mnemonic != "bit":
                    covered.inside[offset] = place
        covered.starts = starts
        return covered


class CodeBytes(set):
    starts = frozenset()
    inside = {}


# The registers each instruction writes (beyond the ones _effect computes)
WRITES_A = {"lda", "pla", "txa", "tya", "and", "ora", "eor", "adc", "sbc", "anc", "asr", "arr", "ane", "lxa",
            "lax", "las", "rla", "rra", "slo", "sre", "isb"}
WRITES_X = {"ldx", "tax", "tsx", "inx", "dex", "lax", "lxa", "las", "sbx"}
WRITES_Y = {"ldy", "tay", "iny", "dey"}
KEEPS_FLAGS = {"sta", "stx", "sty", "sax", "sha", "shx", "shy", "shs", "pha", "php", "txs", "nop", "cli", "sei",
               "cld", "sed", "clv", "jmp", "jsr", "brk", "kil"}
# The branches a known flag decides: mnemonic -> (flag, value that takes the branch)
DECIDED = {"beq": ("zero", True), "bne": ("zero", False), "bcs": ("carry", True), "bcc": ("carry", False),
           "bmi": ("negative", True), "bpl": ("negative", False)}
STORES = {"sta": "a", "stx": "x", "sty": "y"}
READS = {"lda", "ldx", "ldy", "cmp", "cpx", "cpy", "adc", "sbc", "and", "ora", "eor", "lax"}


def plausible_code(view, address, unofficial=False):
    """Whether the code at 'address' (in a cartridge View) reads as code up to its first jump, return or branch:
    no unofficial opcode (unless 'unofficial'), no KIL or BRK, no byte outside the ROM or in the vectors, and
    not four bytes of $FF or $00 (a bank's unused fill)."""
    if not view.known(address) or {view.read8((address + i) & 0xFFFF) for i in range(4)} in ({0xFF}, {0x00}):
        return False
    for _ in range(TRIAL):
        if address >= 0xFFFA or not view.known(address):
            return False
        instruction = dis.decode(view, address)
        if instruction.mnemonic in ("kil", "brk") or not (instruction.official or unofficial):
            return False
        if not all(view.known((address + i) & 0xFFFF) for i in range(instruction.length)):
            return False
        if instruction.flow != dis.FLOW_NORMAL:
            return True
        address = (address + instruction.length) & 0xFFFF
    return True


LIKELY = 64             # instructions likely_code reads


def odd_address(address):
    """An address code hardly ever names: the PPU's registers' mirrors past $2007, the open bus below the
    cartridge's space ($4020-$5FFF is a board's, but rarely), the APU's unused $4018-$401F."""
    return 0x2008 <= address < 0x4000 or 0x4018 <= address < 0x4020


def likely_code(view, address, unofficial=False, no_return=None):
    """A stricter plausible_code, for code taken in a bank no path says is there (kept_banks): up to LIKELY
    instructions from 'address', both ways of each branch, all official and in known windows, no BRK or KIL, no
    operand that names an odd address, no branch or jump into the vectors, no jump or call into the registers
    ($2000-$5FFF), no PLA or PLP of more than the way pushed (an entry pulls nothing its caller pushed: code in
    the middle of a routine). 'no_return(address)': whether a call
    to 'address' does not come back after it (a table call: the bytes after the JSR are its table)."""
    if not plausible_code(view, address, unofficial):
        return False
    seen, work, count = set(), [(address, 0)], 0
    while work and count < LIKELY:
        address, depth = work.pop()
        if address in seen:
            continue
        seen.add(address)
        if address >= 0xFFFA or not view.known(address):
            return False
        instruction = dis.decode(view, address)
        count += 1
        if instruction.mnemonic in ("pha", "php"):
            depth += 1
        elif instruction.mnemonic in ("pla", "plp"):
            depth -= 1
            if depth < 0:
                return False
        elif instruction.mnemonic in ("tsx", "txs"):
            depth = 1 << 16         # (the stack the code sets up itself: not followed)
        if instruction.mnemonic in ("kil", "brk") or not (instruction.official or unofficial):
            return False
        if not all(view.known((address + i) & 0xFFFF) for i in range(instruction.length)):
            return False
        mode, value = instruction.operand.mode, instruction.operand.value
        if value is not None and mode not in ("immediate", "relative") and odd_address(value):
            return False
        following = (address + instruction.length) & 0xFFFF
        if instruction.flow == dis.FLOW_NORMAL or instruction.flow == dis.FLOW_CALL and not (
                no_return is not None and instruction.target is not None and no_return(instruction.target & 0xFFFF)):
            work.append((following, depth))
        elif instruction.flow == dis.FLOW_BRANCH:
            work += [(following, depth), (instruction.target & 0xFFFF, depth)]
        if instruction.flow in (dis.FLOW_BRANCH, dis.FLOW_JUMP) and instruction.target is not None and \
                instruction.target >= 0x8000 and view.known(instruction.target) and \
                (instruction.target & 0xFFFF) >= 0xFFFA:
            return False
        if instruction.flow in (dis.FLOW_JUMP, dis.FLOW_CALL) and instruction.target is not None and \
                instruction.operand.mode == "absolute" and 0x2000 <= (instruction.target & 0xFFFF) < 0x6000:
            return False            # (a jump or call into the registers: data read as code)
    return True


COPY_SPAN = 0x800       # bytes after a copy's start that a jump into RAM may go to
MAX_BUILT = 32          # instructions of code built in RAM decoded (built_entry)


class Analysis:
    def __init__(self, cart, dispatch=None, table_calls=None, switchers=frozenset(), shadows=None,
                 labels=frozenset(), data=frozenset(), unofficial=False, taken=frozenset(), inputs=None,
                 shadow_values=None, carried=None, read_as_data=frozenset(), interrupt_banks=None,
                 known_code=None, register_free=None, bank_free=None, ram_bytes=None, skips=None,
                 probed_banks=None):
        self.cart = cart
        self.skips = skips or {}
        self.probed_banks = probed_banks or {}     # jump place -> {(target, Banks)} probe runs took (probe.py)
        self.ram_vectors = {cart.vector(name) & 0x7FF for name in ("nmi", "irq")
                            if cart.vector(name) is not None and cart.vector(name) < 0x2000}            # call place -> bytes after it its routine returns past (probe.py)
        # work RAM bytes the code stores one number in and no other (the round before): code built there
        self.ram_bytes = ram_bytes or {}
        self.known_code = known_code        # (entries, inside offsets, start offsets) of the code found before
        self.register_free = register_free  # switchers whose bank writes depend on no register (the round before)
        # routines whose work depends on no bank (the round before): called with the banks it does not need not
        # known, the caller's back after (bank_free, discover.py), one analysis of each for every caller
        self.bank_free = bank_free or frozenset()
        self.masked = {}                    # (call place, caller's Banks) of the calls made so -> the Banks at the call
        fields = getattr(getattr(getattr(cart, "board_model", None), "model", None), "fields", ())
        self.modes = tuple(f.mode for f in fields)
        self.interrupt_banks = interrupt_banks
        self.places = {}                    # (Banks, address) -> place (cartridge.place, kept)
        self.read_as_data = read_as_data
        self.shadow_values = shadow_values or {}
        self.exit_states = {}           # function key -> {(Banks, the carried RAM bytes it returns with)}
        # bytes of RAM routines that switch banks keep for one another (one saves the bank there, another reads
        # it back): what a call leaves in them goes on after it
        self.carried = set(carried or ())
        self.read_tables = {}
        self.forks = None
        self.inputs = inputs or {}
        self.current = None
        self.taken = taken
        self.dispatch = dispatch or {}
        self.table_calls = table_calls or {}
        self.switchers = set(switchers)
        self.labels = labels
        self.data = data
        self.unofficial = unofficial
        self.result = Result()
        self.result.shadows = dict(shadows or {})
        self.waiting = {}
        self.seen = set()
        self.counts = {}
        self.work = deque()
        self.views = {}

    # ---- memory ----

    def view(self, banks):
        view = self.views.get(banks)
        if view is None:
            view = self.views[banks] = cart_module.View(self.cart, banks)
        return view

    def place(self, banks, address):
        key = (banks, address & 0xFFFF)
        place = self.places.get(key, False)
        if place is False:
            place = self.places[key] = self.cart.place(banks, address)
        return place

    def rom_byte(self, banks, address):
        """The ROM byte at a 16-bit address under 'banks', or None (not ROM, or unknown bank)."""
        view = self.view(banks)
        return view.read8(address) if view.known(address) else None

    # ---- the worklist ----

    def push(self, place, state, key, origin=None, edge=True, origin_banks=None):
        result = self.result
        if edge and origin is not None:
            result.successors.setdefault(origin, set()).add(place)
        if origin_banks is not None and place not in self.data:
            result.edges.setdefault(key, {}).setdefault((origin, origin_banks), set()).add((place, state.banks))
        if place in self.data:
            result.refused.setdefault(origin if origin is not None else place, place)
            return
        count_key = (place, key)
        item = (place, state, key)
        if item in self.seen:
            return
        count = self.counts.get(count_key, 0)
        if count >= MAX_STATES:
            state = state.widened()
            item = (place, state, key)
            if item in self.seen:
                return
        self.counts[count_key] = count + 1
        result.came_from.setdefault((place, state.banks), origin)
        self.seen.add(item)
        self.work.append(item)

    def enter(self, place, banks, registers=None, origin=None):
        key = (place, banks, registers)
        result = self.result
        if key not in result.functions:
            result.functions.add(key)
            result.exits.setdefault(key, set())
            if registers is None:
                state = State(banks, _symbol("a", key), _symbol("x", key), _symbol("y", key))
            else:
                state = State(banks, *(v if v is not None else _symbol(n, key)
                                         for n, v in zip("axy", registers[:3])), memory=registers[3])
            self.push(place, state, key, origin, edge=False)
        return key

    # ---- entry points ----

    def plausible_entry(self, banks, address):
        return plausible_code(self.view(banks), address, self.unofficial)

    def vector_at(self, banks, name):
        """The 16-bit address vector 'name' holds under 'banks', or None (its bytes in a window of unknown bank)."""
        view = self.view(banks)
        address = cart_module.VECTORS[name]
        if not (view.known(address) and view.known(address + 1)):
            return None
        return view.read8(address) | view.read8(address + 1) << 8

    def starts_there(self, banks):
        """Whether the reset vector under 'banks' is known and points at code (likely_code) in a known window."""
        target = self.vector_at(banks, "reset")
        return target is not None and self.place(banks, target) is not None and \
            likely_code(self.view(banks), target, self.unofficial)

    def power_on_banks(self):
        """The Banks the program may start with: the board's power-on ones where they show the reset vector and
        the code it points at; else, for each bank register the board leaves unknown at power-on, each value that
        does (the window with the vectors, or the code they point at, in a bank the hardware does not fix: every
        bank holding a reset vector that points at code), one register at a time. A register whose power-on value
        the model gives but which decides the window with the vectors is tried too."""
        base = self.cart.reset_banks
        target = self.vector_at(base, "reset")
        vectors = (cart_module.VECTORS["reset"] - 0x8000) // self.cart.unit
        found, seen = [], set()
        if target is not None and self.place(base, target) is not None:
            found.append(base)
            seen.add((self.cart.windows(base)[vectors], self.place(base, target)))
        board = getattr(self.cart, "board_model", None)
        fields = getattr(getattr(board, "model", None), "fields", ())
        for i, spec in enumerate(fields):
            if spec.mode or spec.register is None:
                continue
            # (only a register that decides the window with the vectors, or with the code the vector points at: the
            # model's power-on value of one may not be the hardware's (MMC1's outer bank), so every bank holding a
            # reset vector to code)
            other = base[:i] + (None,) + base[i + 1:]
            if self.cart.windows(other)[vectors] is not None and \
                    (target is None or self.place(other, target) is not None):
                continue
            count = max(1, len(self.cart.prg) // spec.bank) if spec.bank else 256
            for value in range(min(count, 256)):
                trial = base[:i] + (value,) + base[i + 1:]
                if not self.starts_there(trial):
                    continue
                key = (self.cart.windows(trial)[vectors], self.place(trial, self.vector_at(trial, "reset")))
                if key in seen:
                    continue
                seen.add(key)
                found.append(trial)
        return found or [base]

    def vector_entries(self):
        entries = []
        for banks in self.power_on_banks():
            reset = self.vector_at(banks, "reset")
            if reset is None:
                reset = self.cart.vector("reset")
            if (reset, banks) not in entries:
                entries.append((reset, banks))
            interrupted = self.interrupt_banks if self.interrupt_banks is not None else banks
            for name in ("nmi", "irq"):
                address = self.vector_at(interrupted, name)
                if address is None:
                    address = self.vector_at(banks, name)
                if address is None:
                    address = self.cart.vector(name)
                if (address, interrupted) not in entries and self.plausible_entry(interrupted, address):
                    entries.append((address, interrupted))
        return entries

    # ---- values ----

    def load(self, state, instruction, banks):
        """The value an instruction's memory operand reads, where the state knows it."""
        mode, value = instruction.operand.mode, instruction.operand.value
        if mode == "immediate":
            return value
        address = None
        if mode in ("zero_page", "absolute"):
            address = value
        elif mode in ("absolute_x", "absolute_y", "zero_page_x", "zero_page_y"):
            index = state.x if mode.endswith("x") else state.y
            if not is_number(index):
                if is_ram_symbol(index) and mode in ("absolute_x", "absolute_y") and self.identity(banks, value):
                    return index            # (a table of 0, 1, 2...: the bus-conflict table of a bank switch)
                if mode in ("absolute_x", "absolute_y") and value >= 0x8000:
                    place = self.place(banks, value)
                    if place is not None:
                        return ("table", place)     # (a byte of the ROM table there: Result.table_stored)
                return None
            address = (value + index) & (0xFF if mode.startswith("zero") else 0xFFFF)
        if address is None:
            return None
        if address < 0x2000:
            address &= 0x7FF
            for a, v in state.memory:
                if a == address:
                    return soft(v)
            if mode in ("zero_page", "absolute") and self.current is not None:
                self.result.ram_reads.setdefault(self.current, set()).add(address)
            return ("ram", address) if mode in ("zero_page", "absolute") else None
        if address >= 0x8000:
            byte = self.rom_byte(banks, address)
            if byte is not None and mode == "absolute" and self.numbers_banks(address):
                return BankByte(byte)
            return byte
        return None

    def numbers_banks(self, address):
        """Whether 'address' is in a switchable window at an offset where every bank holds its own number."""
        if self.cart.fixed(address):
            return False
        offset = (address & 0xFFFF) & (self.cart.unit - 1)
        count = len(self.cart.prg) // self.cart.unit
        return count > 1 and all(self.cart.prg[b * self.cart.unit + offset] == b for b in range(count))

    def identity(self, banks, base):
        """Whether the ROM at 'base' holds 0, 1, 2... for each bank number (a table a bank switch writes over
        itself, so that the ROM's byte equals the value written: UxROM's bus conflict)."""
        count = min(self.cart.banks, 64)
        return all(self.rom_byte(banks, (base + i) & 0xFFFF) == i for i in range(count))

    def register_value(self, banks, register):
        return self.cart.register_value(banks, register)

    def with_register(self, banks, register, value):
        """'banks' with bank register 'register' (a shadow's) holding 'value', or None where it cannot say."""
        model = getattr(self.cart, "board_model", None)
        if model is not None and hasattr(model, "registers_by_number"):
            name = model.registers_by_number.get(register)
            if name is None:
                return None
            index = model.index[name]
            return banks[:index] + (value,) + banks[index + 1:]
        if self.cart.mapper == cart_module.UXROM and register == 0:
            return (value,)
        if self.cart.mapper == cart_module.MMC3 and register in (6, 7):
            return (banks[0], value, banks[2]) if register == 6 else (banks[0], banks[1], value)
        return None

    def add_shadow(self, ram, register):
        """RAM byte 'ram' holds what the code writes to bank register 'register' (Result.shadows): a byte that
        feeds several (one routine writing the select and the bank a caller left in RAM) keeps them all, a
        frozenset."""
        old = self.result.shadows.get(ram)
        if old is None:
            self.result.shadows[ram] = register
        elif old != register and not (isinstance(old, frozenset) and register in old):
            self.result.shadows[ram] = (old if isinstance(old, frozenset) else frozenset({old})) | {register}

    def table_call_at(self, banks):
        """For likely_code: whether a call to an address under 'banks' is a table call's (it does not return)."""
        return lambda address: self.place(banks, address) in self.table_calls

    def kept_banks(self, banks, address):
        """For a jump or call to 'address' in a window whose bank 'banks' does not know: the Banks with that window
        holding each number a shadow of its register keeps (the bank the game selects there is always one it
        stored in the shadow) where the code at the address reads as code (likely_code), and not into the middle of
        an instruction found before (Result.guessed). The C chooses among them by the bank mapped as it runs."""
        found = []
        pairs = [(shadow, register) for shadow, registers in sorted(self.result.shadows.items(), key=repr)
                 for register in (sorted(registers, key=repr) if isinstance(registers, frozenset) else (registers,))]
        for shadow, register in pairs:
            for number in sorted(self.shadow_values.get(shadow, ())):
                trial = self.with_register(banks, register, number)
                if trial is None or trial in found or self.place(trial, address) is None:
                    continue
                if self.known_code is not None:
                    entries, inside, starts = self.known_code
                    target = self.place(trial, address)
                    offset = self.cart.rom_offset(target)
                    if offset in inside:
                        continue        # (into the middle of an instruction found before)
                if likely_code(self.view(trial), address, self.unofficial, self.table_call_at(trial)):
                    found.append(trial)
        if not found:
            found = self.mode_banks(banks, address)
        return found

    def keep_running(self, before, banks, address):
        """The Banks after a write to the board that leaves the window of the code that made it (at 'address')
        unknown, where it was known before (MMC1's mode set to 32 KB with the bank not yet known): the code goes on
        in its own bank, so a register that is not known takes the first value that keeps that bank there."""
        own = self.place(before, address)
        if own is None or self.place(banks, address) is not None:
            return banks
        fields = getattr(getattr(getattr(self.cart, "board_model", None), "model", None), "fields", ())
        for i, spec in enumerate(fields):
            if banks[i] is not None or spec.mode or spec.register is None:
                continue
            count = max(1, len(self.cart.prg) // spec.bank) if spec.bank else 256
            for value in range(min(count, 256)):
                trial = banks[:i] + (value,) + banks[i + 1:]
                if self.place(trial, address) == own:
                    return trial
        return banks

    def mode_banks(self, banks, address):
        """For a jump or call to 'address' in a window that 'banks' leaves unknown because a mode register is not
        known (MMC3's PRG mode at power-on, which the hardware does not fix): each mode value that maps a fixed bank
        there, where the code at the address reads as code. A program that jumps there before it sets the mode
        relies on the one its board powers on with; the C chooses by the bank mapped as it runs."""
        board = getattr(self.cart, "board_model", None)
        fields = getattr(getattr(board, "model", None), "fields", ())
        found, seen = [], set()
        for i, spec in enumerate(fields):
            if not spec.mode or banks[i] is not None:
                continue
            for value in range(256):
                trial = banks[:i] + (value,) + banks[i + 1:]
                target = self.place(trial, address)
                if target is None or target in seen:
                    continue
                seen.add(target)
                if likely_code(self.view(trial), address, self.unofficial, self.table_call_at(trial)):
                    found.append(trial)
        return found

    def pointer(self, state, zero_page):
        """The 16-bit address a pointer in zero page holds where the path knows both its bytes, or None."""
        low, high = (self.load(state, dis.Instruction(0, 0, 2, "lda", "", dis.Operand("zero_page", (zero_page + i)
                                                                                         & 0xFF)), state.banks)
                     for i in range(2))
        return low | high << 8 if is_number(low) and is_number(high) else None

    def copy(self, state, view, address, instruction):
        """LDA (src),Y; STA (dst),Y with both pointers known: a copy of the ROM to RAM (Result.copies), the first
        time the path runs it (the code a game copies to RAM to run it there)."""
        before = dis.decode(view, (address - 2) & 0xFFFF, 0)
        if before.mnemonic != "lda" or before.operand.mode != "indirect_y" or before.length != 2:
            return
        source, destination = self.pointer(state, before.operand.value), self.pointer(state, instruction.operand.value)
        if source is None or destination is None or source < 0x8000 or destination >= 0x2000:
            return
        place = self.place(state.banks, source)
        if place is not None and destination not in self.result.copies:
            self.result.copies[destination] = (source, state.banks)

    def copied_entry(self, target, banks, origin):
        """A jump or call into RAM where code was copied from the ROM (Result.copies, within COPY_SPAN bytes of the
        copy's start): the copy's bytes in the ROM are analysed as an entry of their own (Result.copied), for the
        ROM routines they call; the jump itself stays external (the copy may be changed in RAM)."""
        for destination, (source, copy_banks) in self.result.copies.items():
            offset = target - destination
            if 0 <= offset < COPY_SPAN:
                address = (source + offset) & 0xFFFF
                place = self.place(copy_banks, address)
                if place is not None and plausible_code(self.view(copy_banks), address, self.unofficial):
                    self.result.copied[place] = target
                    self.enter(place, copy_banks, None, origin)
                return

    def built_entry(self, target, banks, origin, memory):
        """A jump or call into work RAM where the bytes are known: the path's own stores of numbers (LDA #$20,
        STA $00...: a JSR written there), else the bytes the program stores one number in (Analysis.ram_bytes).
        The instructions there are decoded until one ends the way through (a jump, a return, an unknown byte); the
        ROM routines they call or jump to are analysed as entries of their own (Result.built). The jump itself
        stays external (the C runs RAM code on the core)."""
        known = dict(self.ram_bytes)
        known.update({a: int(v) for a, v in memory if is_number(v)})

        class Bytes:
            def read8(self, address):
                return known.get(address & 0x7FF, 0xFF)

        address = target & 0x7FF
        for _ in range(MAX_BUILT):
            if address not in known:
                return
            instruction = dis.decode(Bytes(), address)
            if not all(((address + i) & 0x7FF) in known for i in range(instruction.length)) or \
                    not instruction.official or instruction.mnemonic in ("brk", "kil"):
                return
            if instruction.flow in (dis.FLOW_CALL, dis.FLOW_JUMP) and instruction.target is not None and \
                    instruction.operand.mode == "absolute" and instruction.target >= 0x8000:
                place = self.place(banks, instruction.target)
                if place is not None and plausible_code(self.view(banks), instruction.target, self.unofficial):
                    self.result.built[place] = target
                    self.enter(place, banks, None, origin)
            if instruction.flow not in (dis.FLOW_NORMAL, dis.FLOW_CALL, dis.FLOW_BRANCH):
                return
            address = (address + instruction.length) & 0x7FF

    def store_address(self, state, instruction):
        mode, value = instruction.operand.mode, instruction.operand.value
        if mode in ("zero_page", "absolute"):
            return value
        if mode in ("absolute_x", "absolute_y", "zero_page_x", "zero_page_y"):
            index = state.x if mode.endswith("x") else state.y
            if is_number(index):
                return (value + index) & (0xFF if mode.startswith("zero") else 0xFFFF)
        return None

    def register_target(self, instruction, state):
        """For a store that may reach the board's registers: (address or None, may reach). Indexed stores whose
        index is unknown reach them if their base does."""
        mode, value = instruction.operand.mode, instruction.operand.value
        if mode not in ("absolute", "absolute_x", "absolute_y"):
            return None, False
        address = self.store_address(state, instruction)
        if address is not None:
            return address, self.cart.register_write(address)
        return None, self.cart.register_write(value)

    def effect(self, instruction, state, key, place):
        """The state after a normal instruction."""
        name = instruction.mnemonic
        banks = state.banks
        a, x, y = state.a, state.x, state.y
        carry, zero, negative = state.carry, state.zero, state.negative
        memory, stack, written = state.memory, state.stack, state.written
        result_value = None         # the value the flags Z and N come from, where it is one
        flags_from = False
        known = is_number

        if name in ("lda", "ldx", "ldy"):
            v = self.load(state, instruction, banks)
            if name == "lda":
                a = v
            elif name == "ldx":
                x = v
            else:
                y = v
            result_value, flags_from = v, True
        elif name in STORES:
            v = {"a": a, "x": x, "y": y}[STORES[name]]
            address, reaches = self.register_target(instruction, state)
            if reaches:
                target_address = address if address is not None else instruction.operand.value
                rom = self.rom_byte(banks, target_address) if address is not None else None
                before = banks
                banks = self.cart.write(banks, target_address, int(v) if known(v) else None, rom)
                banks = self.keep_running(before, banks, (place + instruction.length) & 0xFFFF)
                register = self.cart.written_register(before, target_address)
                self.result.writes.setdefault(place, set()).add(int(v) if known(v) else None)
                if not known(v) and not is_ram_symbol(v):
                    self.result.register_dependent.add(key[0])
                self.result.switchers.add(key[0])
                source = STORES[name]
                if register is not None and is_ram_symbol(v) and self.current is not None:
                    self.result.bank_reads.setdefault(self.current, set()).add(v[1])
                if register is not None and is_ram_symbol(v):
                    self.add_shadow(v[1], register)
                    values = self.shadow_values.get(v[1], ())
                    # (only where the path does not know the bank in: an interrupt handler putting back the
                    # bank of the code it interrupted; elsewhere a fork per number multiplies the paths for little)
                    if values and len(values) <= MAX_FORKS and not known(v):
                        self.forks = [self.cart.write(before, target_address, number,
                                                      rom if address is not None else None)
                                      for number in sorted(values)]
                if register is None and is_ram_symbol(v) and not known(v) and \
                        self.cart.select_write(target_address):
                    # a select register set from RAM (a routine that writes the select and the bank a caller left in
                    # two bytes of RAM): a fork per number the code stores in that byte, as for a shadow
                    selector = ("select", target_address & 0xE001)
                    self.add_shadow(v[1], selector)
                    values = self.shadow_values.get(v[1], ())
                    if values and len(values) <= MAX_FORKS:
                        self.forks = [self.cart.write(before, target_address, number,
                                                      rom if address is not None else None)
                                      for number in sorted(values)]
                if register is not None:
                    for kind, link_source, ram in written:
                        if kind == "ram" and link_source == source:
                            self.add_shadow(ram, register)
                    written = written + (("bank", source, register),)
            else:
                address = self.store_address(state, instruction)
                if address is not None and address < 0x2000:
                    address &= 0x7FF
                    memory = tuple((r, h) for r, h in memory if r != address)
                    if v is not None:
                        memory = (memory + ((address, v),))[-MAX_MEMORY:]
                    if known(v):
                        self.result.stored.setdefault(address, set()).add(int(v))
                        for vector in self.ram_vectors:
                            if 0 <= address - vector < 3:     # (the handler a vector into RAM runs, written)
                                self.built_entry(vector, banks, place, memory)
                    elif isinstance(v, tuple) and len(v) == 2 and v[0] == "table":
                        self.result.table_stored.setdefault(address, set()).add(v[1])
                    if isinstance(v, BankByte):
                        self.result.bank_saves.add(address)
                    source = STORES[name]
                    for kind, link_source, register in written:
                        if kind == "bank" and link_source == source:
                            self.add_shadow(address, register)
                    written = tuple(link for link in written if not (link[0] == "ram" and link[2] == address))
                    written = written + (("ram", source, address),)
                elif address is None and instruction.operand.mode != "absolute" and \
                        instruction.operand.value < 0x2000:
                    memory = ()             # (an indexed store whose index is unknown: any byte)
        elif name in ("tax", "tay", "txa", "tya", "tsx", "txs"):
            source = {"tax": a, "tay": a, "txa": x, "tya": y, "tsx": None, "txs": x}[name]
            if name in ("tax", "tsx"):
                x = source
            elif name == "tay":
                y = source
            elif name in ("txa", "tya"):
                a = source
            if name != "txs":
                result_value, flags_from = source, True
        elif name in ("inx", "dex", "iny", "dey"):
            register = x if name[2] == "x" else y
            v = make(register + (1 if name[0] == "i" else -1), register) if known(register) else None
            if name[2] == "x":
                x = v
            else:
                y = v
            result_value, flags_from = v, True
        elif name in ("and", "ora", "eor"):
            v = self.load(state, instruction, banks)
            if known(a) and known(v):
                a = make({"and": a & v, "ora": a | v, "eor": a ^ v}[name], a, v)
            elif name == "and" and v == 0:
                a = make(0, v)
            else:
                a = None
            result_value, flags_from = a, True
        elif name in ("asl", "lsr", "rol", "ror") and instruction.operand.mode == "accumulator":
            c_in = flag_value(carry)
            if known(a) and (name in ("asl", "lsr") or c_in is not None):
                c_in = 1 if c_in else 0
                sources = (a, carry) if name in ("rol", "ror") else (a,)
                if name == "asl":
                    out, value = a & 0x80, a << 1
                elif name == "lsr":
                    out, value = a & 1, a >> 1
                elif name == "rol":
                    out, value = a & 0x80, (a << 1) | c_in
                else:
                    out, value = a & 1, (a >> 1) | (c_in << 7)
                carry, a = make_flag(out, *sources), make(value, *sources)
            else:
                a, carry = None, None
            result_value, flags_from = a, True
        elif name in ("adc", "sbc"):
            v = self.load(state, instruction, banks)
            c_in = flag_value(carry)
            if known(a) and known(v) and c_in is not None:
                if name == "adc":
                    total = a + v + (1 if c_in else 0)
                else:
                    total = a + (v ^ 0xFF) + (1 if c_in else 0)
                carry, a = make_flag(total > 0xFF, a, v, carry), make(total, a, v, carry)
            else:
                a, carry = None, None
            result_value, flags_from = a, True
        elif name in ("cmp", "cpx", "cpy"):
            register = {"cmp": a, "cpx": x, "cpy": y}[name]
            v = self.load(state, instruction, banks)
            if known(register) and known(v):
                carry = make_flag(register >= v, register, v)
                result_value, flags_from = make((register - v) & 0xFF, register, v), True
            elif register is not None and register == v and not is_ram_symbol(v):
                # (but a byte of RAM read twice: an interrupt may change it between, LDA frame; CMP frame; BEQ wait)
                carry, zero, negative = True, True, False
            else:
                carry, zero, negative = None, None, None
        elif name == "clc":
            carry = False
        elif name == "sec":
            carry = True
        elif name == "pha":
            stack = (stack + (a,))[-MAX_STACK:]
        elif name == "php":
            stack = (stack + ("P",))[-MAX_STACK:]
        elif name == "pla":
            a = stack[-1] if stack and stack[-1] != "P" else None
            stack = stack[:-1]
            result_value, flags_from = a, True
        elif name == "plp":
            stack = stack[:-1]
            carry = zero = negative = None
        elif name in ("inc", "dec") and instruction.operand.mode in ("zero_page", "absolute"):
            address = instruction.operand.value
            zero = negative = None
            if address < 0x2000:
                address &= 0x7FF
                held = dict(memory).get(address)
                memory = tuple((r, h) for r, h in memory if r != address)
                if known(held):
                    v = Soft((held + (1 if name == "inc" else -1)) & 0xFF)
                    memory = memory + ((address, v),)
                    result_value, flags_from = v, True
        else:
            if name in WRITES_A:
                a = None
            if name in WRITES_X:
                x = None
            if name in WRITES_Y:
                y = None
            if name not in KEEPS_FLAGS:
                carry = zero = negative = None
            if instruction.operand.mode in ("zero_page", "absolute", "zero_page_x", "absolute_x",
                                            "absolute_y", "zero_page_y", "indirect_x", "indirect_y") \
                    and name in ("inc", "dec", "asl", "lsr", "rol", "ror", "slo", "rla", "sre", "rra", "dcp",
                                 "isb", "sax", "sha", "shx", "shy", "shs"):
                address = self.store_address(state, instruction)
                if address is None:
                    memory = ()
                elif address < 0x2000:
                    memory = tuple((r, h) for r, h in memory if r != (address & 0x7FF))
        if written:
            changed = set()
            if name in WRITES_A or \
                    (name in ("asl", "lsr", "rol", "ror") and instruction.operand.mode == "accumulator"):
                changed.add("a")
            if name in WRITES_X:
                changed.add("x")
            if name in WRITES_Y:
                changed.add("y")
            if changed:
                written = tuple(link for link in written if link[1] not in changed)
        if flags_from:
            if known(result_value):
                zero = make_flag(result_value == 0, result_value)
                negative = make_flag(result_value & 0x80, result_value)
            else:
                zero = negative = None
        return State(banks, a, x, y, carry, zero, negative, memory, stack, written)

    # ---- the walk ----

    def run(self, entries):
        result = self.result
        for address, banks in entries:
            place = self.place(banks, address)
            if place is not None:
                self.enter(place, banks)
            elif address < 0x2000:
                self.built_entry(address, banks, None, ())      # (a vector into RAM: code the program writes)
        for routine, reader in self.table_calls.items():      # their own code, which the calls to them do not enter
            for banks in getattr(reader, "banks", ()):
                self.enter(routine, banks)

        while self.work:
            place, state, key = self.work.popleft()
            self.step(place, state, key)

        for callee, callers in self.waiting.items():
            if not result.exits[callee]:
                for _, _, _, call_place, _ in callers:
                    result.unreturned[call_place] = callee
        self.retract()
        # a routine that calls one that writes a bank register switches banks too
        callers_of = {}
        for key, callees in result.calls.items():
            for callee in callees:
                callers_of.setdefault(callee, set()).add(key[0])
        pending = list(result.switchers)
        while pending:
            routine = pending.pop()
            for caller in callers_of.get(routine, ()):
                if caller not in result.switchers:
                    result.switchers.add(caller)
                    pending.append(caller)
        pending = list(result.register_dependent)
        while pending:
            routine = pending.pop()
            for caller in callers_of.get(routine, ()):
                if caller not in result.register_dependent:
                    result.register_dependent.add(caller)
                    pending.append(caller)
        return result

    def retract(self):
        """A conditional branch whose fall-through runs straight into a stop that says data (an unofficial opcode,
        KIL, BRK) is always taken: the code checks a flag the analysis does not know (a table's bytes are never
        0). The instructions from the branch to the stop are data: taken out (Result.retracted), and the branch
        recorded (Result.always_taken) for the next analysis to follow only where it goes."""
        result = self.result
        preds = {}
        for a, following in result.successors.items():
            for b in following:
                preds.setdefault(b, set()).add(a)
        entries = {key[0] for key in result.functions}
        for stop, why in list(result.stops.items()):
            if not why.startswith(("unofficial", "kil", "brk")):
                continue
            chain = []
            current = stop
            while len(chain) < 64:
                before = preds.get(current, set())
                if len(before) != 1 or current in entries:
                    break
                (previous,) = before
                instruction = result.instructions.get(previous)
                if instruction is None:
                    break
                if instruction.flow == dis.FLOW_BRANCH:
                    if self.cart.place(next(iter(result.banks[previous])),
                                       instruction.target) != current:
                        result.always_taken.add(previous)
                        for place in chain:
                            result.retracted[place] = result.instructions.pop(place)
                    break
                if instruction.flow != dis.FLOW_NORMAL:
                    break
                chain.append(previous)
                current = previous
        if result.retracted:
            for place in result.retracted:
                result.successors.pop(place, None)
                result.banks.pop(place, None)
                result.states.pop(place, None)
            for following in result.successors.values():
                following.difference_update(result.retracted)

    def step(self, place, state, key):
        result = self.result
        self.current = key[0]
        banks = state.banks
        address = place & 0xFFFF
        view = self.view(banks)
        if address >= 0xFFFA:
            result.stops.setdefault(place, "the vectors")
            return
        instruction = dis.decode(view, address, place >> 16)
        if not all(view.known((address + i) & 0xFFFF) for i in range(instruction.length)):
            result.stops.setdefault(place, "an operand in a window of unknown bank")
            return
        if instruction.mnemonic == "kil":
            result.stops.setdefault(place, "kil")
            return
        if not instruction.official and not self.unofficial:
            result.stops.setdefault(place, f"unofficial opcode {instruction.opcode:02X}")
            return
        result.instructions.setdefault(place, instruction)
        result.banks.setdefault(place, set()).add(banks)
        result.bodies.setdefault(key, set()).add((place, banks))
        result.states.setdefault(place, set()).add(state)
        here = banks
        following_address = (address + instruction.length) & 0xFFFF
        if place in self.skips:         # (a call whose routine returns past the bytes after it: its arguments)
            following_address = (following_address + self.skips[place]) & 0xFFFF
            for i in range(self.skips[place]):
                data = self.place(banks, (address + instruction.length + i) & 0xFFFF)
                if data is not None:
                    result.data_reads.add(data)
        flow = instruction.flow
        if instruction.mnemonic == "sta" and instruction.operand.mode == "indirect_y":
            self.copy(state, view, address, instruction)
        if instruction.mnemonic in READS and instruction.operand.mode in ("absolute", "absolute_x", "absolute_y") \
                and instruction.operand.value >= 0x8000:
            read = self.place(banks, instruction.operand.value)
            if read is not None:
                result.data_reads.add(read)

        def go(target_address, new_state, call=False):
            target = self.place(new_state.banks, target_address)
            if target is None:
                if target_address < 0x8000:
                    result.external[place] = target_address
                    self.copied_entry(target_address, new_state.banks, place)
                    self.built_entry(target_address, new_state.banks, place, new_state.memory)
                    return None
                kept = [] if call else self.kept_banks(new_state.banks, target_address)
                if not kept:
                    result.unknown_bank[place] = target_address
                for banks_kept in kept:
                    result.guessed.setdefault(place, set()).add(self.place(banks_kept, target_address))
                    self.push(self.place(banks_kept, target_address), new_state._replace(banks=banks_kept), key,
                              place, origin_banks=here)
                return None
            if not call and self.cart.window_of(target_address) != self.cart.window_of(address) and \
                    not self.cart.fixed(target_address) and not self.plausible_entry(new_state.banks, target_address):
                result.implausible[place] = target          # (a bank the path cannot really be in there)
                return None
            if not call:
                self.push(target, new_state, key, place, origin_banks=here)
            return target

        if flow == dis.FLOW_NORMAL:
            self.forks = None
            after = self.effect(instruction, state, key, place)
            for banks_after in self.forks or (after.banks,):
                following = self.place(banks_after, following_address)
                if following is None:
                    result.unknown_bank[place] = following_address
                    continue
                self.push(following, after._replace(banks=banks_after), key, place, origin_banks=here)
        elif flow == dis.FLOW_BRANCH:
            decided = DECIDED.get(instruction.mnemonic)
            taken = True if place in self.taken else None
            if taken is None and self.place(banks, following_address) in self.read_as_data and \
                    self.place(banks, instruction.target) not in self.read_as_data:
                taken = True            # (the bytes after it are a table the code reads: it is always taken)
            if taken is None and decided is not None and getattr(state, decided[0]) is not None:
                value = getattr(state, decided[0])
                backward = (instruction.target & 0xFFFF) <= address
                if not (isinstance(value, tuple) and backward):
                    taken = flag_value(value) == decided[1]
            if taken is not True:
                following = self.place(banks, following_address)
                if following is not None:
                    self.push(following, state, key, place, origin_banks=here)
            if taken is not False:
                go(instruction.target, state)
        elif flow == dis.FLOW_JUMP:
            if instruction.target is None:
                result.indirect[place] = instruction
                for target, under in self.dispatch.get(place, ()):
                    if under is None or under == banks:
                        go(target, State(banks, stack=state.stack))
                for target_address, probed in sorted(self.probed_banks.get(place, ()), key=repr):
                    # (a run of the call that got here jumped there with these banks: the path's own may be a
                    # value it lost track of; the C chooses by the bank mapped as it runs)
                    trial = tuple(b if p is None else p for b, p in zip(banks, probed))
                    target = self.place(trial, target_address)
                    if target is not None and trial != banks:
                        result.guessed.setdefault(place, set()).add(target)
                        self.push(target, State(trial, stack=state.stack), key, place, origin_banks=here)
            else:
                target = self.place(banks, instruction.target)
                if target is not None and target in self.table_calls and self.pushed_return(state):
                    self.table_call(target, place, state, key, here)
                else:
                    go(instruction.target, state)
        elif flow == dis.FLOW_CALL:
            if place in self.skips:     # (it returns, past its arguments, with the banks it was called with)
                following = self.place(banks, following_address)
                if following is not None:
                    self.push(following, State(banks, stack=state.stack), key, place, origin_banks=here)
            target = self.place(banks, instruction.target)
            kept = self.kept_banks(banks, instruction.target) if target is None and instruction.target >= 0x8000 \
                else []
            if kept:
                for banks_kept in kept:
                    result.guessed.setdefault(place, set()).add(self.place(banks_kept, instruction.target))
                    self.call(place, state._replace(banks=banks_kept), key, here, following_address,
                              self.place(banks_kept, instruction.target))
                return
            if target is None:
                go(instruction.target, state, call=True)
                following = self.place(banks, following_address)
                if following is not None:
                    self.push(following, State(banks, stack=state.stack), key, place, origin_banks=here)
                return
            if self.cart.window_of(instruction.target) != self.cart.window_of(address) and \
                    not self.cart.fixed(instruction.target) and not self.plausible_entry(banks, instruction.target):
                # (a call into another window, under banks whose bytes there are no code: banks the path cannot
                # really be in there, as for a jump)
                result.implausible[place] = target
                return
            if target in self.table_calls:
                self.table_call(target, place, state, key, here, following_address)
                return
            self.call(place, state, key, here, following_address, target)
        elif flow == dis.FLOW_RETURN:
            if place in self.dispatch:          # a return used as a jump: the address it pulls was pushed before
                for target, under in self.dispatch[place]:
                    if under is None or under == banks:
                        go(target, State(banks))
                return
            if instruction.mnemonic == "rti":
                return
            # the carried bytes it leaves: their numbers, or None for those its path wrote and does not know
            touched = {link[2] for link in state.written if link[0] == "ram" and link[2] in self.carried}
            values = {a: int(v) for a, v in state.memory if a in self.carried and is_number(v)}
            kept = tuple(sorted((a, values.get(a)) for a in touched | set(values)))
            if (banks, kept) not in self.exit_states.setdefault(key, set()):
                self.exit_states[key].add((banks, kept))
                result.exits[key].add(banks)
                for following_address, after, caller, call_place, call_banks in self.waiting.get(key, ()):
                    self.after_call(following_address, self.returned(after, kept), banks, caller, call_place,
                                    call_banks)
        else:                       # brk
            result.stops.setdefault(place, instruction.mnemonic)

    def call(self, place, state, key, here, following_address, target):
        """A JSR at 'place' to the routine at 'target' (a place), under the state's Banks."""
        result = self.result
        banks = state.banks
        registers = None
        if target in self.switchers:
            for v in (state.a, state.x, state.y):
                if is_ram_symbol(v):
                    result.bank_reads.setdefault(key[0], set()).add(v[1])
            registers = tuple(v if is_number(v) else None for v in (state.a, state.x, state.y))
            if self.register_free is not None and target in self.register_free:
                registers = (None, None, None)  # (its banks depend on no register it is called with)
            known = []
            reading, self.current = self.current, None      # (not reads of the caller's)
            for address in self.inputs.get(target, ()):
                value = self.load(state, dis.Instruction(0, 0, 3, "lda", "", dis.Operand("absolute", address)),
                                  banks)
                if is_number(value):
                    known.append((address, value))
            self.current = reading
            registers += (tuple(known),)
        if target in self.bank_free and len(self.modes) == len(banks):
            masked = tuple(b if mode else None for b, mode in zip(banks, self.modes))
            if self.place(masked, target & 0xFFFF) == target:
                self.masked[(place, here)] = banks
                banks = masked
        callee = self.enter(target, banks, registers, place)
        result.calls.setdefault(key, set()).add(target)
        after = State(banks, stack=state.stack)
        self.waiting.setdefault(callee, []).append((following_address, after, key, place, here))
        after = after._replace(memory=tuple((a, v) for a, v in state.memory if a in self.carried),
                               written=state.written)
        self.waiting[callee][-1] = (following_address, after, key, place, here)
        for exit_banks, kept in self.exit_states.get(callee, ()):
            self.after_call(following_address, self.returned(after, kept), exit_banks, key, place, here)

    def same_bytes(self, place, other, count=16):
        """Whether two places' ROM holds the same 'count' bytes (code copied into each bank at one address)."""
        first, second = self.cart.rom_offset(place), self.cart.rom_offset(other)
        prg = self.cart.prg
        return all(prg[(first + i) % len(prg)] == prg[(second + i) % len(prg)] for i in range(count))

    def returned(self, after, kept):
        """The state after a call: the caller's carried bytes with what the callee left in them ('kept': a byte
        it wrote without a known number is dropped, and stays written for the caller's own exit)."""
        memory = dict(after.memory)
        written = tuple(("ram", None, link[2]) for link in after.written    # (registers changed: no links)
                        if link[0] == "ram" and link[2] in self.carried)
        for a, v in kept:
            memory.pop(a, None)
            if v is not None:
                memory[a] = Soft(v)
            written += (("ram", None, a),)
        return after._replace(memory=tuple(sorted(memory.items())), written=tuple(sorted(set(written))))

    def after_call(self, following_address, after, exit_banks, caller, call_place, call_banks):
        if (call_place, call_banks) in self.masked:
            # (a call of a routine that needs no bank: the caller's banks go on, but any register it set)
            exit_banks = tuple(c if e is None else e for e, c in
                               zip(exit_banks, self.masked[(call_place, call_banks)]))
        following = self.place(exit_banks, following_address)
        if following is None:
            # (code in a switchable window that a call returns to runs in its own bank: what the callee left
            # unknown, it put back; the registers it is known to have set stay as it set them)
            merged = tuple(c if e is None else e for e, c in zip(exit_banks, call_banks))
            if self.place(merged, following_address) is not None and \
                    self.place(merged, following_address) == self.place(call_banks, following_address):
                exit_banks, following = merged, self.place(merged, following_address)
            else:
                self.result.unknown_bank[call_place] = following_address
                return
        own = self.place(call_banks, following_address)
        if own is not None and following != own and not self.same_bytes(following, own):
            # (code that a call returns to runs in its own bank: the callee cannot really return with another
            # there, but where both banks hold the same code)
            self.result.implausible[call_place] = following
            return
        self.result.successors.setdefault(call_place, set()).add(following)
        self.push(following, after._replace(banks=exit_banks), caller, call_place, edge=False)
        self.result.edges.setdefault(caller, {}).setdefault((call_place, call_banks), set()).add(
            (following, exit_banks))

    @staticmethod
    def pushed_return(state):
        """A JMP to a table-call routine made into a call by hand: the path pushed two bytes (not checked: the
        table follows the jump)."""
        return False

    def table_call(self, routine, call_place, state, key, here, following_address=None):
        if following_address is None:
            return
        reader = self.table_calls[routine]
        start = self.place(state.banks, following_address)
        if start is None:
            return
        read = self.read_tables.get((start, state.banks))
        if read is None:            # (per Banks: an entry may point into a switchable window)
            read = self.read_tables[(start, state.banks)] = reader(start, state.banks)
            known = self.result.tables.setdefault(start, [])
            known += [t for t in read if t not in known]
        for target_address in read:
            target = self.place(state.banks, target_address)
            ways = [(target, state.banks)]
            if target is None:
                # (an entry in a window of unknown bank: into each bank a shadow keeps where it reads as code)
                ways = [(self.place(b, target_address), b) for b in self.kept_banks(state.banks, target_address)]
                if not ways:
                    self.result.unknown_bank[call_place] = target_address
                    continue
                self.result.guessed.setdefault(call_place, set()).update(t for t, _ in ways)
            for target, banks in ways:
                self.push(target, State(banks, stack=state.stack), key, start, edge=False)
                if target not in self.data:
                    self.result.edges.setdefault(key, {}).setdefault((call_place, here), set()).add(
                        (target, banks))
                self.result.successors.setdefault(call_place, set()).add(target)


def analyze(cart, entries=None, **options):
    """The Result of the analysis from 'entries' [(16-bit address, Banks)], the vectors by default."""
    analysis = Analysis(cart, **options)
    if entries is None:
        entries = analysis.vector_entries()
    return analysis.run(entries)
