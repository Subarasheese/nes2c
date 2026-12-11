"""
Name:        probe.py
Description: what a call does with its return address and its indirect jumps, found by running it

A routine that reads bytes after the JSR that called it (its arguments, written in the code) moves its return
address past them: the code goes on after the bytes, not after the JSR. Its arithmetic is on the return address
the stack holds, often through a few helpers that pull it, adjust it and push it back, which the analysis's
straight-line evaluation does not follow; and a routine that jumps to an address its caller passed through
memory (a compiler's own stack) jumps where the analysis cannot follow the value. return_skip runs the call
instead: the JSR and what it runs, on the lifted instructions (m6502/lift.py, m6502/interpreter.py), with the
ROM the banks map (a write to the board's registers changes them, as the cartridge's model says), the work RAM
the reset code leaves the same whatever the rest holds (start_ram), and everything else (the rest of the RAM, the
registers, the PPU's and the APU's registers, a byte read anew each time) a random number of each run.

Where every run, each with its own numbers, comes back to the same place, that place does not depend on what
they made up: the routine returns there from that call. An indirect jump every run took to the same target
under the same banks is taken so (a run that stops before it returns still tells its jumps). A run that waits for
an interrupt (a loop that stores nothing and comes back the same) sees the RAM it waits on change, as the
handler would change it. A run that reads a window whose bank is not known, takes a BRK or an RTI, or runs past
MAX_STEPS stops there.
"""
import random

from . import cartridge as cartridge_module
from . import disassembler as dis
from . import interpreter
from . import lift

MAX_STEPS = 20000
MAX_LEAD = 20000        # instructions from the start of the way to the call to the call
MAX_START = 50000
MAX_SKIP = 16
WAIT = 8                # times a place comes back in the same state with nothing stored: a wait (Run.advance)
BUDGET = 6000000        # instructions all the probes of one cartridge run (Budget), past which they tell nothing
STOPPED_SEEDS = 4
SEEDS = (0x5EED1, 0xC0FFEE, 3, 4, 5, 6, 7, 8)     # (all must agree: a made-up byte the place depends on differs)


class Unknown(Exception):
    """The run went where it cannot tell anything."""


class Elsewhere(Unknown):
    """The run from the start of the way to the call did not get to the call."""


class Budget:
    """The instructions the probes of one cartridge may still run."""

    def __init__(self, steps=BUDGET):
        self.steps = steps


class Run(interpreter.Machine):
    """One run: the CPU, the Banks it has mapped and the View of them."""

    def __init__(self, cart, banks, seed, ram=None):
        self.cart, self.rng = cart, random.Random(seed)
        self.set_banks(banks)
        self.ram = ram or {}
        self.visits, self.waited, self.interrupts = {}, set(), 0
        model = getattr(getattr(cart, "board_model", None), "model", None)
        self.serial = any(isinstance(r, cartridge_module.Serial) for r in getattr(model, "registers", ()))
        registers = [self.rng.getrandbits(8) for _ in range(3)] + [0xF0, 0]
        flags = {name: self.rng.getrandbits(1) for name in lift.FLAGS}
        flags["d"] = 0
        super().__init__(registers, flags, seed, read8=self.read)

    def advance(self, pc, lifters):
        """step(), and where the code waits for an interrupt (a place it comes back to WAIT times in the same state,
        the registers and the flags, with nothing stored since): the RAM it reads in the wait changes first, as an
        interrupt handler would change it (the frame count the vertical blank's NMI adds to), so that the wait ends
        (the handler itself, run on what the runs made up, may not)."""
        state = (tuple(self.regs[:4]), tuple(sorted(self.flags.items())))
        last = self.visits.get(pc)
        count = last[1] + 1 if last is not None and last[0] == state else 0
        if count >= WAIT:
            if not self.waited:
                raise Unknown("waits on no RAM")
            for address in self.waited:
                self.written[address] = (self.byte(address) + 1) & 0xFF
            self.visits, self.waited = {}, set()
            state, count = None, 0
        self.visits[pc] = (state, count)
        result = step(self, pc, lifters)
        if any(kind == "W" for kind, _, _ in self.accesses):
            self.visits, self.waited = {}, set()
        else:
            self.waited.update(address for kind, address, _ in self.accesses
                               if kind == "R" and (address < 0x2000 or 0x6000 <= address < 0x8000))
        return result

    def set_banks(self, banks):
        self.banks = banks
        self.view = cartridge_module.View(self.cart, banks)

    def read(self, address):
        if address >= 0x8000:
            if not self.view.known(address):
                raise Unknown(f"read of ${address:04X}, bank not known")
            return self.view.read8(address)
        if 0x2000 <= address < 0x6000:
            return self.rng.getrandbits(8)      # (a register of the PPU, the APU or the board: anything, each read)
        if address < 0x2000 and (address & 0x7FF) in self.ram:
            values = self.ram[address & 0x7FF]          # (one of the numbers the start left there)
            return values[interpreter.pattern(self.seed, address) % len(values)]
        return interpreter.pattern(self.seed, address)

    def store(self, address, value):
        address &= 0xFFFF
        value &= 0xFF
        previous = self.accesses[-1] if self.accesses else None
        self.accesses.append(("W", address, value))
        if self.cart.register_write(address) and self.serial and previous is not None and previous[0] == "W" and \
                self.cart.register_write(previous[1]):
            return      # (MMC1 takes no write on the cycle after one: a read-modify-write's second one)
        if self.cart.register_write(address):
            rom = self.view.read8(address) if address >= 0x8000 and self.view.known(address) else None
            self.set_banks(self.cart.write(self.banks, address, value, rom))
        elif address < 0x2000 or 0x6000 <= address < 0x8000:
            self.written[address] = value


class _Memory:
    """Work RAM code (code a routine copied there): decoded from what the run wrote."""

    def __init__(self, machine):
        self.machine = machine

    def read8(self, address):
        return self.machine.byte(address)


def step(machine, pc, lifters):
    """Runs the instruction at 'pc': (its mnemonic, whether it is JMP (indirect), the address of the next one);
    raises Unknown. 'lifters' keeps the ROM's, by place."""
    key = None
    if pc >= 0x8000:
        key = machine.cart.place(machine.banks, pc)
        if key is None:
            raise Unknown(f"code at ${pc:04X}, bank not known")
    lifter = lifters.get(key) if key is not None else None
    if lifter is not None and lifter[0] == "rti" and not machine.interrupts:
        raise Unknown(f"rti at ${pc:04X}")
    if lifter is None:
        instruction = dis.decode(machine.view if pc >= 0x8000 else _Memory(machine), pc)
        if instruction.mnemonic in ("brk", "kil") or not instruction.official or \
                (instruction.mnemonic == "rti" and not machine.interrupts):
            raise Unknown(f"{instruction.mnemonic} at ${pc:04X}")
        lifter = (instruction.mnemonic, instruction.opcode == 0x6C, lift.lift_instruction(instruction))
        if key is not None:
            lifters[key] = lifter
    machine.accesses = []
    return lifter[0], lifter[1], machine.run(lifter[2])


def start_ram(cart, banks, reset, steps=MAX_START):
    """The work RAM the code from 'reset' leaves under two random runs of 'steps' instructions (or until one
    cannot go on): {address: (byte, ...)}, one byte where both runs left the same (what an initialization sets
    whatever the rest holds), else the bytes each left (what the runs make up there is one of them: numbers the
    code itself puts there, a bank number below 128, not any byte)."""
    runs = []
    for seed in SEEDS[:2]:
        machine = Run(cart, banks, seed)
        machine.regs[lift.S] = 0xFD
        lifters, pc = {}, reset
        try:
            for _ in range(steps):
                _, _, pc = machine.advance(pc, lifters)
        except Unknown:
            pass
        runs.append({a: v for a, v in machine.written.items() if a < 0x800})
    first, second = runs
    return {a: tuple(sorted({first[a], second[a]})) for a in first if a in second}


def register_value(cart, banks, register):
    """The value bank register 'register' (a shadow's, as Result.shadows names it) holds in 'banks', or None."""
    if not isinstance(register, int):
        return None
    model = getattr(cart, "board_model", None)
    if model is not None and hasattr(model, "registers_by_number"):
        name = model.registers_by_number.get(register)
        return banks[model.index[name]] if name is not None else None
    if cart.mapper == cartridge_module.UXROM and register == 0:
        return banks[0]
    if cart.mapper == cartridge_module.MMC3 and register in (6, 7):
        return banks[1] if register == 6 else banks[2]
    return None


def with_shadows(cart, banks, ram, shadows):
    """'ram' (start_ram's) with each shadow byte (Result.shadows: RAM address -> register) holding what its
    register holds in 'banks': the bank the game keeps there is the one mapped (an interrupt handler that puts it
    back puts back that one)."""
    ram = dict(ram or {})
    for address, registers in shadows.items():
        for register in (registers if isinstance(registers, frozenset) else (registers,)):
            value = register_value(cart, banks, register)
            if value is not None and address < 0x800:
                ram[address] = (value,)
    return ram


def run_call(cart, banks, site, seed, lifters, ram=None, budget=None, jumps=None, start=None, enough=None):
    """The 16-bit address the JSR at 'site' (16-bit, under 'banks') comes back to under random state 'seed', or
    raises Unknown. The run starts at 'start' (the straight-line code before the call that sets what it passes;
    by default the JSR). 'jumps' (a set) gets (place of the jump, target address, Banks then) for each indirect
    jump the run takes in the ROM after the call. With 'enough' (the jumps the runs before took, which did not
    return), the run stops once it has taken them all: it tells nothing more.)"""
    machine = Run(cart, banks, seed, ram)
    pc = site if start is None else start
    for _ in range(MAX_LEAD):
        if pc == site:
            break
        if budget is not None:
            if budget.steps <= 0:
                raise Unknown("budget spent")
            budget.steps -= 1
        _, _, pc = machine.advance(pc, lifters)
    if pc != site:
        raise Elsewhere("the way to the call went elsewhere")
    depth = 0 if machine.view.read8(site) == 0x20 else 1      # (a JMP to a routine: its RTS returns from here)
    for _ in range(MAX_STEPS):
        if budget is not None:
            if budget.steps <= 0:
                raise Unknown("budget spent")
            budget.steps -= 1
        before, before_banks = pc, machine.banks
        mnemonic, indirect, pc = machine.advance(pc, lifters)
        if indirect and jumps is not None:
            jumps.add((cart.place(before_banks, before), pc, machine.banks))
            if enough and jumps >= enough:
                raise Unknown("its jumps taken")
        if mnemonic == "jsr":
            depth += 1
        elif mnemonic == "rts":
            depth -= 1
            if depth == 0:
                return pc
    raise Unknown("too long")


def return_skip(cart, banks, site, lifters=None, ram=None, budget=None, start=None):
    """(How many bytes after the JSR at 'site' (a 16-bit address, under 'banks') its routine returns past: 0 after
    the JSR, None where the runs do not tell; the indirect jumps every run took, a frozenset of (jump place,
    target address, Banks then)). 'ram': work RAM bytes known (start_ram), the rest made up; 'start': where the
    runs start (None: the call itself)."""
    lifters = {} if lifters is None else lifters
    return runs_skip(cart, banks, site, lifters, ram, budget, start)


def runs_skip(cart, banks, site, lifters, ram, budget, start):
    """return_skip's runs from 'start' (None: the call itself)."""
    places, taken, stopped = set(), None, False
    for count, seed in enumerate(SEEDS):
        if stopped and count >= STOPPED_SEEDS:
            break               # (a run that does not return tells its jumps only: fewer runs do)
        jumps = set()
        try:
            try:
                places.add(run_call(cart, banks, site, seed, lifters, ram, budget, jumps, start,
                                    taken if stopped else None))
            except Elsewhere:
                start = None        # (the way loops on what the runs made up: from the call itself, then)
                jumps = set()
                places.add(run_call(cart, banks, site, seed, lifters, ram, budget, jumps, start,
                                    taken if stopped else None))
        except Unknown:
            stopped = True
        taken = jumps if taken is None else taken & jumps
        if (stopped or len(places) > 1) and not taken:
            return None, frozenset()
    skip = None
    if not stopped and len(places) == 1:
        (back,) = places
        skip = (back - (site + 3)) & 0xFFFF
        if skip > MAX_SKIP:
            skip = None
    return skip, frozenset(taken)
