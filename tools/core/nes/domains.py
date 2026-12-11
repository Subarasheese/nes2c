"""
Name:        domains.py
Description: which part of the game each function belongs to, for the folders of the C: graphics, audio, input,
             system or game

snes/domains.py for the NES. The NES says it by its hardware, the same for any game, so the functions are sorted
by what they touch:
  - graphics: the PPU's registers ($2000-$2007), the sprite DMA ($4014), and the work RAM page that DMA copies to
    OAM (the page a function writes to $4014 as a constant: the sprites the code draws there);
  - audio: the APU's registers ($4000-$4013, $4015) and a write to $4017 (the APU's frame counter), and the
    expansion sound of the boards that have one (EXPANSION_AUDIO: VRC6, VRC7, Namco 163, Sunsoft 5B, MMC5);
  - input: the pads ($4016, and a read of $4017);
  - system: a mapper's registers (its banks, its mirroring, its IRQ: the board's registers as m6502/cartridge.py
    models them, at $4020-$FFFF), and the code the CPU enters by itself (reset, NMI, IRQ);
  - game: work RAM, the game's own state.
A function that touches the PPU, the APU or the pads goes where most of those accesses are; else one that writes a
mapper's registers is system; else one whose work RAM stores go mostly to the sprite page is graphics; else game.
The code the CPU enters by itself is always system. A function that touches nothing goes where all the functions
it calls are, else where all its callers are, else to game. Names play no part.
"""
from collections import Counter

from v60 import ir

DOMAINS = ("graphics", "audio", "input", "system", "game")
OPERATIONS = {"add": lambda a, b: a + b, "sub": lambda a, b: a - b, "and": lambda a, b: a & b,
              "or": lambda a, b: a | b, "xor": lambda a, b: a ^ b, "shl": lambda a, b: a << b,
              "shr": lambda a, b: a >> b}


def folded(node, known):
    if isinstance(node, ir.Const):
        return node.value
    if isinstance(node, ir.Reg):
        return known.get(("r", node.index))
    if isinstance(node, ir.Temp):
        return known.get(("t", node.name))
    if not isinstance(node, ir.Op):
        return None
    args = [folded(arg, known) for arg in node.args]
    if any(arg is None for arg in args):
        return None
    mask = (1 << node.bits) - 1
    if node.name in ("zext", "trunc"):
        return args[0] & mask
    if node.name in OPERATIONS and len(args) == 2:
        return OPERATIONS[node.name](*args) & mask
    return None


def base(address, known):
    value = folded(address, known)
    if value is not None:
        return value
    if isinstance(address, ir.Op) and address.name == "add":
        for arg in address.args:
            value = folded(arg, known)
            if value is not None:
                return value
    return None


def accesses(function):
    """[(kind 'load' or 'store', the address's constant base, the stored constant or None)]."""
    found = []
    for block in function.blocks.values():
        known = {}
        for statement in block.statements + ([block.end] if block.end is not None else []):
            if isinstance(statement, ir.Store):
                where = base(statement.address, known)
                if where is not None:
                    found.append(("store", where & 0xFFFF, folded(statement.value, known)))
            for expression in ir.statement_expressions(statement):
                for node in ir.walk(expression):
                    if isinstance(node, ir.Load):
                        where = base(node.address, known)
                        if where is not None:
                            found.append(("load", where & 0xFFFF, None))
            if isinstance(statement, ir.SetReg):
                known[("r", statement.index)] = folded(statement.value, known)
            elif isinstance(statement, ir.SetTemp):
                known[("t", statement.temp.name)] = folded(statement.value, known)
            elif isinstance(statement, (ir.Call, ir.Effect)):
                known = {}
    return found


# the expansion sound's registers, by the iNES mapper of the boards that have one: (low, high, mask, match) ranges,
# an address in [low, high] whose bits under mask equal match
EXPANSION_AUDIO = {
    5: ((0x5000, 0x5015, 0, 0),),                                       # MMC5: two pulses and the PCM
    19: ((0x4800, 0x4FFF, 0, 0), (0xF800, 0xFFFF, 0, 0)),               # Namco 163: data port, address port
    24: ((0x9000, 0x9003, 0, 0), (0xA000, 0xA003, 0, 0), (0xB000, 0xB003, 0, 0)),     # VRC6
    26: ((0x9000, 0x9003, 0, 0), (0xA000, 0xA003, 0, 0), (0xB000, 0xB003, 0, 0)),     # VRC6 (A0, A1 swapped)
    69: ((0xC000, 0xFFFF, 0, 0),),                                      # Sunsoft 5B: register select, data
    85: ((0x9001, 0x9FFF, 0x0038, None),),                              # VRC7: $9010/$9030 (or A3's $9008/$9028)
}


def expansion_audio(address, cart):
    for low, high, mask, match in EXPANSION_AUDIO.get(getattr(cart, "mapper", None), ()):
        if low <= address <= high and (mask == 0 or (address & mask) != 0 if match is None
                                       else (address & mask) == match):
            return True
    return False


def register_domain(kind, address, cart=None):
    if 0x2000 <= address < 0x4000 or address == 0x4014:
        return "graphics"
    if 0x4000 <= address < 0x4014 or address == 0x4015 or (address == 0x4017 and kind == "store"):
        return "audio"
    if address in (0x4016, 0x4017):
        return "input"
    if address < 0x4020:
        return None
    if cart is not None and expansion_audio(address, cart):
        return "audio"
    if address >= 0x8000:
        return "system" if kind == "store" else None
    if cart is None:
        return None
    # $4020-$7FFF: the board's registers there (MMC5's, a mapper at $4100 or $6000), else its RAM
    try:
        board = cart.register_write(address)
    except Exception:                                               # noqa: BLE001 (a model without them)
        board = False
    if board or (address < 0x6000 and kind == "store"):
        return "system"
    if address < 0x6000:
        return "system"                                             # (a read of the board's status: its IRQ's)
    return None


def subsystems(functions, domains, callees, callers, roots):
    """The functions of a sound driver that touch no register themselves: those with no hardware but the APU's
    (the CPU's entries aside) that keep to the work RAM of the driver, linked by calls to the functions that write
    the APU. The driver's RAM is found by elimination: of the functions that may be part of it, one whose stores go
    mostly to bytes a function outside reads or writes (the PPU's code, the pads', the board's, the entries', or one
    taken out before) is taken out, until none is. A sound driver keeps its channels' state to itself; the game's
    logic writes the state its drawing code reads, and stays out. Changes 'domains' in place."""
    own, stores, touchers = {}, {}, {}
    for entry, function in functions.items():
        kinds, written = set(), []
        for kind, where, _ in accesses(function):
            domain = register_domain(kind, where, None)
            if domain in ("graphics", "audio", "input"):
                kinds.add(domain)
            elif where < 0x2000:
                touchers.setdefault(where & 0x7FF, set()).add(entry)
                if kind == "store":
                    written.append(where & 0x7FF)
        own[entry], stores[entry] = kinds, written
    driver = {entry for entry, domain in domains.items() if domain == "audio"}
    if not driver:
        return
    maybe = {entry for entry in functions if entry not in roots and entry not in driver
             and domains.get(entry) in (None, "game") and own[entry] <= {"audio"}}
    changed = True
    while changed:
        changed = False
        inside = maybe | driver
        for entry in sorted(maybe):
            outside = sum(1 for where in stores[entry] if not touchers[where] <= inside)
            if outside * 2 > len(stores[entry]):
                maybe.discard(entry)
                inside.discard(entry)
                changed = True
    # (linked to the functions that write the APU by calls among the driver's)
    reached, work = set(driver), list(driver)
    while work:
        entry = work.pop()
        for other in callees.get(entry, set()) | callers.get(entry, set()):
            if other in maybe and other not in reached:
                reached.add(other)
                work.append(other)
    for entry in reached - driver:
        domains[entry] = "audio"


def classify(functions, roots, mapper=True, cart=None):
    """{entry: domain} for every function of 'functions' (entry -> decompiler Function); 'roots' the functions the
    CPU enters by itself; 'mapper': whether stores to $8000-$FFFF reach a mapper; 'cart' the cartridge
    (m6502/cartridge.py; by default the one the 6502's emitter has), for the board's own registers."""
    if cart is None:
        try:
            from m6502 import emit
            cart = getattr(emit, "CART", None)
        except ImportError:
            cart = None
    pages = set()
    for function in functions.values():
        for kind, where, value in accesses(function):
            if kind == "store" and where == 0x4014 and value is not None:
                pages.add(value & 0xFF)
    domains = {}
    for entry, function in functions.items():
        counts = Counter()
        for kind, where, value in accesses(function):
            domain = register_domain(kind, where, cart)
            if domain == "system" and not mapper:
                domain = None
            if domain is not None:
                counts[domain] += 1
            elif where < 0x2000 and kind == "store":
                counts["drawn" if (where & 0x7FF) >> 8 in pages else "game"] += 1
        if entry in roots:
            domains[entry] = "system"
        elif counts:
            hardware = {domain: counts[domain] for domain in ("graphics", "audio", "input") if counts[domain]}
            if hardware:
                domains[entry] = max(hardware, key=hardware.get)
            elif counts["system"]:
                domains[entry] = "system"
            elif counts["drawn"] >= counts["game"]:
                domains[entry] = "graphics"
            else:
                domains[entry] = "game"
        else:
            domains[entry] = None
    callers = {entry: set() for entry in functions}
    callees = {entry: set() for entry in functions}
    for entry, function in functions.items():
        for block in function.blocks.values():
            for statement in block.statements + ([block.end] if block.end is not None else []):
                targets = []
                if isinstance(statement, ir.Call) and statement.slot is None:
                    targets = [statement.target] if statement.target is not None else list(statement.choices or ())
                elif isinstance(statement, ir.TailCall):
                    targets = [statement.target]
                for target in targets:
                    if target in callers and target != entry:
                        callers[target].add(entry)
                        callees[entry].add(target)
    subsystems(functions, domains, callees, callers, roots)
    for links in (callees, callers):
        changed = True
        while changed:
            changed = False
            for entry in functions:
                if domains[entry] is not None:
                    continue
                theirs = {domains[other] for other in links[entry]}
                if len(theirs) == 1 and None not in theirs:
                    domains[entry] = theirs.pop()
                    changed = True
    return {entry: domain or "game" for entry, domain in domains.items()}
