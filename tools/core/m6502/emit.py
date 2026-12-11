"""
Name:        emit.py
Description: writes an NES game's 6502 functions as C, through the decompiler's writer

The decompiler's FunctionWriter does the work (decompiler/emit.py); this gives it the NES's memory and the 2A03's
effects, as w65816/emit.py does the SNES's. Memory, at its one place for all mirrors (decompile_6502.py placed()):
  - work RAM ($0000-$07FF) holds the variables, lvalues over the console's RAM (RAM8: the state stays the console's
    bytes, so it compares byte for byte with the reference), and so does cartridge RAM ($6000-$7FFF) where the board
    has it;
  - the ROM's windows that never change (NROM's, UxROM's last 16 KB, MMC3's last 8 KB) hold the tables, read
    through rom(); a switchable window is read through prg_read8(), which reads the bank mapped there now;
  - the registers of the PPU ($2000-$2007), the APU and the pads ($4000-$4017), by the names the NES's
    documentation gives them, and a mapper's, go through the bus (nes_read8, nes_write8), which catches the board
    up and takes the access's cycle; so does an address the C cannot place (a pointer's: the runtime finds what it
    reaches).
The timing model's effects (nes_block, cycles, cycles_if, branch_taken), the dummy reads that may reach a register,
the CPU's (set_i, set_d, core_call) print as calls of the runtime (nes/runtime/nes_runtime.h).
"""
import re

from decompiler import cprint
from decompiler import emit
from v60 import ir

from . import cartridge as cartridge_module
from . import roles
from .function import Map

WORK_RAM = (0x0000, 0x0800)
HARDWARE = [(0x2000, 0x2008, "PPU"), (0x4000, 0x4018, "APU")]

# the registers by the names the NES's documentation (nesdev.org) gives them, the same for every game
REGISTER_NAMES = dict(zip(range(0x2000, 0x2008), "PPUCTRL PPUMASK PPUSTATUS OAMADDR OAMDATA PPUSCROLL PPUADDR "
                                                 "PPUDATA".split()))
REGISTER_NAMES.update(zip(range(0x4000, 0x4018), (
    "SQ1_VOL SQ1_SWEEP SQ1_LO SQ1_HI SQ2_VOL SQ2_SWEEP SQ2_LO SQ2_HI TRI_LINEAR APU_UNUSED1 TRI_LO TRI_HI NOISE_VOL "
    "APU_UNUSED2 NOISE_LO NOISE_HI DMC_FREQ DMC_RAW DMC_START DMC_LEN OAMDMA SND_CHN JOY1 JOY2").split()))
MMC3_NAMES = {0x8000: "BANK_SELECT", 0x8001: "BANK_DATA", 0xA000: "MIRRORING", 0xA001: "PRG_RAM_PROTECT",
              0xC000: "IRQ_LATCH", 0xC001: "IRQ_RELOAD", 0xE000: "IRQ_DISABLE", 0xE001: "IRQ_ENABLE"}

CART = None             # the cartridge the C is written for (use_memory_map)
MAP = None


def name_registers(names, cart):
    """Gives the console's registers their names (REGISTER_NAMES, and MMC3's) where the symbols name none."""
    taken = {name for name, _ in names.hardware.values()} | {name for name, _ in names.variables.values()}
    found = dict(REGISTER_NAMES)
    if cart.mapper == cartridge_module.MMC3:
        found.update(MMC3_NAMES)
    for address, name in found.items():
        if address not in names.hardware and name not in taken:
            names.hardware[address] = (name, "u8")


def rom_areas(cart):
    """The ROM's windows that hold the same bank whatever the mapper does: their tables are constant data."""
    return tuple((start, start + cart.unit) for start in range(0x8000, 0x10000, cart.unit) if cart.fixed(start))


def use_memory_map(names, cart):
    """Makes the NES's memory the one decompiler/memory.py and decompiler/pointers.py work on."""
    global CART, MAP
    from decompiler import memory
    from decompiler import pointers
    ZERO_PAGE.clear()
    VARIABLE_STARTS.clear()
    for address, (name, kind) in sorted(names.variables.items()):
        if address < 0x100 and kind in ("u8", "s8"):
            for offset in range(names.counts.get(address, 1)):
                ZERO_PAGE.setdefault(address + offset, (name, address))
        if address < 0x800 and kind in ("u8", "s8"):
            for offset in range(names.counts.get(address, 1)):
                VARIABLE_STARTS.setdefault(address + offset, (name, address))
    CART, MAP = cart, Map(cart)
    emit.REGIONS = []
    emit.BOARD_MEMORIES = set()
    memory.WORK_RAM = WORK_RAM if not cart.wram else (0x0000, 0x8000)
    memory.ROM_AREAS = rom_areas(cart)
    memory.ADDRESS_MASK = 0xFFFF
    memory.ADDRESS_DIGITS = 4
    memory.RAM_MACRO, memory.ROM_MACRO = "RAM", "ROM"
    memory.RAM_FUNCTION, memory.ROM_FUNCTION = "ram", "rom"
    memory.LOADED_TABLES = False
    memory.COUNTED_FROM_ONE = False
    memory.NAMES_BEFORE_TABLES = 0
    memory.UNBOUNDED_READS = False
    memory.PAGED = True
    memory.PLAYER_FIELDS = None
    memory.CANONICAL = lambda address: address
    memory.ROM_NAMES_FROM = 0x8000
    memory.VARIABLES = None
    memory.HARDWARE = list(HARDWARE)
    memory.BUS_ONLY = []
    memory.BYTE_INDEXES = True
    memory.NAMED_BASES = {}
    memory.NOTES = {
        "variables": ["/* the game's variables in work RAM ($0000-$07FF)"
                      + (" and cartridge RAM ($6000-$7FFF)" if cart.wram else "") + " */"],
        "scoped": ["/* work RAM as one family of functions uses it */"],
        "tables": ["/* data in the ROM the code reads */"],
        "hardware": ["/* the console's registers (read and written through the bus) */"],
    }
    pointers.STRUCTS = dict(names.structs)
    pointers.PLAYERS = (0, 0, 0)
    pointers.VARIABLES = None
    pointers.CONTEXT_KINDS = {}
    pointers.OBJECT_REGISTERS = ()
    pointers.HANDLER_FIELD = None
    pointers.WORK_RAM = memory.WORK_RAM
    pointers.ADDRESS_MASK = 0xFFFF
    pointers.POINTER_BITS = 16
    pointers.PAGE_LINKS = False
    pointers.ROM_DATA = memory.ROM_AREAS[0] if memory.ROM_AREAS else (0, 0)
    pointers.ARRAYS = {}
    pointers.INSTANCES = {}
    pointers.VARIABLE_BLOCKS = {}
    pointers.BASE_KINDS = {}
    pointers.PAGE_LINK_KINDS = {}
    pointers.NESTED = {}
    pointers.BELOW = {}
    pointers.OWN_REGISTERS = ()
    pointers.STRUCT_FUNCTION = "ram"
    pointers.ROM_STRUCTS = set(names.rom_structs)
    pointers.RUNS = set(names.rom_structs)
    pointers.ELEMENTS = dict(names.arrays)
    pointers.RECORD_TABLES = dict(names.record_tables)
    pointers.FIELD_ARRAYS = {}
    pointers.ROM_FUNCTION = "rom"
    pointers.CONSTANTS = True
    pointers.PAGED = False
    pointers.NESTED_FAMILIES = False


def access_kind(address, write, temps=None):
    """'plain' (the C makes it: a variable, a table, a switchable window's byte) or 'bus' for an access at a
    decompiler's address (32 bits), as m6502/function.py's Map decides it at build time ('temps': the ranges of the
    function's temporaries, temp_ranges)."""
    from .function import s_offset
    if s_offset(address) is not None:
        return "plain"
    return "plain" if MAP.kind(address, temps or {}, write) == "owed" else "bus"


def temp_ranges(function):
    """{temporary: (low, high)} for the temporaries of 'function' (each is set once): what an address that reads
    one may reach, as the build saw it."""
    from .function import interval
    values = {statement.temp.name: statement.value for block in function.blocks.values()
              for statement in block.statements if isinstance(statement, ir.SetTemp)}
    ranges = {}
    for _ in range(4):
        changed = False
        for name, value in values.items():
            found = interval(value, ranges) or (0, (1 << value.bits) - 1)
            if ranges.get(name) != found:
                ranges[name] = found
                changed = True
        if not changed:
            break
    return ranges


def switchable(address, temps=None):
    """Whether a constant-based ROM read is in a window whose bank the mapper changes."""
    from .function import interval
    found = interval(address, temps or {})
    if found is None:
        return True
    low, high = found
    return low >= 0x8000 and not (CART.fixed(low & 0xFFFF) and CART.fixed(high & 0xFFFF))


ZERO_PAGE = {}      # zero page address -> (the variable's name, its first address), use_memory_map
VARIABLE_STARTS = {}    # work RAM address -> (the byte variable's name, its first address), use_memory_map


def zero_page(address, mask=0xFF):
    """(base, index) for "(base + index) & 0xFF" on a byte index, the 6502's zero page indexed read, or None; with
    mask 0x7FF, "(base + index) & 0x7FF", work RAM read past $07FF into its mirror (decompile_6502.py placed())."""
    node = address
    while isinstance(node, ir.Op) and node.name in ("zext", "trunc") and node.bits > 8:
        node = node.args[0]
    if not (isinstance(node, ir.Op) and node.name == "and" and node.args[1] == ir.Const(mask, node.bits)):
        return None
    inner = node.args[0]
    if not (isinstance(inner, ir.Op) and inner.name == "add" and isinstance(inner.args[0], ir.Const)):
        return None
    base = inner.args[0].value
    return (base, inner.args[1]) if base <= mask else None


def plain(writer, address):
    """C for a byte the C reads or writes itself (no name covers it): work RAM's (RAM8), cartridge RAM's (CRAM8),
    the fixed ROM's (ROM8). The zero page read by index, which wraps in its 256 bytes, says the variable it reads:
    ZP(Enemy_State, x), "(Enemy_State_ADDRESS + x) & 0xFF"."""
    from .function import interval
    indexed = zero_page(address)
    if indexed is not None and indexed[0] in ZERO_PAGE:
        name, start = ZERO_PAGE[indexed[0]]
        index = writer.exact(indexed[1])
        if indexed[0] != start:
            index = f"{indexed[0] - start} + {index}"
        return f"ZP({name}, {index})"
    wrapped = zero_page(address, 0x7FF)
    if wrapped is not None:
        # an index that may take it past $07FF: the 2 KB of work RAM wrap, RAM_WRAP(Enemy_X, x)
        name, start = VARIABLE_STARTS.get(wrapped[0], (None, None))
        index = writer.exact(wrapped[1])
        if name is None:
            return f"RAM8({wrapped[0]:#06x}u + {index})"
        if wrapped[0] != start:
            index = f"{wrapped[0] - start} + {index}"
        return f"RAM_WRAP({name}, {index})"
    found = interval(address, writer.address_temps)
    region = MAP.region(found[0] if found else 0, False)
    macro = {"ram": "RAM8", "cram": "CRAM8"}.get(region, "ROM8")
    return f"{macro}({writer.exact(address)})"


class NesNames(emit.Names):
    def memory(self, load):
        temps = self.writer.address_temps
        if access_kind(load.address, False, temps) == "bus":
            return f"nes_read8({self.writer.exact(load.address)})", False
        if switchable(load.address, temps):
            return f"prg_read8({self.writer.exact(load.address)})", False
        found = super().memory(load)
        if found is not None:
            return found
        return plain(self.writer, load.address), False


HELPERS = {"i_flag": "interrupts_disabled", "d_flag": "decimal_flag"}


class NesPrinter(emit.Printer):
    def __init__(self, writer):
        super().__init__(writer)
        self.names = NesNames(writer)

    COUNTERS = re.compile(r"(?:i|j|k|count|index|offset)(?:_\d+)?")

    def emit(self, node):
        if isinstance(node, ir.Const) and id(node) in getattr(self, "_decimal", ()):
            return cprint.Value(f"{node.value}u", cprint.PRIMARY, True, "u32")
        return super().emit(node)

    def counted(self, node):
        """Whether 'node' is a variable that counts or indexes (roles.py's names: i, count, offset...)."""
        while isinstance(node, ir.Op) and node.name in ("zext", "trunc"):
            node = node.args[0]
        if not isinstance(node, ir.Reg):
            return False
        try:
            name = self.names.register_node(node)[0]
        except Exception:                                               # noqa: BLE001 (no name: not a counter)
            return False
        return bool(self.COUNTERS.fullmatch(name))

    def operator(self, node):
        # counts in decimal: a step or a bound of a variable that counts or indexes ("i < 16u", "offset += 4u");
        # masks, addresses and the game's values stay in hex
        if node.name in ("add", "sub", "eq", "ne", "ult", "ule") and len(node.args) == 2 \
                and not getattr(self, "in_address", False):
            for mine, other in (node.args, node.args[::-1]):
                if isinstance(other, ir.Const) and other.value < 0x80 and self.counted(mine):
                    self.__dict__.setdefault("_decimal", set()).add(id(other))
        # a 16-bit value of two bytes: WORD(high, low) (m6502/readable.py's words_for_sums)
        if node.name == "or" and node.bits == 16 and len(node.args) == 2:
            shifted, low = node.args
            if isinstance(shifted, ir.Op) and shifted.name == "shl" and shifted.args[1] == ir.Const(8, 8) \
                    and isinstance(shifted.args[0], ir.Op) and shifted.args[0].name == "zext" \
                    and shifted.args[0].args[0].bits == 8 and isinstance(low, ir.Op) and low.name == "zext" \
                    and low.args[0].bits == 8:
                return cprint.Value(f"WORD({self.exact(shifted.args[0].args[0]).text}, {self.exact(low.args[0]).text})",
                                    cprint.PRIMARY, True, "int")
        # a test that is false: the opposite test ("i < 7u", not "i >= 7u == 0u")
        if node.name in ("eq", "ne") and node.args[1] == ir.Const(0, 1) and isinstance(node.args[0], ir.Op) \
                and node.args[0].name in ("ult", "ule") and node.args[0].bits == 1:
            inner = node.args[0]
            if node.name == "ne":
                return self.emit(inner)
            opposite = ir.Op("ule" if inner.name == "ult" else "ult", (inner.args[1], inner.args[0]), 1)
            return self.emit(opposite)
        return super().operator(node)

    def helper(self, name, args, bits):
        values = ", ".join(self.exact(arg).text for arg in args)
        if name in HELPERS:
            return cprint.Value(f"{HELPERS[name]}()", cprint.PRIMARY, True, "u32")
        if name in ("core_register", "core_flag"):
            return cprint.Value(f"{name}({args[0].value})", cprint.PRIMARY, True, "u32")
        return cprint.Value(f"{name}({values})", cprint.PRIMARY, True, "u32")


class NesWriter(emit.FunctionWriter):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.printer = NesPrinter(self)

    def passed_values(self):
        """{(id(call), register): the value it passes}, and the assignments that go into those calls: a value a
        call is the only reader of goes into its argument list ("DumpTwoSpr(0xF8u, slot)", not "a = 0xF8u;
        DumpTwoSpr(a, slot)"): a constant, or a value without effects set right before the call."""
        if getattr(self, "_passed", None) is not None and self._passed[0] is self.vars:
            return self._passed[1], self._passed[2]
        variables = self.vars
        readers = {}
        for node, reaching in variables.uses.items():
            for definition in reaching:
                readers.setdefault(definition, []).append(("node", node))
        for key, reaching in variables.implicit.items():
            for definition in reaching:
                readers.setdefault(definition, []).append(key)
        values, gone = {}, set()
        for block in self.function.blocks.values():
            for position, statement in enumerate(block.statements + [block.end]):
                if not isinstance(statement, (ir.Call, ir.TailCall)) or getattr(statement, "slot", None) is not None:
                    continue
                target = ir.function_of(statement.target) if statement.target is not None else None
                if target is None:
                    continue
                target = self.emitter.resolve(target, getattr(statement, "entry", None))[0]
                # (a tail call's: the function's own results, which it copies back after the call, read it too)
                own = {value[1] for value in self.results + ([self.returned] if self.returned else [])
                       if value[0] == "r"} if isinstance(statement, ir.TailCall) else set()
                for value in self.emitter.by_value(target):
                    if value[0] != "r" or value[1] in own:
                        continue
                    reaching = variables.implicit.get((id(statement), value[1]), frozenset())
                    if len(reaching) != 1:
                        continue
                    definition = next(iter(reaching))
                    if definition[0] != "def" or readers.get(definition) != [(id(statement), value[1])]:
                        continue
                    setter = variables.statement_of(definition[1])
                    if not isinstance(setter, ir.SetReg):
                        continue
                    if not isinstance(setter.value, ir.Const):
                        # (else only right before the call, and reading nothing the bus answers)
                        if position == 0 or block.statements[position - 1] is not setter:
                            continue
                        if any(isinstance(node, ir.Load) and access_kind(node.address, False, self.address_temps)
                               == "bus" for node in ir.walk(setter.value)) \
                                or any(isinstance(node, ir.Op) and node.name.startswith("helper:")
                                       for node in ir.walk(setter.value)):
                            continue
                    values[(id(statement), value[1])] = setter
                    gone.add(id(setter))
        self._passed = (self.vars, values, gone)
        return values, gone

    def implicit_value(self, index):
        values, _ = self.passed_values()
        setter = values.get((id(self.current), index))
        if setter is not None:
            return self.exact(setter.value)
        return super().implicit_value(index)

    def role_of(self, variables, items):
        """The name roles.py gives a web by what the code does with it, or None."""
        symbols = getattr(self.emitter, "role_symbols", None)
        if symbols is None:
            return None
        if getattr(self, "_roles", None) is None or self._roles.writer is not self:
            self._roles = roles.Roles(self, symbols, self.emitter.role_objects)
            self._counters = {}
        name = self._roles.name(variables, items, self._counters)
        return self.emitter.local_name(name) if name is not None else None

    def local_hint(self, variables, root, items):
        return self.role_of(variables, items) or super().local_hint(variables, root, items)

    def entry_hints(self):
        """The parameters' and results' names by their roles (roles.py) first, then the decompiler's."""
        found = super().entry_hints()
        variables = self.vars
        members = {}
        for item in list(variables.webs.parent):
            members.setdefault(variables.webs.find(item), []).append(item)
        returns = [block.end for block in self.function.blocks.values() if isinstance(block.end, (ir.Return, ir.TailCall))]
        result_registers = {value[1] for value in self.results if value[0] == "r"}
        if self.returned is not None and self.returned[0] == "r":
            result_registers.add(self.returned[1])
        for value in self.params + self.results:
            if value[0] != "r":
                continue
            register = value[1]
            roots = set()
            if ("entry", register) in variables.webs.parent:
                roots.add(variables.webs.find(("entry", register)))
            if register in result_registers:
                for end in returns:
                    for definition in variables.implicit.get((id(end), register), ()):
                        roots.add(variables.webs.find(definition))
            items = [item for root in roots for item in members.get(root, [root])]
            if items:
                name = self.role_of(variables, items)
                if name is not None:
                    found[register] = name
        return found

    @property
    def address_temps(self):
        if getattr(self, "_temps", None) is None or self._temps[0] is not self.function:
            self._temps = (self.function, temp_ranges(self.function))
        return self._temps[1]

    def memory(self, address, bits, key):
        if access_kind(address, False, self.address_temps) == "bus" or switchable(address, self.address_temps):
            return None
        return super().memory(address, bits, key)

    def statement(self, statement):
        if isinstance(statement, ir.SetReg) and id(statement) in self.passed_values()[1]:
            self.current = statement
            return []
        if isinstance(statement, ir.Store):
            if access_kind(statement.address, True, self.address_temps) == "plain":
                target = super().memory(statement.address, statement.bits, id(statement))
                if target is not None and target[2]:
                    return [self.assignment(target[0], statement, target[1])]
                return [self.assignment(plain(self, statement.address), statement)]
            return [f"nes_write8({self.exact(statement.address)}, {self.stored(statement.value, 8, True)});"]
        return super().statement(statement)

    def effect(self, statement):
        name, args = statement.name, statement.args
        if name == "nes_block":
            return [f"BLOCK(0x{args[0].value:06X});"]      # (its cycles and its way in: timing.c)
        if name == "no_bank":
            return [f"invalid_jump(0x{args[0].value:04X}u);"]
        if name == "cycles":
            if len(args) > 1 and args[1].value:
                return [f"cycles_writing({args[0].value}, 0x{args[1].value:X}u);"]
            return [f"cycles({args[0].value});"]
        if name == "cycles_if":
            # (always the runtime's call, crossing or not: the cycles after it are owed there)
            # (its bound is an address's: in hex)
            self.printer.in_address = True
            try:
                return [f"page_cross({self.exact(args[0])});"]
            finally:
                self.printer.in_address = False
        if name == "branch_taken":
            return ["branch_taken_far();" if args[0].value else "branch_taken();"]
        if name == "dummy_read":
            return [f"nes_dummy_read({self.exact(args[0])});"]
        if name == "dummy_read_if":
            self.printer.in_address = True
            try:
                return [f"nes_dummy_read_if({self.exact(args[0])}, {self.exact(args[1])});"]
            finally:
                self.printer.in_address = False
        if name == "set_i":
            late = len(args) > 1 and args[1].value
            return [f"set_interrupts_disabled{'_late' if late else ''}({self.exact(args[0])});"]
        if name == "set_d":
            return [f"set_decimal_flag({self.exact(args[0])});"]
        if name == "core_call":
            values = ", ".join(self.exact(arg) for arg in args[1:])
            return [f"core_call(0x{args[0].value:04X}u, {values});"]
        if name == "core_call_at":
            values = ", ".join(self.exact(arg) for arg in args[3:])
            return [f"core_call_at(0x{args[0].value & 0xFFFF:04X}u, 0x{args[1].value:04X}u, 0x{args[2].value:04X}u, "
                    f"{values});"]
        if name == "core_stack":
            return [f"core_stack(0x{args[0].value & 0xFF:02X}u);"]
        raise emit.EmitError(f"{self.function.name}: effect {name}")


COMPARE = {"eq": lambda a, b: a == b, "ne": lambda a, b: a != b, "ult": lambda a, b: a < b,
           "ule": lambda a, b: a <= b, "ugt": lambda a, b: a > b, "uge": lambda a, b: a >= b}


def constant(expression):
    """The value of an expression of constants (a page crossing of a constant index), or None."""
    from decompiler import structure
    if isinstance(expression, ir.Op) and expression.name in COMPARE:
        values = [constant(arg) for arg in expression.args]
        return None if None in values else int(COMPARE[expression.name](*values))
    return structure.evaluate(expression, lambda load: None)


class NesEmitter(emit.Emitter):
    def __init__(self, functions, signatures, names, memory_, always, layouts, context=()):
        import decompile
        super().__init__(functions, signatures, names, tuple(context), decompile.needs_return_address(functions),
                         memory_, always, lambda address: 0)
        self.layouts = layouts
        self.saved_locals = True
        self.reroll = True
        self.flow = None

    def restores_current(self, entry):
        return None, None

    def code_case(self, address):
        """A switch's case: an entry of a table call by its number (case 3:), a place by its address."""
        return str(address) if address < 0x100 else super().code_case(address)
