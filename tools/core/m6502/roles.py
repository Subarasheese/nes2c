"""
Name:        roles.py
Description: names for the 6502's registers in a game's C by the role the code gives them (m6502/emit.py's
             NesWriter asks for them), so that "a", "x" and "y" are left only where nothing says more

A register's web (decompiler/variables.py: a value and its uses) is named, the first rule that says something:
  - an index into several arrays of work RAM that are one object's (the arrays indexed by one register in several
    functions, three or more at a time: an object table's columns): the object's name, from the arrays' names when
    most of them start with the same word (Car_Speed, Car_Lane, CarTimer: "car"), else "slot";
  - a loop's index (the register stepped by one, and compared where the loop goes on): i, then j, k; a register
    stepped by one and compared that indexes nothing: count;
  - a value every definition of which loads the same named variable: that variable's name, in lower case
    ("y = LevelNumber": level_number, and the steps the code takes from it), and one only stored into one named
    variable (or compared): that one's;
  - another index: into work RAM, offset; into the ROM's tables only, index;
  - else what the decompiler's own rules say (the name of the parameter a call takes it as), or the register's.
The parameters and results of functions take the same names from what the function does with them, and the name
their callees give them (decompile.py's name_params_by_use). Every rule is from the code and the symbols' names: no
name is chosen for a particular function or variable.
"""
import re

from v60 import ir

OBJECT_ARRAYS_AT_ONCE = 3     # arrays one register indexes in one function, for them to be an object's
OBJECT_FUNCTIONS = 2          # ... in this many functions
COUNTER_NAMES = ("i", "j", "k")
WORD = re.compile(r"[A-Z]+[0-9]*(?![a-z])|[A-Z]?[a-z]+[0-9]*|[0-9]+")


def strip(node):
    while isinstance(node, ir.Op) and node.name in ("zext", "trunc", "sext", "fits"):
        node = node.args[0]
    return node


def indexed(address):
    """(base, the index register's node) of an indexed access's address: "base + x", or the zero page's
    "(base + x) & 0xFF"; None otherwise."""
    node = strip(address)
    if isinstance(node, ir.Op) and node.name == "and" and isinstance(node.args[1], ir.Const) \
            and node.args[1].value == 0xFF:
        node = strip(node.args[0])
    if isinstance(node, ir.Op) and node.name == "add" and len(node.args) == 2:
        for base, index in (node.args, node.args[::-1]):
            index = strip(index)
            if isinstance(base, ir.Const) and isinstance(index, ir.Reg):
                return base.value & 0xFFFF, index
    return None


HEX = re.compile(r"[0-9A-Fa-f]*[0-9][0-9A-Fa-f]*")
PREFIX = None       # the word most of the program's names start with (a namespace: "ram_"), set by Symbols


def words(name):
    """The words of a symbol's name, without the program's namespace prefix and the addresses some names carry
    (ram_00A5_lap_timer: lap, timer)."""
    parts = name.split("_")
    if PREFIX is not None and len(parts) > 1 and parts[0] == PREFIX:
        parts = parts[1:]
    found = []
    for part in parts:
        if len(part) >= 2 and HEX.fullmatch(part):
            continue
        found += WORD.findall(part)
    return found


def snake(name):
    """lower_case_with_underscores for a symbol's name (PPU_Buffer2_Length: ppu_buffer2_length)."""
    return "_".join(word.lower() for word in words(name)) or None


def first_word(name):
    found = words(name)
    return found[0].lower() if found else None


class Symbols:
    """Work RAM's and the ROM's names by address (the decompiler's memory.Memory)."""

    def __init__(self, memory_):
        self.starts = {}
        for item in memory_.variables.values():
            size = (item.bits // 8) * (item.count or 1)
            self.starts[item.address] = (item.name, size)
        self.tables = {item.address: item.name for item in memory_.tables.values()}
        global PREFIX
        firsts = {}
        for name, _ in self.starts.values():
            firsts[name.split("_")[0]] = firsts.get(name.split("_")[0], 0) + 1
        top = max(sorted(firsts.items()), key=lambda item: item[1], default=(None, 0))
        PREFIX = top[0] if top[1] * 2 > len(self.starts) else None
        self.cache = {}

    def variable(self, address):
        """The name of the work RAM variable 'address' is in, or None (and None for scratch and unnamed bytes)."""
        if address in self.cache:
            return self.cache[address]
        found = None
        for start in range(address, max(address - 0x100, -1), -1):
            if start in self.starts:
                name, size = self.starts[start]
                if address < start + max(size, 1) or start == address:
                    found = name
                break
        if found is not None and found.startswith(("temp_", "unk_", "var_")):
            found = None
        self.cache[address] = found
        return found


def accesses(function):
    """(statement, the access's address, the value stored or None) of every memory access of a function."""
    for block in function.blocks.values():
        for statement in block.statements + ([block.end] if block.end is not None else []):
            if isinstance(statement, ir.Store):
                yield statement, statement.address, statement.value
            for expression in ir.statement_expressions(statement):
                for node in ir.walk(expression):
                    if isinstance(node, ir.Load):
                        yield statement, node.address, None


def object_arrays(functions, symbols):
    """{the name of a work RAM array: the object it is a column of} for the program: arrays a register indexes
    together with two more in a function, in OBJECT_FUNCTIONS functions or more. The object's name is the word most
    of a group's arrays start with, else "slot"."""
    counts = {}
    groups = []
    for function in functions.values():
        by_register = {}
        for _, address, _ in accesses(function):
            found = indexed(address)
            if found is None or found[0] >= 0x800:
                continue
            name = symbols.variable(found[0])
            if name is not None:
                by_register.setdefault(found[1].index, set()).add(name)
        for names in by_register.values():
            if len(names) >= OBJECT_ARRAYS_AT_ONCE:
                groups.append(names)
                for name in names:
                    counts[name] = counts.get(name, 0) + 1
    arrays = {name for name, count in counts.items() if count >= OBJECT_FUNCTIONS}
    # (the groups joined where they share arrays: an object's columns)
    parent = {name: name for name in arrays}

    def find(name):
        while parent[name] != name:
            parent[name] = parent[parent[name]]
            name = parent[name]
        return name
    for names in groups:
        names = sorted(names & arrays)
        for other in names[1:]:
            parent[find(other)] = find(names[0])
    members = {}
    for name in arrays:
        members.setdefault(find(name), []).append(name)
    found = {}
    for names in members.values():
        words = {}
        for name in names:
            word = first_word(name)
            if word is not None:
                words[word] = words.get(word, 0) + 1
        word, count = max(sorted(words.items()), key=lambda item: item[1], default=(None, 0))
        object_name = word if word is not None and count * 2 > len(names) and len(word) > 1 else "slot"
        for name in names:
            found[name] = object_name
    return found


class Roles:
    """The roles of one function's register nodes: what each read of a register does."""

    def __init__(self, writer, symbols, objects):
        self.writer = writer
        self.symbols = symbols
        self.objects = objects
        self.uses = {}        # id(Reg node) -> [(kind, detail)]
        self.loads = {}       # id(SetReg statement) -> the variable it loads, or None
        self.steps = set()    # id(SetReg statement) that steps its register by one
        self.updates = set()  # id(SetReg statement) that works a constant into its register ("y += 4")
        function = writer.function
        for block in function.blocks.values():
            for statement in block.statements + ([block.end] if block.end is not None else []):
                self.statement(statement)

    def note(self, node, kind, detail=None):
        self.uses.setdefault(id(node), []).append((kind, detail))

    def statement(self, statement):
        for _, address, stored in ((statement, statement.address, statement.value),) \
                if isinstance(statement, ir.Store) else ():
            self.access(address)
            value = strip(stored)
            if isinstance(value, ir.Reg):
                where = indexed(address)
                base = where[0] if where is not None else (address.value & 0xFFFF
                                                           if isinstance(address, ir.Const) else None)
                name = self.symbols.variable(base) if base is not None and base < 0x800 else None
                self.note(value, "stored", name)
        for expression in ir.statement_expressions(statement):
            for node in ir.walk(expression):
                if isinstance(node, ir.Load):
                    self.access(node.address)
        if isinstance(statement, ir.Branch):
            for node in ir.walk(statement.condition):
                if isinstance(node, ir.Reg):
                    self.note(node, "compared")
        if isinstance(statement, ir.SetReg):
            value = strip(statement.value)
            if isinstance(value, ir.Load):
                where = indexed(value.address)
                if isinstance(value.address, ir.Const) and value.address.value & 0xFFFF < 0x800:
                    self.loads[id(statement)] = self.symbols.variable(value.address.value & 0xFFFF)
                elif where is not None and where[0] < 0x800:
                    self.loads[id(statement)] = self.symbols.variable(where[0])
            if isinstance(value, ir.Op) and len(value.args) == 2 and isinstance(strip(value.args[0]), ir.Reg) \
                    and strip(value.args[0]).index == statement.index and isinstance(value.args[1], ir.Const):
                self.updates.add(id(statement))
            if isinstance(value, ir.Op) and value.name in ("add", "sub") and len(value.args) == 2 \
                    and isinstance(strip(value.args[0]), ir.Reg) and strip(value.args[0]).index == statement.index \
                    and isinstance(value.args[1], ir.Const) and value.args[1].value in (1, 0xFF):
                self.steps.add(id(statement))

    def access(self, address):
        found = indexed(address)
        if found is None:
            return
        base, node = found
        if base < 0x800:
            self.note(node, "ram", self.symbols.variable(base))
        elif base >= 0x6000:
            self.note(node, "rom", base)

    def name(self, variables, items, counters):
        """The role's name for a web (its definitions 'items'), or None. 'counters': {register: name} of the
        loop indexes named so far in the function."""
        definitions = set(items)
        uses = [use for node, reaching in variables.uses.items() if reaching & definitions
                for use in self.uses.get(node, [("other", None)])]
        arrays = {detail for kind, detail in uses if kind == "ram"}
        objects = {self.objects[name] for name in arrays if name in self.objects}
        if len(objects) == 1:
            return next(iter(objects))
        if objects:
            return "slot"
        own = [variables.statement_of(item[1]) for item in items if item[0] == "def"]
        stepped = any(id(statement) in self.steps for statement in own)
        if stepped and any(kind == "compared" for kind, _ in uses) and any(kind in ("ram", "rom") for kind, _ in uses):
            register = next(item[2] if item[0] == "def" else item[1] for item in items)
            if register not in counters:
                taken = set(counters.values())
                counters[register] = next((name for name in COUNTER_NAMES if name not in taken), "index")
            return counters[register]
        if stepped and uses and all(kind == "compared" or kind == "other" for kind, _ in uses) \
                and any(kind == "compared" for kind, _ in uses):
            return "count"
        # (loads of one variable, and the steps the code takes from there: "y = BufferLength; ... y += 4")
        loaded = {self.loads.get(id(statement)) for statement in own if id(statement) not in self.updates}
        if len(loaded) == 1 and None not in loaded and not any(item[0] == "entry" for item in items) \
                and all(isinstance(statement, ir.SetReg) for statement in own):
            return snake(next(iter(loaded)))
        stored = {detail for kind, detail in uses if kind == "stored"}
        if len(stored) == 1 and None not in stored and all(kind in ("stored", "compared") for kind, _ in uses):
            return snake(next(iter(stored)))
        kinds = {kind for kind, _ in uses}
        if "ram" in kinds:
            return "offset"
        if "rom" in kinds:
            return "index"
        return None
