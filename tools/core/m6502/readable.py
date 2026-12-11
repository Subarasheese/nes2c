"""
Name:        readable.py
Description: passes that make a 6502 game's C read less like the 6502 (nes/decompile_6502.py runs them after the
             decompiler's own cleanup)

- inline_flags: a flag set and then read once, and dead after that read, goes into the reading statement: the
  carry of a two-byte sum is the sum's high bit where the high byte is added ("hi += (uint16_t)(lo + n) >> 8"),
  not a variable "carry" between them.
- words_for_sums: a two-byte sum whose low byte's carry goes into the high byte's is one 16-bit sum,
  WORD(high, low) + WORD(m, n), with no carry between them.
- page_crossings: an indexed read's page crossing as the bound of its index.
- registers_for_temps: a temporary the lift makes for the flags of a value it also puts in a register is that
  register, where the register still holds it.
- scratch_names: work RAM no symbol names that the functions use as scratch (each one that reads it has written it
  first) is temp_XXXX, as the locals it stands for; the rest keeps the decompiler's name for unnamed memory.
"""
from decompiler import expressions
from v60 import ir


def flag_reads(statement, name):
    return sum(1 for expression in ir.statement_expressions(statement) for node in ir.walk(expression)
               if isinstance(node, ir.Flag) and node.name == name)


def implicit_flag_reads(statement, flow, name):
    if isinstance(statement, ir.Call):
        reads = flow.call_effect(statement)[0]
    elif isinstance(statement, ir.Effect):
        reads = flow.effect(statement)[0]
    else:
        return False
    return any(variable[0] == "f" and variable[1] == name for variable in reads)


def inline_flag_block(block, flow, after):
    """One pass over 'block'; returns True if a flag went into its reader."""
    statements = block.statements
    everything = statements + [block.end]
    for index, statement in enumerate(statements):
        if not isinstance(statement, ir.SetFlag):
            continue
        name, value = statement.name, statement.value
        reads, memory, effect = expressions.direct_reads(value)
        if effect:
            continue
        use = None
        for position in range(index + 1, len(everything)):
            other = everything[position]
            if other is None:
                break
            if position < len(statements) and implicit_flag_reads(other, flow, name):
                use = None
                break
            count = flag_reads(other, name)
            if count:
                if use is not None or (count > 1 and not expressions.cheap(value)):
                    use = None
                    break
                use = position
                if position == len(statements) or ("f", name) in expressions.writes_of(other, flow)[0]:
                    break
                continue
            if position < len(statements) and ("f", name) in expressions.writes_of(other, flow)[0]:
                break
        if use is None:
            continue
        user = everything[use]
        if use < len(statements):
            if ("f", name) not in expressions.writes_of(user, flow)[0]:
                live = after.get(id(user))
                if live is None or ("f", name) in live:
                    continue
        elif ("end", id(block)) not in after or ("f", name) in after[("end", id(block))]:
            continue
        if any(reads & expressions.writes_of(between, flow)[0] or (memory and expressions.writes_of(between, flow)[1])
               for between in everything[index + 1:use]):
            continue

        def change(node, name=name, value=value):
            return value if isinstance(node, ir.Flag) and node.name == name else None
        ir.map_statement(user, change)
        del statements[index]
        return True
    return False


def inline_flags(function, flow, after):
    changed = 0
    for block in function.blocks.values():
        while inline_flag_block(block, flow, after):
            changed += 1
    return changed


def constant_access(address):
    """The work RAM address of an access at a constant address, or None."""
    if isinstance(address, ir.Const) and (address.value & 0xFFFF) < 0x800:
        return address.value & 0xFFFF
    return None


def first_accesses(function):
    """{address: 'read' or 'write'}: how the function first reaches each work RAM byte it reaches at a constant
    address, in the order of its blocks (a write first: it holds a value of the function's own)."""
    found = {}
    for block in function.blocks.values():
        for statement in block.statements + ([block.end] if block.end is not None else []):
            for expression in ir.statement_expressions(statement):
                for node in ir.walk(expression):
                    if isinstance(node, ir.Load):
                        where = constant_access(node.address)
                        if where is not None:
                            found.setdefault(where, "read")
            if isinstance(statement, ir.Store):
                where = constant_access(statement.address)
                if where is not None:
                    found.setdefault(where, "write")
    return found


def scratch_names(functions, known):
    """Names work RAM the symbols leave unnamed that at least three functions reach, nearly all of them writing it
    before they read it: temp_XXXX (in 'known', as a variable). Returns how many."""
    named = set()
    for address, (_, kind) in known.variables.items():
        size = {"u8": 1, "s8": 1, "u16": 2, "s16": 2, "u32": 4, "s32": 4}.get(kind, 1)
        named |= set(range(address, address + size * known.counts.get(address, 1)))
    taken = {name for name, _ in known.variables.values()}
    uses = {}
    for function in functions.values():
        for address, kind in first_accesses(function).items():
            uses.setdefault(address, []).append(kind)
    count = 0
    for address, kinds in sorted(uses.items()):
        if address in named:
            continue
        if len(kinds) >= 3 and kinds.count("write") >= 0.75 * len(kinds):
            name = f"temp_{address:04X}"
            if name not in taken:
                known.variables[address] = (name, "u8")
                count += 1
    return count


def temp_uses(statement, name):
    return sum(1 for expression in ir.statement_expressions(statement) for node in ir.walk(expression)
               if isinstance(node, ir.Temp) and node.name == name)


def registers_for_temps(function, flow):
    """A temporary copied into a register right where it is set ("t1 = Car_State[x]; a = t1;"), and read only
    further on in its block while the register still holds it (the flags of the load: "if (t1 == 0)"), is that
    register: "a = Car_State[x]; if (a == 0)". Returns how many."""
    uses = {}
    for block in function.blocks.values():
        for statement in block.statements + ([block.end] if block.end is not None else []):
            for expression in ir.statement_expressions(statement):
                for node in ir.walk(expression):
                    if isinstance(node, ir.Temp):
                        uses[node.name] = uses.get(node.name, 0) + 1
    changed = 0
    for block in function.blocks.values():
        index = 0
        while index + 1 < len(block.statements):
            statement, following = block.statements[index], block.statements[index + 1]
            if not (isinstance(statement, ir.SetTemp) and isinstance(following, ir.SetReg)
                    and following.value == statement.temp and statement.temp.bits == 8
                    and following.index in (0, 1, 2)):
                index += 1
                continue
            name, register = statement.temp.name, following.index
            everything = block.statements[index + 2:] + ([block.end] if block.end is not None else [])
            left = uses.get(name, 0) - 1
            seen = 0
            for other in everything:
                if left == seen:
                    break
                seen += temp_uses(other, name)
                if ("r", register) in expressions.writes_of(other, flow)[0]:
                    break
            if seen != left:
                index += 1
                continue
            reg = ir.Reg(register, statement.temp.bits)

            def change(node, name=name, reg=reg):
                return reg if isinstance(node, ir.Temp) and node.name == name else None
            for other in everything:
                if temp_uses(other, name):
                    ir.map_statement(other, change)
            following.value = statement.value
            del block.statements[index]
            changed += 1
    return changed


def page_crossings(function):
    """An indexed read's page crossing as the index's bound: "page_cross(i >= 0xDAu)" for a table at $xx26, not
    "page_cross((uint16_t)(0x26u + i) > 0xFFu)" (the same test: the low byte of the address and the index carry
    out). Returns how many."""
    changed = 0
    for block in function.blocks.values():
        for statement in block.statements:
            if not (isinstance(statement, ir.Effect) and statement.name == "cycles_if"):
                continue
            condition = statement.args[0]
            if not (isinstance(condition, ir.Op) and condition.name == "ult"
                    and condition.args[0] == ir.Const(0xFF, 16)):
                continue
            total = condition.args[1]
            if not (isinstance(total, ir.Op) and total.name == "add" and isinstance(total.args[0], ir.Const)
                    and isinstance(total.args[1], ir.Op) and total.args[1].name == "zext"
                    and total.args[1].args[0].bits == 8 and total.args[0].value < 0x100):
                continue
            low, index = total.args[0].value, total.args[1].args[0]
            bound = ir.Const(0, 1) if low == 0 else ir.op("ule", (ir.Const(0x100 - low, 8), index), 1)
            statement.args = (bound,) + tuple(statement.args[1:])
            changed += 1
    return changed


def word(high, low):
    """The 16-bit value of a high and a low byte (8-bit expressions): WORD(high, low) in the C."""
    return ir.op("or", (ir.op("shl", (ir.zext(high, 16), ir.Const(8, 8)), 16), ir.zext(low, 16)), 16)


def sum_terms(node, bits):
    """The terms of a sum of 'bits' bits (add nodes of that width, flattened)."""
    if isinstance(node, ir.Op) and node.name == "add" and node.bits == bits:
        return [term for arg in node.args for term in sum_terms(arg, bits)]
    return [node]


def low_byte(term):
    """The 8-bit value a term of a 16-bit sum of bytes adds: zext(byte) or a constant below 0x100; None."""
    if isinstance(term, ir.Const) and term.value < 0x100:
        return ir.Const(term.value, 8)
    if isinstance(term, ir.Op) and term.name == "zext" and term.args[0].bits == 8:
        return term.args[0]
    return None


def carry_of(node, name):
    """Whether 'node' is the carry out of the 16-bit temporary 'name': zext(fits(T >> 8))."""
    while isinstance(node, ir.Op) and node.name in ("zext", "fits", "trunc"):
        node = node.args[0]
    return isinstance(node, ir.Op) and node.name == "shr" and node.args[1] == ir.Const(8, 8) \
        and isinstance(node.args[0], ir.Temp) and node.args[0].name == name


def address_key(address):
    """(base, index register or None) of an address the code reads or writes at, or None when it is neither a
    constant nor a base and a register."""
    if isinstance(address, ir.Const):
        return address.value & 0xFFFF, None
    from . import roles
    found = roles.indexed(address)
    return (found[0], found[1].index) if found is not None else None


def apart(store_address, load_address):
    """True when a store at one address cannot change what a load at the other reads."""
    first, second = address_key(store_address), address_key(load_address)
    if first is None or second is None:
        return False
    if first[1] is None and second[1] is None:
        return first[0] != second[0]
    if first[1] == second[1]:
        return first[0] != second[0]
    return False


def words_for_sums(function, flow):
    """Two-byte sums: a low byte's sum with its carry going into a high byte's ("t1 = lo + n; lo = t1; hi = hi + m +
    (t1 >> 8)") is one 16-bit sum, "t1 = WORD(hi, lo) + WORD(m, n); lo = t1; hi = t1 >> 8", where the high byte's
    terms read the same before as after the low byte's store (no store that may change them, no call, no block
    start, which may take an interrupt, between). Returns how many."""
    changed = 0
    uses = {}
    for block in function.blocks.values():
        for statement in block.statements + ([block.end] if block.end is not None else []):
            for expression in ir.statement_expressions(statement):
                for node in ir.walk(expression):
                    if isinstance(node, ir.Temp):
                        uses[node.name] = uses.get(node.name, 0) + 1
    for block in function.blocks.values():
        statements = block.statements
        for index, statement in enumerate(statements):
            if not (isinstance(statement, ir.SetTemp) and statement.temp.bits == 16):
                continue
            lows = [low_byte(term) for term in sum_terms(statement.value, 16)]
            if len(lows) < 2 or any(low is None for low in lows):
                continue
            name = statement.temp.name
            # the one statement that adds the carry into a high byte's sum, and the rest only take the low byte
            found = None
            truncs = 0
            for position in range(index + 1, len(statements)):
                other = statements[position]
                for expression in ir.statement_expressions(other):
                    for node in ir.walk(expression):
                        if isinstance(node, ir.Op) and node.name == "add" and node.bits == 8:
                            terms = sum_terms(node, 8)
                            carries = [term for term in terms if carry_of(term, name)]
                            if len(carries) == 1 and found is None:
                                found = (position, node, [term for term in terms if not carry_of(term, name)])
                        if isinstance(node, ir.Op) and node.name == "trunc" and node.bits == 8 \
                                and isinstance(node.args[0], ir.Temp) and node.args[0].name == name:
                            truncs += 1
                if found is not None:
                    break
            if found is None or uses.get(name, 0) != truncs + 1:
                continue
            position, high_sum, highs = found
            reads, memory_, effect = set(), [], False
            for term in highs:
                term_reads, _, term_effect = expressions.direct_reads(term)
                reads |= term_reads
                effect |= term_effect
                memory_ += [node.address for node in ir.walk(term) if isinstance(node, ir.Load)]
            if effect or any(any(isinstance(inner, ir.Load) for inner in ir.walk(address)) for address in memory_):
                continue
            temps = {node.name for term in highs for node in ir.walk(term) if isinstance(node, ir.Temp)}
            safe = name not in temps     # (a high byte worked out from the low byte's sum itself is no pair)
            for other in statements[index + 1:position]:
                if isinstance(other, ir.SetTemp) and other.temp.name in temps:
                    safe = False    # (a value worked out after the low byte's sum)
                    break
                if isinstance(other, (ir.Call,)) or (isinstance(other, ir.Effect) and other.name == "nes_block"):
                    safe = False
                    break
                if reads & expressions.writes_of(other, flow)[0]:
                    safe = False
                    break
                if isinstance(other, ir.Store) and not all(apart(other.address, address) for address in memory_):
                    safe = False
                    break
                if isinstance(other, ir.Effect) and expressions.writes_of(other, flow)[1] \
                        and other.name not in ("cycles_if", "dummy_read", "dummy_read_if", "cycles"):
                    safe = False
                    break
            if not safe:
                continue
            statement.value = pairs_sum(highs, lows)
            changed += 1
            replacement = ir.trunc(ir.op("shr", (statement.temp, ir.Const(8, 8)), 16), 8)

            def change(node, target=high_sum, replacement=replacement):
                return replacement if node is target else None
            ir.map_statement(statements[position], change)
    return changed


def complement(term):
    """X for a byte term that is X ^ 0xFF (what SBC adds), else None."""
    if isinstance(term, ir.Op) and term.name == "xor" and term.args[1] == ir.Const(0xFF, 8):
        return term.args[0]
    return None


def pairs_sum(highs, lows):
    """The 16-bit sum of high bytes' and low bytes' terms: their constants as one number, the rest in pairs
    WORD(high, low), memory first; a pair of complements with the carry's 1 is a subtraction (SBC)."""
    def order(term):
        return 0 if isinstance(term, ir.Load) else 1 if isinstance(term, ir.Reg) else 2
    constant = sum(term.value for term in highs if isinstance(term, ir.Const)) * 256 \
        + sum(term.value for term in lows if isinstance(term, ir.Const))
    highs = sorted((term for term in highs if not isinstance(term, ir.Const)), key=order)
    lows = sorted((term for term in lows if not isinstance(term, ir.Const)), key=order)
    added, taken = [], []
    while highs or lows:
        high = highs.pop(0) if highs else None
        low = lows.pop(0) if lows else None
        if low is not None and complement(low) is not None and (
                high is None or complement(high) is not None) and constant & 0xFF:
            # (-(H:L) is (H ^ 0xFF : L ^ 0xFF) + 1; a high byte of 0xFF is H = 0, which the constant holds)
            taken.append((complement(high) if high is not None else None, complement(low)))
            constant -= 1
            if high is None:
                constant -= 0xFF00
            continue
        added.append((high, low))
    value = None

    def pair(high, low):
        if high is None:
            return ir.zext(low, 16)
        return word(high, low if low is not None else ir.Const(0, 8))
    for high, low in added:
        value = pair(high, low) if value is None else ir.op("add", (value, pair(high, low)), 16)
    constant &= 0xFFFF
    if value is None:
        value = ir.Const(constant, 16)
    elif constant:
        value = ir.op("add", (value, ir.Const(constant, 16)), 16)
    for high, low in taken:
        value = ir.op("sub", (value, pair(high, low)), 16)
    return value
