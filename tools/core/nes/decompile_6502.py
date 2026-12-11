"""
Name:        decompile_6502.py
Description: decompiles an NES game's 6502 code into readable C, one C function per original function, through
             the decompiler the other CPUs go through (tools/core/decompiler/)

Usage: python3 tools/core/nes/decompile_6502.py ROM (--check | --out DIR) [--names FILE] [--symbols FILE]
       [--tables FILE] [--checks] [--cache FILE]

  --check    build every function's IR (m6502/function.py) and run the stack, data-flow and signature passes,
             reporting what does not go through, without writing anything
  --out      write the C into DIR: game.h, vectors.c and DOMAIN/bank_XX.c (domains.py), with
             leaders.txt, where blocks start (nesref --leaders: the reference the C is checked against)
  --names    names for functions: lines 'PLACE NAME' (games/<game>/names_from_disasm.py's names.txt)
  --symbols  names for memory: symbols.txt's var lines (games/<game>/: ram_symbols.txt)
  --tables   names for the ROM's tables: lines 'PLACE NAME' (data_labels.txt)
  --checks   a switch over a jump's targets stops at a target the discovery did not find (invalid_jump)

decompile_65816.py for the 2A03. The code is what the code discovery finds from the ROM alone
(m6502/discover.py), split into functions by m6502/function.py, with the timing model the reference keeps with
--leaders --lazy (nesref): the blocks start where translate_6502.py's leaders say, and each block's cycles are
charged at its start (nes/runtime/nes_runtime.h). A function the decompiler refuses runs on the reference's core
(core_call): those calls are counted, and are to be driven to zero.
"""
import argparse
import hashlib
import os
import pickle
import copy
import re
import sys
import time
import types
from collections import Counter
from pathlib import Path

CORE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(CORE))
sys.path.insert(0, str(Path(__file__).resolve().parent))
# the shared drivers read the game's profile (an arcade game's tools/game_profile.py); an NES game has nothing of its
# own for them: this one says so
profile = types.ModuleType("game_profile")
profile.ROOT = CORE.parents[1]
profile.GUARD = "NES"
profile.GAME = "nes"
profile.CPU = "6502"
profile.ROM_SET_TITLE = "NES"
profile.rom = types.SimpleNamespace(PROGRAM_AREAS=())
sys.modules.setdefault("game_profile", profile)
from decompiler import cleanup, conditions, cpu, dataflow, expressions, knownbits, memory, pointers  # noqa: E402
from decompiler import preserved, signatures, stack, structure  # noqa: E402
from decompiler.gotos import GotoError  # noqa: E402
import decompile  # noqa: E402  (the shared driver's helpers)
import disassemble  # noqa: E402
from v60 import ir  # noqa: E402
from m6502 import cartridge, discover  # noqa: E402
from m6502 import emit  # noqa: E402
from m6502 import readable  # noqa: E402
from m6502 import roles  # noqa: E402
from m6502 import function as functions  # noqa: E402
from w65816 import flags  # noqa: E402  (PHP and PLP: the same passes)
import translate_6502  # noqa: E402
import domains  # noqa: E402

STARTED = time.monotonic()


class NoPointers:
    """What the data flow asks of the analysis: the code addresses the program writes to memory slots (none)."""
    pointer_writes = ()


def log(*parts):
    seconds = int(time.monotonic() - STARTED)
    print(f"[{seconds // 60:3}:{seconds % 60:02}]", *parts, flush=True)


class Stage:
    """A step of the run, for the log: its start and end, with the time it took."""

    def __init__(self, name):
        self.name = name

    def __enter__(self):
        self.started = time.monotonic()
        log(f"{self.name}: started")
        return self

    def __exit__(self, kind, value, traceback):
        log(f"{self.name}: {'done' if kind is None else 'stopped by ' + kind.__name__} in "
            f"{time.monotonic() - self.started:.0f} s")
        return False


def register(address):
    """Whether reading 'address' (a constant) does something: the PPU's, the APU's and the pads' registers."""
    return 0x2000 <= (address & 0xFFFF) < 0x6000


def configure(cart):
    cpu.use(cpu.M6502)
    emit.CART, emit.MAP = cart, functions.Map(cart)
    cleanup.EFFECT_READS = register
    cleanup.EFFECT_LOADS = lambda address: emit.access_kind(address, False) == "bus"
    # (the timing model's effects set none of the CPU's flags)
    expressions.FLAG_KEEPING_EFFECTS = {"nes_block", "cycles", "cycles_if", "branch_taken", "set_d", "dummy_read", "core_stack",
                                        "dummy_read_if"}
    conditions.DIRECT_FLAGS = True
    conditions.DIRECT_FLAGS_ANY_READS = True
    conditions.TIME_EFFECTS = frozenset({"cycles", "cycles_if", "branch_taken", "set_i", "set_d"})
    signatures.CONTEXT = ()
    signatures.SCRATCH_CONTEXT = {}
    signatures.CONSTANT = {}
    dataflow.LEAST_OUTPUTS = True
    dataflow.WORKLIST = True
    structure.MINOR_EFFECTS = frozenset({"branch_taken"})
    expressions.STATE_HELPERS = frozenset({"helper:i_flag", "helper:d_flag"})
    # S: the C's TXS of a constant sets the core's (core_stack); the reset, which the runtime starts with the core's S
    # where the reset's sequence left it, reads it there (TSX before its own TXS): S32 is $101 + S (m6502/function.py)
    stack.NEW_STACK_EFFECT = lambda value: [ir.Effect("core_stack", (ir.const((value.value - 0x101) & 0xFF, 8),))]
    reset = cart.vector("reset")
    stack.ENTRY_SP = {} if reset is None or reset < 0x8000 else {place_of(cart, reset): ir.op(
        "add", (ir.op("zext", (ir.op("helper:core_register", (ir.const(3, 8),), 8),), 32), ir.const(0x101, 32)), 32)}


def returning_ways(builder, entry):
    """The ways (node, place) of by_bank's jumps in the function at 'entry' (built strictly) from which a return
    (not an unreached one) is reached, where another way of the same jump reaches none."""
    builder.strict_banks = True
    try:
        function = builder.build(entry)
    except functions.Unsupported:
        return set()
    finally:
        builder.strict_banks = False
    blocks = function.blocks

    def returns_from(label):
        seen, work = set(), [label]
        while work:
            here = work.pop()
            if here in seen or here not in blocks:
                continue
            seen.add(here)
            end = blocks[here].end
            if isinstance(end, ir.Return) and not getattr(end, "unreached", False):
                return True
            work.extend(blocks[here].successors())
        return False
    by_node = {}
    for label in blocks:
        if isinstance(label, tuple) and len(label) == 3 and label[0] == "bank":
            by_node.setdefault(label[1], []).append(label)
    bad = set()
    for node, labels in by_node.items():
        returning = [label for label in labels if returns_from(label)]
        if returning and len(returning) < len(labels):
            bad.update((label[1], label[2]) for label in returning)
    return bad


MAX_STOPPING = 16       # rounds of strictly's ways stopped one return at a time


def ways_to(builder, entry, stopped, label):
    """The ways (node, place) of jumps into several banks, in the function at 'entry' built strictly with the ways
    'stopped' stopping the program, from which block 'label' is reached: those of a jump with a way left that does
    not reach it (a jump keeps a way)."""
    builder.strict_banks, builder.stopped_ways = True, set(stopped)
    try:
        blocks = builder.build(entry).blocks
    except functions.Unsupported:
        return set()
    finally:
        builder.strict_banks, builder.stopped_ways = False, set()

    def reaches(start):
        seen, work = set(), [start]
        while work:
            here = work.pop()
            if here == label:
                return True
            if here in seen or here not in blocks:
                continue
            seen.add(here)
            work.extend(blocks[here].successors())
        return False
    by_node = {}
    for name in blocks:
        if isinstance(name, tuple) and len(name) == 3 and name[0] == "bank":
            by_node.setdefault(name[1], []).append(name)
    found = set()
    for node, names in by_node.items():
        reaching = [name for name in names if reaches(name)]
        if reaching and len(reaching) < len(names):
            found.update((name[1], name[2]) for name in reaching)
    return found


def strictly(builder, entry, function, raising=False):
    """A function the stack pass refuses that jumps into a window of several banks, whose way for a bank none of
    them holds is the core's, which returns: where the function pushed what the code there pulls, built again with
    that way stopping the program (Builder.strict_banks), through the stack pass. Returns it, or None (no such way;
    or the stack pass refuses it all the same, which 'raising' raises)."""
    if not any(isinstance(label, tuple) and (label[:1] == ("core",) and label[-1:] == ("bank",) or
                                             len(label) == 3 and label[0] == "bank")
               for label in function.blocks):
        return None
    def attempt(stopped):
        builder.strict_banks, builder.stopped_ways = True, set(stopped)
        try:
            made = builder.build(entry)
        finally:
            builder.strict_banks, builder.stopped_ways = False, set()
        stack.analyse(made)
        if stack.leftovers(made):
            raise stack.StackError(f"{function.name}: leftovers")
        return made
    try:
        return attempt(())
    except functions.Unsupported:
        return None
    except stack.StackError as problem:
        first = problem
    # (and the ways of banks the discovery guessed, whose bytes are other code's: they stop the program instead.
    # The ways that come to a return where the function returns with bytes pushed, while another way of the same
    # jump does not; then one way at a time)
    ways = sorted({(label[1], label[2]) for label in function.blocks
                   if isinstance(label, tuple) and len(label) == 3 and label[0] == "bank"})
    # then the ways that come to the return the stack pass refuses, where a way of the same jump does not: they stop
    # the program too, and the stack pass is tried again
    stopped, problem = set(), first
    if "returns with SP" in str(first):
        stopped = returning_ways(builder, entry)
        for _ in range(MAX_STOPPING):
            if not stopped:
                break
            try:
                made = attempt(stopped)
                log(f"  {entry:06X}: {len(stopped)} ways into banks that return stop the program (no C for them there)")
                return made
            except functions.Unsupported:
                break
            except stack.StackError as again:
                if getattr(again, "tail_target", None) is not None and raising:
                    raise
                problem = again
            label = getattr(problem, "label", None)
            if "returns with SP" not in str(problem) or label is None:
                break
            more = ways_to(builder, entry, stopped, label) - stopped
            if not more:
                break
            stopped |= more
    jumping_on = None
    for way in ways[:64]:
        try:
            made = attempt((way,))
            log(f"  {entry:06X}: the way into {way[1]:06X} from {way[0]:06X} stops the program (no C for it there)")
            return made
        except functions.Unsupported:
            continue
        except stack.StackError as problem:
            # (a way that leaves the function jumping on with bytes pushed: load keeps the code it jumps on to)
            if jumping_on is None and getattr(problem, "tail_target", None) is not None:
                jumping_on = problem
    if raising:
        raise jumping_on or first
    return None


def load(cart):
    """The program split into functions, each through the stack pass: a place where functions meet whose code the
    stack pass refuses alone (it pulls what they pushed) stays inside each of them, and the split is made again.
    Returns (program, builder, leaders)."""
    found = None
    if CACHE and os.path.exists(CACHE):
        try:
            with open(CACHE, "rb") as file:
                key, found = pickle.load(file)
        except Exception:                                       # noqa: BLE001 (a file that does not read: stale)
            key = None
        if key != DISCOVERY_KEY:
            found = None
        else:
            log(f"discovery: from {CACHE}")
            for reader in found.table_calls.values():
                if isinstance(reader, discover.TableCallReader):
                    reader.cart = cart
    if found is None:
        with Stage("discovery"):
            found = discover.discover(cart)
        if CACHE:
            os.makedirs(os.path.dirname(os.path.abspath(CACHE)), exist_ok=True)
            try:
                with open(CACHE + ".new", "wb") as file:
                    pickle.dump((DISCOVERY_KEY, found), file, protocol=pickle.HIGHEST_PROTOCOL)
                os.replace(CACHE + ".new", CACHE)
            except Exception as problem:                        # noqa: BLE001 (the run goes on without it)
                log(f"discovery: not kept in {CACHE}: {type(problem).__name__}: {str(problem)[:120]}")
                if os.path.exists(CACHE + ".new"):
                    os.remove(CACHE + ".new")
    log(f"discovery: {len(found.result.functions)} functions, {len(found.result.instructions)} instructions, "
        f"{len(found.table_calls)} table calls, {len(found.dispatch)} jumps resolved")
    leaders = translate_6502.leaders(found.result)
    kept_inside, kept_into = set(), set()
    checked = None              # the entries the jumps-on test looks at: all at first, then the functions changed
    for round_ in range(1, 100):
        program = functions.Program.build(cart, found, kept_inside, kept_into)
        builder = functions.Builder(program, leaders)
        refused = set()
        heads = program.shared_heads()
        for head in heads:
            try:
                function = builder.build(head)
                stack.analyse(function)
                if stack.leftovers(function) or getattr(function, "exits_caller", False):
                    refused.add(head)
            except (stack.StackError, functions.Unsupported):
                refused.add(head)
        new = refused - kept_inside
        log(f"split, round {round_}: {len(program.entries)} functions, {len(heads)} places where they meet, "
            f"{len(new)} more kept inside their callers")
        if new:
            kept_inside |= refused
            continue
        # a function that jumps on to another function's entry with bytes still pushed, which that code pulls
        # (PHA ... JMP; PLA ... RTS): the code it jumps on to is part of it too
        jumps_on = set()
        for entry in sorted(program.entries if checked is None else checked & set(program.entries)):
            try:
                function = builder.build(entry)
                try:
                    stack.analyse(copy.deepcopy(function))
                except stack.StackError:
                    if strictly(builder, entry, function, raising=True) is None:
                        raise
            except stack.StackError as problem:
                target = getattr(problem, "tail_target", None)
                if target in program.entries and (entry, target) not in kept_into:
                    jumps_on.add((entry, target))
            except functions.Unsupported:
                pass
        log(f"split, round {round_}: {len(jumps_on)} functions keep the code they jump on to with bytes pushed")
        if not jumps_on:
            return program, builder, leaders
        kept_into |= jumps_on
        checked = {entry for entry, _ in jumps_on}
    raise SystemExit("the split into functions does not settle")


def build_all(program, builder):
    built, failures = {}, []
    for entry in sorted(program.entries):
        try:
            built[entry] = builder.build(entry)
        except Exception as problem:                                    # noqa: BLE001 (every problem, listed)
            failures.append((entry, f"{type(problem).__name__}: {problem}"))
    return built, failures


def caller_stack_readers(built, refused):
    """The functions of 'built' (through the stack pass) that read their caller's stack, past their own return address
    (PLA PLA PLA PLA: the caller's return address, which the C's calls do not push), with the functions that call them,
    and those that call a function that jumps on to one: the core runs them all, so that each such read finds the
    return address its caller's JSR pushed there (through_core's core_call_at for the calls from the C)."""
    def reads(function):
        # (offsets 0 to 2 the C writer reads from the return address the C passes: decompiler/emit.py)
        return any(isinstance(node, ir.Stack) and node.offset >= 3
                   for block in function.blocks.values() for statement in block.statements + [block.end]
                   for expression in ir.statement_expressions(statement) for node in ir.walk(expression))
    found = {entry for entry, function in built.items() if reads(function)}
    if not found:
        return set()
    callers, jumpers = {}, {}
    for entry, function in built.items():
        for block in function.blocks.values():
            for statement in block.statements:
                if isinstance(statement, ir.Call) and statement.target is not None:
                    callers.setdefault(statement.target, set()).add(entry)
            if isinstance(block.end, ir.TailCall) and block.end.target is not None:
                jumpers.setdefault(block.end.target, set()).add(entry)
    # (a function that jumps on to one reads for its own caller: its callers too, and so on)
    reached, work = set(found), list(found)
    while work:
        entry = work.pop()
        for jumper in jumpers.get(entry, ()):
            if jumper not in reached:
                reached.add(jumper)
                work.append(jumper)
    whole = set(reached)
    for entry in reached:
        whole |= callers.get(entry, set())
    return {entry for entry in whole if entry in built}


def through_core(built, refused):
    """Calls of functions the stack pass refuses become calls of the reference's core (function.core_call), which
    runs them as the CPU would: a tail call then returns. Returns how many."""
    changed = 0
    for function in built.values():
        for block in function.blocks.values():
            out = []
            for statement in block.statements:
                if isinstance(statement, ir.Call) and statement.target in refused:
                    for made in functions.core_call(statement.target & 0xFFFF, back=statement.return_address,
                                                    after=getattr(statement, "after", None)):
                        made.origin = getattr(statement, "origin", None)
                        out.append(made)
                    changed += 1
                    continue
                out.append(statement)
            block.statements = out
            if isinstance(block.end, ir.TailCall) and block.end.target in refused:
                block.statements.extend(functions.core_call(block.end.target))
                block.end = ir.Return()
                changed += 1
    return changed


def prepare(cart):
    """The program's functions through the stack pass, the data flow and the signatures:
    (program, built, refused, flow, found, handlers, leaders)."""
    configure(cart)
    program, builder, leaders = load(cart)
    with Stage("building the functions"):
        built, failures = build_all(program, builder)
    if failures:
        kinds = Counter(re.sub(r"[0-9A-F]{4,6}", "_", problem) for _, problem in failures)
        for kind, count in kinds.most_common(10):
            example = next((entry, problem) for entry, problem in failures
                           if re.sub(r"[0-9A-F]{4,6}", "_", problem) == kind)
            log(f"  {count:5}  {kind[:110]}   (e.g. {example[0]:06X}: {example[1][:160]})")
        for entry, _ in failures:
            stub = builder.core_stub(entry)
            built[stub.entry] = stub
        log(f"{len(failures)} functions do not build: the core runs them")
        if FAILURES:
            with open(FAILURES, "w") as file:
                file.writelines(f"{entry:06X} {problem}\n" for entry, problem in sorted(failures))
    refused, originals = {}, {}
    for entry, function in list(built.items()):
        before = originals[entry] = copy.deepcopy(function)
        try:
            stack.analyse(function)
            if not stack.leftovers(function):
                continue
        except stack.StackError as problem:
            strict = strictly(builder, entry, function)
            if strict is not None:
                built[entry] = strict
                continue
            log(f"  stack pass refuses {entry:06X}: {problem}")
        refused[entry] = before
        del built[entry]
    reading = caller_stack_readers(built, refused)
    for entry in reading:
        refused[entry] = originals[entry]
        del built[entry]
    log(f"functions that read their callers' stack, and their callers, the core runs: {len(reading)}"
        + (f" ({', '.join(f'{entry:06X}' for entry in sorted(reading))})" if reading else ""))
    log(f"flags PLP gives back unchanged: {sum(flags.drop_restores(function) for function in built.values())}")
    log(f"flags PHP stores for nothing: {sum(flags.prune_packs(function) for function in built.values())}")
    exiting = stack.link_caller_exits(built)
    stack.caller_exits_always_said(built, exiting)
    stack.caller_exits_consumed(built, exiting)
    log(f"functions that return past their caller: {len(exiting)}")
    log(f"calls the core runs instead: {through_core(built, refused)}")
    vectors = cart.vectors()
    handlers = [entry for entry in built if entry in (place_of(cart, vectors["nmi"]), place_of(cart, vectors["irq"]))]
    flow = dataflow.Program(built, NoPointers(), handlers, signatures.CONTEXT)
    signatures.OPEN = set()
    with Stage("data flow"):
        flow.solve()
        while sum(len(preserved.analyse(function, flow.call_writes, context=signatures.CONTEXT))
                  for function in built.values()):
            flow.solve()
        flow.shrink_outputs()
    for round_ in range(4):
        dead = sum(flags.drop_dead_restores(function, flow, entry) for entry, function in built.items())
        log(f"PLP restores nothing reads, round {round_ + 1}: {dead}")
        if not dead:
            break
        log(f"  and PHP's bits for them: {sum(flags.prune_packs(function) for function in built.values())}")
        flow.reset()
        flow.solve()
        flow.shrink_outputs()
    moved = sum(flags.branch_conditions(function) for function in built.values())
    recovered = sum(conditions.recover(function, flow) for function in built.values())
    log(f"branch conditions: {moved} on their flags, {recovered} of them read as comparisons")
    with Stage("data flow, last"):
        flow.reset()
        flow.solve()
        flow.shrink_outputs()
    flow.conditions_recovered = 0
    with Stage("signatures"):
        found = signatures.compute(flow)
    return program, built, refused, flow, found, handlers, leaders


def place_of(cart, address):
    return cart.place(cart.reset_banks, address) if address >= 0x8000 and cart.fixed(address) else None


def placed_address(address):
    """'address' at its one place for all mirrors: work RAM's $0800-$1FFF are $0000-$07FF's (a constant, or a
    constant plus an index whose whole range stays in one mirror; one whose index may take it into the next mirror
    wraps in the 2 KB: "(base + index) & 0x7FF")."""
    if isinstance(address, ir.Const):
        value = address.value & 0xFFFF
        if 0x0800 <= value < 0x2000:
            return ir.const(value & 0x7FF, address.bits)
        if 0x2008 <= value < 0x4000:
            return ir.const(0x2000 | value & 7, address.bits)
        return None
    if isinstance(address, ir.Op) and address.name == "zext" and isinstance(address.args[0], ir.Op) \
            and address.args[0].name == "add" and isinstance(address.args[0].args[0], ir.Const):
        # "(uint16_t)(table + y)" that never wraps: the table plus the index, as decompiler/memory.py reads it
        inner = address.args[0]
        found = functions.interval(inner.args[1], {})
        if found is not None and inner.args[0].value + found[1] <= 0xFFFF:
            index = inner.args[1]
            while isinstance(index, ir.Op) and index.name == "zext":
                index = index.args[0]
            widened = ir.op("add", (ir.const(inner.args[0].value, address.bits),
                                    ir.op("zext", (index,), address.bits) if index.bits < address.bits else index),
                            address.bits)
            return placed_address(widened) or widened
    if not (isinstance(address, ir.Op) and address.name == "add" and isinstance(address.args[0], ir.Const)):
        return None
    base = address.args[0].value
    found = functions.interval(address.args[1], {})
    if found is None or base >= 0x2000:
        return None
    if (base & 0x7FF) + found[1] >= 0x800:
        # (an index that may take it past $07FF: the 2 KB wrap, RAM_WRAP(name, index) in the C)
        if (base & 0x7FF) + found[1] >= 0x1000:
            return None
        inner = ir.op("add", (ir.const(base & 0x7FF, address.args[0].bits), address.args[1]), address.bits)
        return ir.op("and", (inner, ir.const(0x7FF, address.bits)), address.bits)
    if base < 0x0800:
        return None
    return ir.op("add", (ir.const(base & 0x7FF, address.args[0].bits), address.args[1]), address.bits)


def placed(function):
    """Every memory access's address at its one place for all mirrors (placed_address)."""
    def change(node):
        if isinstance(node, ir.Load):
            where = placed_address(node.address)
            if where is not None:
                return ir.Load(where, node.bits)
        return None
    for block in function.blocks.values():
        for statement in block.statements:
            if isinstance(statement, ir.Store):
                where = placed_address(statement.address)
                if where is not None:
                    statement.address = where
            ir.map_statement(statement, change)
        if block.end is not None and not isinstance(block.end, (ir.Goto, ir.Return, ir.TailCall)):
            ir.map_statement(block.end, change)


def read_names(path, cart):
    """A names file: lines 'PLACE NAME' (the place in hex), '#' comments; the places as the names files number them
    (games/smb/names_common.py: the bank as the mapper numbers it, 0 on NROM, the 16 KB bank on UxROM, the 8 KB bank
    on MMC3), made this tool's (the 8 KB bank of the ROM)."""
    given = {}
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        line = line.split("#", 1)[0].split()
        if len(line) == 2 and re.fullmatch(r"[A-Za-z_]\w*", line[1]):
            given[name_place(cart, int(line[0], 16))] = line[1]
    return given


def name_place(cart, key):
    """A names file's place as this tool's: (the 8 KB bank of the ROM << 16) | the address."""
    bank, address = key >> 16, key & 0xFFFF
    if address < 0x8000:
        return address
    if cart.mapper == cartridge.NROM:
        offset = (address - 0x8000) % len(cart.prg)
    else:
        offset = (bank * cart.unit + (address & (cart.unit - 1))) % len(cart.prg)
    return (offset >> 13) << 16 | address


RESERVED = ("nes_", "core_", "game_", "rt_", "sub_", "prg_", "cycles", "branch_")


def give_names(functions_, given):
    """Renames the functions 'given' names (in place), each name once: a second function of one name, or one whose
    name the runtime has, keeps sub_PLACE. Returns how many."""
    taken = set()
    count = 0
    for entry in sorted(functions_):
        name = given.get(entry)
        if name is None or name in taken or name.startswith(RESERVED) or name in emit.REGISTER_NAMES.values():
            continue
        taken.add(name)
        functions_[entry].name = name
        count += 1
    return count


def table_symbols(path, cart, known):
    """Adds the ROM's tables a data labels file names (lines 'PLACE NAME') to the symbols: the fixed windows'
    only (a switchable window's bytes depend on the bank the C reads them in)."""
    added = 0
    taken = {name for name, _ in known.variables.values()} | {name for name, _ in known.hardware.values()}
    for place, name in sorted(read_names(path, cart).items()):
        address = place & 0xFFFF
        if address < 0x8000 or not cart.fixed(address) or name in taken or place_of(cart, address) != place:
            continue
        known.tables[address] = (name, "u8")
        taken.add(name)
        added += 1
    return added


def vectors_c(cart, built, refused, emitter):
    """vectors.c: the entries the runtime calls (nes_runtime.h), each the C of the function at its vector."""
    vectors = cart.vectors()
    lines = ["/* Generated by tools/core/nes/decompile_6502.py from the game's ROM: do not edit, and do not commit */",
             "#include \"game.h\"", ""]
    for entry_name, vector in (("game_reset", "reset"), ("game_nmi", "nmi"), ("game_irq", "irq")):
        place = place_of(cart, vectors[vector])
        lines.append(f"void {entry_name}(void)")
        lines.append("{")
        if vectors[vector] < 0x8000:
            # (a vector into RAM: code the game writes there, which the core runs)
            lines.append(f"\tcore_jump(0x{vectors[vector]:04X}u);" if vector == "reset" else
                         f"\tcore_interrupt(0x{vectors[vector]:04X}u);")
        elif place in built:
            arguments = ["0"] * len(emitter.by_value(place))
            pointers_ = emitter.by_pointer(place)
            if pointers_:
                lines.append(f"\tuint32_t scratch[{len(pointers_)}];")
                arguments += [f"(void *)&scratch[{number}]" for number in range(len(pointers_))]
            lines.append(f"\t{emitter.names[place]}({', '.join(arguments)});")
        elif place in refused and vector != "reset":
            # (an interrupt handler returns by RTI, which pulls the flags too)
            lines.append(f"\tcore_interrupt(0x{vectors[vector]:04X}u);")
        elif place in refused:
            # (the reset never returns: the core runs it with the stack the CPU's reset left, as a jump)
            lines.append(f"\tcore_jump(0x{vectors[vector]:04X}u);")
        else:
            lines.append(f"\tnot_decompiled(0x{vectors[vector]:04X}u);")
        lines += ["}", ""]
    return "\n".join(lines)


def timing_out_of_the_way(built):
    """The cycles of a block go to timing.c, run by run between the points where the board may run (the runtime's
    calls: an access over the bus, a page crossing, a dummy read; the runtime owes the next run after each), with
    its taken branch's (the runtime finds them by the block's place, and a taken branch by the block that follows
    it): the C keeps BLOCK(place). Returns {place: ((cycles, writes) of each run)}."""
    charges = {}
    for function in built.values():
        for block in function.blocks.values():
            kept, runs, place = [], None, None

            def finish(place, runs):
                while len(runs) > 1 and runs[-1] == (0, 0):
                    runs.pop()
                if charges.setdefault(place, tuple(runs)) != tuple(runs):
                    raise SystemExit(f"{place:06X}: a block of two charges ({charges[place]}, {runs})")
            for statement in block.statements:
                if isinstance(statement, ir.Effect) and statement.name == "nes_block":
                    if place is not None:
                        finish(place, runs)     # (a block the decompiler joined to the one before it)
                    place = statement.args[0].value
                    runs = [(statement.args[1].value, functions.mask_value(statement.args[2:]))]
                    kept.append(statement)
                    continue
                if isinstance(statement, ir.Effect) and statement.name == "branch_taken" and not statement.args[1].value:
                    continue
                if isinstance(statement, ir.Effect) and statement.name == "cycles":
                    if runs is None or runs[-1] != (0, 0):
                        raise SystemExit(f"{function.name}: cycles where no run starts")
                    runs[-1] = (statement.args[0].value, functions.mask_value(statement.args[1:]))
                    continue
                kept.append(statement)
                if runs is not None and functions.Builder.observes(statement):
                    runs.append((0, 0))
            if place is not None:
                finish(place, runs)
            elif any(isinstance(statement, ir.Effect) and statement.name == "cycles" for statement in kept):
                raise SystemExit(f"{function.name}: cycles outside a block")
            block.statements = kept
    return charges


BLOCK_LINE = re.compile(r"(\s*)BLOCK\(0x([0-9A-F]{6})\);$")


def chained_blocks(texts):
    """BLOCK(place) on the line right after another block's, at the same depth (the code of the one before is only
    cycles: a jump to shared code), wherever that one is, goes into timing.c as the first one's "then": the runtime
    starts both at the first BLOCK(), the same accesses at the same times. Returns ({place: the place of the block
    that follows it}, the texts without those lines)."""
    following = {}
    for text in texts.values():
        lines = text.split("\n")
        for index, line in enumerate(lines):
            found = BLOCK_LINE.fullmatch(line)
            if found is None:
                continue
            after = BLOCK_LINE.fullmatch(lines[index + 1]) if index + 1 < len(lines) else None
            after = int(after.group(2), 16) if after is not None and after.group(1) == found.group(1) else None
            following.setdefault(int(found.group(2), 16), set()).add(after)
    then = {place: next(iter(after)) for place, after in following.items() if len(after) == 1 and None not in after}
    for place in list(then):
        seen, node = {place}, then.get(place)
        while node is not None and node not in seen:
            seen.add(node)
            node = then.get(node)
        if node is not None:
            then.pop(place, None)       # (a ring: never)
    out = {}
    for entry, text in texts.items():
        lines = text.split("\n")
        kept = []
        for line in lines:
            found = BLOCK_LINE.fullmatch(line)
            before = BLOCK_LINE.fullmatch(kept[-1].rstrip("\x00")) if kept else None
            if found is not None and before is not None and before.group(1) == found.group(1) \
                    and then.get(int(before.group(2), 16)) == int(found.group(2), 16):
                # (the one before stays the line that starts both; a third in the run starts with the second's)
                kept.append(line + "\x00")
                continue
            kept.append(line)
        out[entry] = "\n".join(line for line in kept if not line.endswith("\x00"))
    return then, out


def branches(result, starts):
    """{place of a block: (the place its taken branch goes to, whether it crosses a page)} for the blocks that end
    with a branch (one to the next instruction left out: the C says that one, branch_taken)."""
    found = {}
    for place in starts:
        node = place
        for _ in range(256):
            instruction = result.instructions.get(node)
            if instruction is None:
                break
            address = (node + instruction.length) & 0xFFFF
            successors = list(result.successors.get(node, ()))
            # (the next instruction may be in the next window: its place has that window's bank)
            following = next((t for t in successors if t & 0xFFFF == address), None)
            if instruction.flow == "branch":
                if instruction.target != address:
                    targets = [t for t in successors if t & 0xFFFF != address]
                    if len(targets) == 1:
                        found[place] = (targets[0], int(bool((instruction.target ^ address) & 0xFF00)))
                break
            if instruction.flow != "normal" or following is None or following in starts:
                break
            node = following
    return found


def timing_c(charges, taken, then=None):
    lines = ["/* Generated by tools/core/nes/decompile_6502.py: do not edit, and do not commit */",
             "#include \"nes_runtime.h\"", "",
             "/* each block: its place, where its runs of cycles start in nes_runs (the first owed where the block "
             "starts, each next one after the runtime's next call: a bus access, a page crossing, a dummy read), how "
             "many, where its branch goes when taken (0: no branch), whether that crosses a page, and the block "
             "that always starts right after it (0: none) */",
             "const NesBlockTiming nes_timing[] = {"]
    bits, runs = [], []
    for place in sorted(charges):
        target, crossed = taken.get(place, (0, 0))
        lines.append(f"\t{{0x{place:06X}u, {len(runs)}, {len(charges[place])}, 0x{target:06X}u, {crossed}, "
                     f"0x{(then or {}).get(place, 0):06X}u}},")
        for count, writes in charges[place]:
            runs.append((count, len(bits)))
            bits += [(writes >> n) & 1 for n in range(count)]
    pool = [sum(bits[k + n] << n for n in range(8) if k + n < len(bits)) for k in range(0, len(bits), 8)] or [0]
    lines += ["};", f"const unsigned nes_timing_count = {len(charges)};", "",
              "/* each run: its cycles, and where their bits start in nes_writes (1: a write, 0: a read) */",
              "const NesRun nes_runs[] = {"]
    for k in range(0, len(runs), 8):
        lines.append("\t" + " ".join(f"{{{count}, {at}}}," for count, at in runs[k:k + 8]))
    lines += ["};", "", "const uint8_t nes_writes[] = {"]
    for k in range(0, len(pool), 16):
        lines.append("\t" + ", ".join(f"0x{b:02X}" for b in pool[k:k + 16]) + ",")
    lines += ["};", ""]
    return "\n".join(lines)


def header(entry):
    """The line a function's C starts with: where its code is in the ROM (the 8 KB bank, the CPU's address)."""
    return f"/* ${entry & 0xFFFF:04X}, bank {entry >> 16} */\n"


def write_c(rom_path, out_dir, names_path=None, symbols_path=None, tables_path=None):
    cart = cartridge.load(Path(rom_path).read_bytes())
    program, built, refused, flow, found, handlers, leaders = prepare(cart)
    if names_path:
        log(f"functions named from {Path(names_path).name}: {give_names({**built, **refused}, read_names(names_path, cart))}")
    names = {entry: function.name for entry, function in built.items()}
    names.update({entry: function.name for entry, function in refused.items()})
    before = sum(len(block.statements) for function in built.values() for block in function.blocks.values())
    arguments = {}
    for entry, signature in found.items():
        registers = {value[1] for value in signature.params - signature.results if value[0] == "r"}
        returned = next(iter(signature.results)) if len(signature.results) == 1 else None
        if returned is not None and returned[0] == "r" and returned in signature.params:
            registers.add(returned[1])
        arguments[entry] = registers
    whole, live_after, live_at_start = set(), {}, {}
    closed = set(handlers)
    cleanup.RESULT_BITS, cleanup.RESULT_PARTS = decompile.result_widths(built, found, flow, closed)
    charges = timing_out_of_the_way(built)
    with Stage("cleanup and expressions"):
        for entry, function in built.items():
            expressions.drop_repacks(function, flow)
            after, start = cleanup.eliminate(flow, function, found[entry].results, signatures.CONTEXT, arguments)
            expressions.tidy(function, flow, after, whole)
            results_of_calls = decompile.call_results(function, found, flow)
            if expressions.propagate_constants(function, results_of_calls, signatures.CONTEXT) \
                    | expressions.fold_kept_constants(function, results_of_calls, signatures.CONTEXT):
                after, start = cleanup.eliminate(flow, function, found[entry].results, signatures.CONTEXT, arguments)
                expressions.tidy(function, flow, after, whole)
            if expressions.inline_registers(function, flow, after, whole) | readable.inline_flags(function, flow, after):
                expressions.simplify_function(function)
            if expressions.switch_values(function, flow) | bool(readable.words_for_sums(function, flow)) \
                    | bool(readable.registers_for_temps(function, flow)):
                after, start = cleanup.eliminate(flow, function, found[entry].results, signatures.CONTEXT, arguments)
                expressions.tidy(function, flow, after, whole)
            knownbits.simplify(function, found[entry], signatures.CONTEXT, results_of_calls)
            readable.page_crossings(function)
            expressions.simplify_function(function)
            placed(function)
            live_after[entry] = after
            live_at_start[entry] = start
        results_of_calls = {entry: decompile.call_results(function, found, flow) for entry, function in built.items()}
        passed, handed = knownbits.across(built, found, signatures.CONTEXT, results_of_calls, closed)
        for entry, function in built.items():
            knownbits.simplify(function, found[entry], signatures.CONTEXT, results_of_calls[entry], passed.get(entry),
                               handed)
            expressions.simplify_function(function)
    if symbols_path is None:
        symbols_path = CORE.parents[1] / "build" / "empty_symbols.txt"
        symbols_path.parent.mkdir(parents=True, exist_ok=True)
        symbols_path.write_text("")
    known = disassemble.load_names(Path(symbols_path), {})
    emit.name_registers(known, cart)
    log(f"work RAM used as scratch, named temp_XXXX: {readable.scratch_names(built, known)}")
    if tables_path:
        log(f"tables named from {Path(tables_path).name}: {table_symbols(tables_path, cart, known)}")
    emit.use_memory_map(known, cart)
    with Stage("pointers"):
        typing = pointers.Program(built, flow, found,
                                  {entry: decompile.call_results(function, found, flow)
                                   for entry, function in built.items()},
                                  signatures.CONTEXT, known.targets, {}, {})
        fields, accesses = typing.run()
    through = [(hit[1], hit[2]) for found_fields in fields.values() for hit in found_fields.values()
               if hit[0] == "global"]
    named = memory.Memory(known, memory.accesses_of(built.values()) + through, {})
    always = {entry: set(summary.always) for entry, summary in flow.summaries.items()}
    from decompiler import emit as decompiler_emit

    emitter = emit.NesEmitter(built, found, names, named, always, pointers.Layouts(accesses, known))
    emitter.register_names = {}
    emitter.writes = {entry: set(summary.writes) for entry, summary in flow.summaries.items()}
    emitter.param_pointers = {}
    emitter.result_bits = dict(cleanup.RESULT_BITS)
    emitter.flow = flow
    emitter.data_labels = {}
    emitter.code_labels = {}
    emitter.comments = {}
    emitter.constants = {}
    emitter.replaced = {}
    emitter.param_names, emitter.result_names, emitter.local_sites, emitter.local_names = {}, {}, {}, {}
    emitter.flag_names = decompiler_emit.inherited_flag_names(built, found, flow, {}, live_after)
    emitter.flag_names_given = set()
    with Stage("writing the C"):
        for entry, function in built.items():
            structure.split_loop_entries(function, (live_after[entry], fields[entry]))
        # (the registers named by their roles, m6502/roles.py: the objects' arrays, from the whole program)
        emitter.role_symbols = roles.Symbols(named)
        emitter.role_objects = roles.object_arrays(built, emitter.role_symbols)
        log(f"work RAM arrays that are objects' columns: {len(emitter.role_objects)}, objects "
            + ", ".join(sorted(set(emitter.role_objects.values()))))
        writers = {entry: emit.NesWriter(emitter, function, live_after[entry], fields[entry], live_at_start[entry])
                   for entry, function in built.items()}
        decompiler_emit.PARAMS_FROM_CALLERS = True
        decompile.name_params_by_use(emitter, writers, lambda entry: emit.NesWriter(
            emitter, built[entry], live_after[entry], fields[entry], live_at_start[entry]))
        texts, problems = {}, []
        for entry, writer in writers.items():
            try:
                texts[entry] = writer.write()
            except (decompiler_emit.EmitError, GotoError) as problem:
                problems.append((entry, str(problem)))
            except Exception as problem:                                    # noqa: BLE001 (listed, not hidden)
                problems.append((entry, f"{type(problem).__name__}: {problem}"))
        for entry, problem in problems:
            returned = emitter.returned(entry)
            texts[entry] = (f"/* {problem[:150].replace('*/', '* /')} */\n{emitter.prototype(entry)}\n{{\n"
                            f"\tnot_decompiled(0x{entry & 0xFFFF:04X}u);\n"
                            + ("\treturn 0;\n" if returned is not None else "") + "}\n")
        emitter.shared_results = decompiler_emit.shared_results(texts.values())
        for entry in texts:
            if entry in writers and entry not in dict(problems) and emitter.shared_results.get(emitter.names.get(entry)):
                texts[entry] = writers[entry].write()
    then, texts = chained_blocks(texts)
    log(f"blocks started with the one before them (timing.c's then): {len(then)}")
    # refused functions: a C function that calls the core, so their callers' prototypes hold
    domain_of = domains.classify(built, handlers + [place_of(cart, cart.vectors()["reset"])],
                                 cart.mapper != cartridge.NROM)
    log("domains: " + ", ".join(f"{domain} {count}" for domain, count in Counter(domain_of.values()).most_common()))
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    for stale in out_dir.rglob("*.c"):
        stale.unlink()
    files = {}
    for entry in sorted(texts):
        files.setdefault(f"{domain_of.get(entry, 'game')}/bank_{entry >> 16:02X}.c", []).append(entry)
    prototypes = []
    for name, entries in sorted(files.items(), key=lambda item: (domains.DOMAINS.index(item[0].split("/")[0]),
                                                                 item[0])):
        prototypes.append(f"/* {name} */")
        prototypes += [emitter.prototype(entry) + ";" for entry in entries]
        (out_dir / name).parent.mkdir(exist_ok=True)
        (out_dir / name).write_text(
            "/* Generated by tools/core/nes/decompile_6502.py from the game's ROM: do not edit, and do not commit */\n"
            "#include \"game.h\"\n\n" + "\n".join(header(entry) + texts[entry] for entry in entries) + "\n",
            encoding="ascii")
    inside = set(program.found.result.instructions)
    starts = translate_6502.leaders(program.found.result) & inside
    (out_dir / "timing.c").write_text(timing_c(charges, branches(program.found.result, starts), then), encoding="ascii")
    (out_dir / "vectors.c").write_text(vectors_c(cart, built, refused, emitter), encoding="ascii")
    with open(out_dir / "leaders.txt", "w") as handle:
        for place in sorted(inside):
            handle.write(f"{place:06X} {'L' if place in starts else '-'}\n")
    (out_dir / "game.h").write_text(
        "/* Generated by tools/core/nes/decompile_6502.py from the game's ROM: do not edit, and do not commit */\n"
        "#ifndef NES_GAME_H\n#define NES_GAME_H\n\n#include \"nes_runtime.h\"\n\n"
        + "\n".join(named.declarations()) + "\n\n" + "\n".join(emitter.layouts.declarations()) + "\n\n"
        + "\n".join(prototypes) + "\n\n#endif\n", encoding="ascii")
    left = sum(len(block.statements) for function in built.values() for block in function.blocks.values())
    gotos = sum(text.count("goto ") for text in texts.values())
    core_calls = sum(text.count("core_call(") + text.count("core_call_at(") for text in texts.values())
    log(f"functions:  {len(texts)} written in {out_dir}, {len(problems)} not, {len(refused)} the stack pass "
        f"refuses (the core runs them: {core_calls} calls in the C)")
    kinds = Counter(re.sub(r"0x[0-9A-Fa-f]+|\b[0-9A-F]{4,6}\b|[+-]\d+", "N", problem.split(": ", 1)[-1])[:90]
                    for entry, problem in problems)
    for kind, number in kinds.most_common(30):
        example = next(names[entry] for entry, problem in problems
                       if re.sub(r"0x[0-9A-Fa-f]+|\b[0-9A-F]{4,6}\b|[+-]\d+", "N", problem.split(": ", 1)[-1])[:90] == kind)
        log(f"  {number:5}  {kind}   ({example})")
    log(f"statements: {left} ({before - left} dead ones removed)")
    log(f"gotos:      {gotos}")
    log(f"lines:      {sum(text.count(chr(10)) for text in texts.values())}")
    return 0


def check(rom_path):
    cart = cartridge.load(Path(rom_path).read_bytes())
    program, built, refused, flow, found, handlers, leaders = prepare(cart)
    log(f"functions: {len(built)} built, {len(refused)} refused by the stack pass")
    params = Counter(len(found[entry].params) for entry in built)
    results = Counter(len(found[entry].results) for entry in built)
    log("parameters per function: " + ", ".join(f"{k}: {v}" for k, v in sorted(params.items())))
    log("results per function:    " + ", ".join(f"{k}: {v}" for k, v in sorted(results.items())))
    return 0


CACHE = DISCOVERY_KEY = FAILURES = None      # (main's --cache, and where the functions that do not build go)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("rom")
    parser.add_argument("--check", action="store_true")
    parser.add_argument("--out")
    parser.add_argument("--names", help="names for functions: lines 'PLACE NAME'")
    parser.add_argument("--symbols", help="names for memory: symbols.txt's var lines (disassemble.load_names)")
    parser.add_argument("--tables", help="names for the ROM's tables: lines 'PLACE NAME'")
    parser.add_argument("--checks", action="store_true",
                        help="a switch over a jump's targets stops at a target the discovery did not find "
                             "(invalid_jump)")
    parser.add_argument("--cache", help="the discovery's result, kept in FILE for the next run of the same ROM and "
                                        "discovery (made when missing or stale)")
    arguments = parser.parse_args()
    global CACHE, DISCOVERY_KEY, FAILURES
    CACHE = arguments.cache
    if CACHE:
        # (the ROM's bytes and the discovery's code: a change to either makes the kept result stale)
        digest = hashlib.sha1(open(arguments.rom, "rb").read())
        for module in (discover, translate_6502):
            digest.update(open(module.__file__, "rb").read())
        for name in sorted(os.listdir(os.path.dirname(discover.__file__))):
            if name.endswith(".py") and name not in ("function.py", "emit.py", "readable.py", "roles.py"):
                digest.update(open(os.path.join(os.path.dirname(discover.__file__), name), "rb").read())
        DISCOVERY_KEY = digest.hexdigest()
    if arguments.out:
        FAILURES = os.path.join(arguments.out, "not_built.txt")
        os.makedirs(arguments.out, exist_ok=True)
    sys.setrecursionlimit(100000)
    from decompiler import emit as decompiler_emit
    decompiler_emit.CHECKED_JUMPS = arguments.checks
    if arguments.check:
        return check(arguments.rom)
    if arguments.out:
        return write_c(arguments.rom, arguments.out, arguments.names, arguments.symbols, arguments.tables)
    raise SystemExit("--check or --out")


if __name__ == "__main__":
    sys.exit(main())
