"""
Name:        interpreter.py
Description: runs the IR of lifted 2A03 instructions on a model of the CPU and its memory, access by access: the
             half of the lift's check that is not the oracle's core

A Machine holds what the IR reads and writes: the registers as m6502/lift.py numbers them, the flags, and the 64 KB
the CPU sees: the bytes written so far, and elsewhere pattern(seed, address), which the oracle
(nes/oracle/oracle_rp2a03_step.cpp) computes the same way. Every bus access is listed the way the oracle lists the
core's: ('R' or 'W', the address, the byte), the instruction's own fetches and its dummy reads among the reads.
Since the 6502 accesses the bus on every cycle, len(accesses) is the instruction's cycles.
"""
from v60 import ir

from . import lift


def mask(bits):
    return (1 << bits) - 1


def pattern(seed, address):
    """What memory holds where nothing wrote (splitmix64 of the seed and the address, its low byte)."""
    z = (seed * 0x9E3779B97F4A7C15 + address * 0xBF58476D1CE4E5B9 + 0x94D049BB133111EB) & 0xFFFFFFFFFFFFFFFF
    z = ((z ^ (z >> 30)) * 0xBF58476D1CE4E5B9) & 0xFFFFFFFFFFFFFFFF
    z = ((z ^ (z >> 27)) * 0x94D049BB133111EB) & 0xFFFFFFFFFFFFFFFF
    return (z ^ (z >> 31)) & 0xFF


class Machine:
    """The registers, the flags and the 64 KB the IR works on, and the bus accesses it makes."""

    def __init__(self, registers, flags, seed=0, written=None, read8=None):
        self.regs = list(registers)
        self.flags = dict(flags)
        self.seed = seed
        self.written = dict(written or {})
        self.read8 = read8          # what memory holds where nothing wrote, if not the pattern
        self.accesses = []
        self.halted = False

    def byte(self, address):
        address &= 0xFFFF
        value = self.written.get(address)
        if value is not None:
            return value
        return self.read8(address) if self.read8 is not None else pattern(self.seed, address)

    def load(self, address):
        address &= 0xFFFF
        value = self.byte(address)
        self.accesses.append(("R", address, value))
        return value

    def store(self, address, value):
        address &= 0xFFFF
        value &= 0xFF
        self.accesses.append(("W", address, value))
        self.written[address] = value

    def effect(self, name, args):
        if name in ("fetch", "dummy_read"):
            self.load(args[0])
        elif name == "dummy_read_if":
            if args[0]:
                self.load(args[1])
        elif name == "halt":
            self.halted = True
        else:
            raise ValueError(f"unknown effect {name}")

    def evaluate(self, node, temps):
        if isinstance(node, ir.Const):
            return node.value
        if isinstance(node, ir.Reg):
            return self.regs[node.index] & mask(node.bits)
        if isinstance(node, ir.Flag):
            return self.flags[node.name]
        if isinstance(node, ir.Temp):
            return temps[node.name]
        if isinstance(node, ir.Load):
            return self.load(self.evaluate(node.address, temps))
        if isinstance(node, ir.Op):
            return self.operator(node, temps)
        raise TypeError(f"not an expression: {node!r}")

    def operator(self, node, temps):
        name, bits = node.name, node.bits
        if name == "select":
            condition = self.evaluate(node.args[0], temps)
            return self.evaluate(node.args[1] if condition else node.args[2], temps)
        args = [self.evaluate(arg, temps) for arg in node.args]
        full = mask(bits)
        if name == "add":
            return (args[0] + args[1]) & full
        if name == "sub":
            return (args[0] - args[1]) & full
        if name == "and":
            return args[0] & args[1] & full
        if name == "or":
            return (args[0] | args[1]) & full
        if name == "xor":
            return (args[0] ^ args[1]) & full
        if name == "not":
            return ~args[0] & full
        if name in ("shl", "shr"):
            count = args[1] & 31
            return ((args[0] << count) if name == "shl" else (args[0] & full) >> count) & full
        if name in ("eq", "ne", "ult", "ule"):
            width = node.args[0].bits
            a, b = args[0] & mask(width), args[1] & mask(width)
            return int({"eq": a == b, "ne": a != b, "ult": a < b, "ule": a <= b}[name])
        if name in ("zext", "trunc"):
            return args[0] & full
        raise ValueError(f"unknown operator {name}")

    def run(self, lifter):
        """Runs one lifted instruction; returns the 16-bit address of the next one and sets PC to it (after KIL,
        the address the jammed CPU stays at: the byte after the opcode, as MAME leaves PC)."""
        temps = {}
        for statement in lifter.statements:
            if isinstance(statement, ir.SetTemp):
                temps[statement.temp.name] = self.evaluate(statement.value, temps) & mask(statement.temp.bits)
            elif isinstance(statement, ir.SetReg):
                self.regs[statement.index] = self.evaluate(statement.value, temps) & mask(
                    lift.REGISTER_BITS[statement.index])
            elif isinstance(statement, ir.SetFlag):
                self.flags[statement.name] = self.evaluate(statement.value, temps) & 1
            elif isinstance(statement, ir.Store):
                address = self.evaluate(statement.address, temps)
                self.store(address, self.evaluate(statement.value, temps))
            elif isinstance(statement, ir.Effect):
                self.effect(statement.name, [self.evaluate(arg, temps) for arg in statement.args])
            else:
                raise TypeError(f"not a statement: {statement!r}")
        control = lifter.control
        if control.kind == "halt":
            following = (lifter.pc + 2) & 0xFFFF
        elif control.kind == "next":
            following = lifter.next_address
        elif control.kind in ("goto", "call"):
            following = control.target
        elif control.kind == "branch":
            following = control.target if self.evaluate(control.condition, temps) else lifter.next_address
        else:
            following = self.evaluate(control.address, temps)
        following &= 0xFFFF
        self.regs[lift.PC] = following
        return following
