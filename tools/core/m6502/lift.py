"""
Name:        lift.py
Description: translates 2A03 instructions into IR statements that make the CPU's bus accesses cycle by cycle

Every opcode becomes IR (v60/ir.py, the core's IR), read from the instruction's bytes: its memory read and
written one byte at a time, at the addresses and in the order the 2A03 makes them, every flag set as it sets
them. The 6502 touches the bus on every cycle, so an instruction's accesses are its cycles: besides the reads
and writes the instruction is for, it makes these, which matter on the NES (a read of $2002 or $2007, or a write
to a mapper register, does something) and take their cycle:

    fetch ADDRESS           a read of the program: the opcode, the operands, and the dummy read of the byte after
                            the opcode that one-byte instructions make (the value is a constant of the lift)
    dummy_read ADDRESS      a read whose value is dropped: the zero page base before indexing ((zp,x), zp,x),
                            the stack before a pull, the address with the unfixed high byte (abs,x and (zp),y
                            stores and read-modify-writes)
    dummy_read_if C ADDRESS the same where C holds: an indexed read that crosses a page; a taken branch's
                            fetch of the next opcode, and its fetch at the uncorrected address when it crosses
    halt                    KIL: the CPU jams (it reads $FFFF, $FFFE, $FFFE, then $FFFF for ever)

A read-modify-write writes the byte it read back before it writes the result (two Stores), as the NMOS 6502 does.

The model is MAME's NMOS 6502 with the 2A03's table (om6502.lst, orp2a03.lst: hardware-verified, visual6502), which
nes/oracle/compare_6502_lift.py runs one instruction at a time (oracle_rp2a03_step) against this IR run by
m6502/interpreter.py, from random states, comparing the registers, the flags and every access in order. The
unstable unofficial opcodes (ANE $8B, LXA $AB, LAS $BB, and the high-byte ANDs of SHA, SHX, SHY, SHS) are lifted
as MAME has them; the reference emulator decides in the end.

The 2A03 has no decimal mode: ADC and SBC are binary whatever D says (SED and CLD still set and clear D, and PHP
pushes it). Interrupts are not part of an instruction's IR (whoever runs it takes them between instructions).

Registers: A 0, X 1, Y 2, S 3 (8 bits; the stack is at $0100 + S), PC 4 (16 bits; written by whoever runs the IR,
from the instruction's Control, never by statements). Flags: n v d i z c. P as pushed: n v 1 B d i z c, B set by
PHP and BRK. Memory: Loads and Stores of 8 bits at 16-bit addresses.

Control is the instruction's Control: how execution goes on, every address a 16-bit CPU address.
"""
from dataclasses import dataclass, field

from v60 import ir

from . import disassembler as dis

A, X, Y, S, PC = range(5)
REGISTER_BITS = {A: 8, X: 8, Y: 8, S: 8, PC: 16}
REGISTER_NAMES = ("A", "X", "Y", "S", "PC")
FLAGS = ("n", "v", "d", "i", "z", "c")
FLAG_BITS = {"n": 7, "v": 6, "d": 3, "i": 2, "z": 1, "c": 0}
VECTOR_NMI, VECTOR_RESET, VECTOR_IRQ = 0xFFFA, 0xFFFC, 0xFFFE


class Unsupported(Exception):
    pass


@dataclass
class Control:
    """How execution goes on after an instruction (16-bit addresses).
    next     on to the next instruction
    goto     to 'target' (JMP abs)
    branch   to 'target' when 'condition' (1 bit) holds, else on (Bcc)
    call     to 'target' (JSR), the return address pushed by the statements
    jump     to the computed 'address' (JMP (abs), BRK)
    return   to the computed 'address' the statements pulled (RTS, RTI)
    halt     the CPU jams (KIL)
    """
    kind: str = "next"
    target: int = None
    address: object = None
    condition: object = None


def c(value, bits=16):
    return ir.const(value, bits)


def reg(index):
    return ir.Reg(index, REGISTER_BITS[index])


def flag(name):
    return ir.Flag(name)


def op(name, args, bits):
    return ir.op(name, args, bits)


def lnot(value):
    return op("eq", (value, c(0, value.bits)), 1)


def word(low, high):
    """A 16-bit address from two bytes."""
    return op("or", (ir.zext(low, 16), op("shl", (ir.zext(high, 16), c(8, 8)), 16)), 16)


def page_crossed(base, index):
    """Whether base (16 bits) + index (8 bits) leaves base's page."""
    return op("ult", (c(0xFF, 16), op("add", (op("and", (base, c(0xFF)), 16), ir.zext(index, 16)), 16)), 1)


def unfixed(base, index):
    """The address the 6502 reads before it carries into the high byte: base's page, the low byte added."""
    return op("or", (op("and", (base, c(0xFF00)), 16),
                     op("and", (op("add", (base, ir.zext(index, 16)), 16), c(0xFF)), 16)), 16)


@dataclass
class Lifter:
    instruction: object
    statements: list = field(default_factory=list)
    control: Control = field(default_factory=Control)
    temps: int = 0

    @property
    def pc(self):
        return self.instruction.address & 0xFFFF

    @property
    def next_address(self):
        return (self.pc + self.instruction.length) & 0xFFFF

    def byte(self, i):
        return self.instruction.raw[i]

    def word_operand(self):
        return self.byte(1) | self.byte(2) << 8

    # ---- statements ----

    def temp(self, value, bits=None):
        bits = bits or value.bits
        name = f"t{self.temps}"
        self.temps += 1
        self.statements.append(ir.SetTemp(ir.Temp(name, bits), value))
        return ir.Temp(name, bits)

    def set(self, index, value):
        bits = REGISTER_BITS[index]
        value = ir.trunc(value, bits) if value.bits > bits else ir.zext(value, bits)
        self.statements.append(ir.SetReg(index, value))

    def set_flag(self, name, value):
        self.statements.append(ir.SetFlag(name, value if value.bits == 1 else ir.trunc(value, 1)))

    def effect(self, name, *args):
        self.statements.append(ir.Effect(name, tuple(args)))

    def fetch(self, i):
        """A read of the program, i bytes from the opcode."""
        self.effect("fetch", c((self.pc + i) & 0xFFFF))

    def fetch_at(self, address):
        self.effect("fetch", address if not isinstance(address, int) else c(address & 0xFFFF))

    def dummy_read(self, address):
        self.effect("dummy_read", address)

    def dummy_read_if(self, condition, address):
        self.effect("dummy_read_if", condition, address)

    def read(self, address):
        return self.temp(ir.Load(address, 8))

    def write(self, address, value):
        self.statements.append(ir.Store(address, ir.trunc(value, 8) if value.bits > 8 else value, 8))

    # ---- the stack ----

    def stack_address(self):
        return op("or", (c(0x100), ir.zext(reg(S), 16)), 16)

    def push(self, value):
        self.write(self.stack_address(), value)
        self.set(S, op("sub", (reg(S), c(1, 8)), 8))

    def pull(self):
        """inc S, then read: the step after the dummy read at the old S."""
        self.set(S, op("add", (reg(S), c(1, 8)), 8))
        return self.read(self.stack_address())

    # ---- flags ----

    def zn(self, value):
        value = ir.trunc(value, 8) if value.bits > 8 else value
        self.set_flag("z", op("eq", (value, c(0, 8)), 1))
        self.set_flag("n", ir.bit(value, 7))

    def p(self, b):
        """P as pushed: bit 5 set, bit 4 'b'."""
        value = c(0x20 | (0x10 if b else 0), 8)
        for name in FLAGS:
            value = op("or", (value, op("shl", (ir.zext(flag(name), 8), c(FLAG_BITS[name], 8)), 8)), 8)
        return value

    def set_p(self, value):
        value = self.temp(value)
        for name in FLAGS:
            self.set_flag(name, ir.bit(value, FLAG_BITS[name]))

    # ---- addressing ----

    def address(self, mode, kind):
        """The operand's address (16 bits), after the cycles that make it. kind: 'read' (an indexed address
        that crosses a page reads the unfixed one first), 'write' and 'modify' (they always do)."""
        b1 = self.byte(1)
        self.fetch(1)
        if mode == "zpg":
            return c(b1)
        if mode in ("zpx", "zpy"):
            self.dummy_read(c(b1))
            index = reg(X if mode == "zpx" else Y)
            return op("and", (op("add", (c(b1), ir.zext(index, 16)), 16), c(0xFF)), 16)
        if mode == "idx":
            self.dummy_read(c(b1))
            pointer = op("add", (c(b1, 8), reg(X)), 8)
            low = self.read(ir.zext(pointer, 16))
            high = self.read(ir.zext(op("add", (pointer, c(1, 8)), 8), 16))
            return self.temp(word(low, high))
        if mode == "idy":
            low = self.read(c(b1))
            high = self.read(c((b1 + 1) & 0xFF))
            base = self.temp(word(low, high))
            return self.indexed(base, reg(Y), kind)
        self.fetch(2)
        operand = c(self.word_operand())
        if mode in ("aba", "adr"):
            return operand
        if mode in ("abx", "aby"):
            return self.indexed(operand, reg(X if mode == "abx" else Y), kind)
        raise Unsupported(f"addressing mode {mode}")

    def indexed(self, base, index, kind):
        if kind == "read":
            self.dummy_read_if(page_crossed(base, index), unfixed(base, index))
        else:
            self.dummy_read(unfixed(base, index))
        return self.temp(op("add", (base, ir.zext(index, 16)), 16))

    def operand(self, mode):
        """The value an operation reads: an immediate or memory."""
        if mode == "imm":
            self.fetch(1)
            return c(self.byte(1), 8)
        return self.read(self.address(mode, "read"))

    def implied(self):
        """The second cycle of a one-byte instruction: the byte after the opcode read and dropped."""
        self.fetch(1)

    # ---- arithmetic ----

    def adc(self, value):
        a = reg(A)
        total = self.temp(op("add", (op("add", (ir.zext(a, 16), ir.zext(value, 16)), 16),
                                     ir.zext(flag("c"), 16)), 16))
        result = self.temp(ir.trunc(total, 8))
        overflow = op("and", (op("and", (op("not", (op("xor", (a, value), 8),), 8), op("xor", (a, result), 8)),
                                 8), c(0x80, 8)), 8)
        self.set_flag("v", op("ne", (overflow, c(0, 8)), 1))
        self.set_flag("c", ir.bit(total, 8))
        self.set(A, result)
        self.zn(result)

    def sbc(self, value):
        self.adc(self.temp(op("xor", (value, c(0xFF, 8)), 8)))

    def compare(self, register_value, value):
        self.set_flag("c", op("ule", (value, register_value), 1))
        self.zn(op("sub", (register_value, value), 8))

    def shift(self, kind, value):
        """The result of ASL LSR ROL ROR on 'value', C set; Z and N left to the caller."""
        if kind == "asl":
            result, carry = op("shl", (value, c(1, 8)), 8), ir.bit(value, 7)
        elif kind == "lsr":
            result, carry = op("shr", (value, c(1, 8)), 8), ir.bit(value, 0)
        elif kind == "rol":
            result, carry = op("or", (op("shl", (value, c(1, 8)), 8), ir.zext(flag("c"), 8)), 8), ir.bit(value, 7)
        else:
            result = op("or", (op("shr", (value, c(1, 8)), 8), op("shl", (ir.zext(flag("c"), 8), c(7, 8)), 8)), 8)
            carry = ir.bit(value, 0)
        result = self.temp(result)
        self.set_flag("c", self.temp(carry))
        return result

    # ---- the instructions ----

    def lift(self):
        name, mode = dis.OPCODES[self.instruction.opcode]
        method = getattr(self, "op_" + name, None)
        if method is None:
            raise Unsupported(name)
        self.fetch(0)
        method(mode)
        return self

    # loads and stores
    def load(self, mode, *registers):
        value = self.operand(mode)
        for index in registers:
            self.set(index, value)
        self.zn(value)

    def op_lda(self, mode):
        self.load(mode, A)

    def op_ldx(self, mode):
        self.load(mode, X)

    def op_ldy(self, mode):
        self.load(mode, Y)

    def op_lax(self, mode):
        self.load(mode, A, X)

    def store(self, mode, value):
        self.write(self.address(mode, "write"), value)

    def op_sta(self, mode):
        self.store(mode, reg(A))

    def op_stx(self, mode):
        self.store(mode, reg(X))

    def op_sty(self, mode):
        self.store(mode, reg(Y))

    def op_sax(self, mode):
        self.store(mode, op("and", (reg(A), reg(X)), 8))

    # logic and arithmetic on A
    def logic(self, mode, operator):
        value = self.operand(mode)
        result = self.temp(op(operator, (reg(A), value), 8))
        self.set(A, result)
        self.zn(result)

    def op_and(self, mode):
        self.logic(mode, "and")

    def op_ora(self, mode):
        self.logic(mode, "or")

    def op_eor(self, mode):
        self.logic(mode, "xor")

    def op_adc(self, mode):
        self.adc(self.operand(mode))

    def op_sbc(self, mode):
        self.sbc(self.operand(mode))

    def op_cmp(self, mode):
        self.compare(reg(A), self.operand(mode))

    def op_cpx(self, mode):
        self.compare(reg(X), self.operand(mode))

    def op_cpy(self, mode):
        self.compare(reg(Y), self.operand(mode))

    def op_bit(self, mode):
        value = self.operand(mode)
        self.set_flag("z", op("eq", (op("and", (reg(A), value), 8), c(0, 8)), 1))
        self.set_flag("n", ir.bit(value, 7))
        self.set_flag("v", ir.bit(value, 6))

    # read-modify-write
    def modify(self, mode, compute):
        """compute(value) returns the result to write (and sets the flags)."""
        if mode == "acc":
            self.implied()
            result = compute(reg(A))
            self.set(A, result)
            return
        address = self.address(mode, "modify")
        value = self.read(address)
        self.write(address, value)
        result = compute(value)
        self.write(address, result)

    def shift_op(self, mode, kind):
        def compute(value):
            result = self.shift(kind, value)
            self.zn(result)
            return result
        self.modify(mode, compute)

    def op_asl(self, mode):
        self.shift_op(mode, "asl")

    def op_lsr(self, mode):
        self.shift_op(mode, "lsr")

    def op_rol(self, mode):
        self.shift_op(mode, "rol")

    def op_ror(self, mode):
        self.shift_op(mode, "ror")

    def step(self, mode, operator):
        def compute(value):
            result = self.temp(op(operator, (value, c(1, 8)), 8))
            self.zn(result)
            return result
        self.modify(mode, compute)

    def op_inc(self, mode):
        self.step(mode, "add")

    def op_dec(self, mode):
        self.step(mode, "sub")

    # the unofficial read-modify-writes
    def combined(self, mode, kind, then):
        def compute(value):
            if kind in ("inc", "dec"):
                result = self.temp(op("add" if kind == "inc" else "sub", (value, c(1, 8)), 8))
            else:
                result = self.shift(kind, value)
            then(result)
            return result
        self.modify(mode, compute)

    def op_slo(self, mode):
        self.combined(mode, "asl", lambda r: self.accumulate("or", r))

    def op_rla(self, mode):
        self.combined(mode, "rol", lambda r: self.accumulate("and", r))

    def op_sre(self, mode):
        self.combined(mode, "lsr", lambda r: self.accumulate("xor", r))

    def op_rra(self, mode):
        self.combined(mode, "ror", self.adc)

    def op_dcp(self, mode):
        self.combined(mode, "dec", lambda r: self.compare(reg(A), r))

    def op_isb(self, mode):
        self.combined(mode, "inc", self.sbc)

    def accumulate(self, operator, value):
        result = self.temp(op(operator, (reg(A), value), 8))
        self.set(A, result)
        self.zn(result)

    # the unofficial immediates
    def op_anc(self, mode):
        value = self.operand(mode)
        result = self.temp(op("and", (reg(A), value), 8))
        self.set(A, result)
        self.zn(result)
        self.set_flag("c", ir.bit(result, 7))

    def op_asr(self, mode):
        value = self.operand(mode)
        anded = self.temp(op("and", (reg(A), value), 8))
        self.set_flag("c", ir.bit(anded, 0))
        result = self.temp(op("shr", (anded, c(1, 8)), 8))
        self.set(A, result)
        self.zn(result)

    def op_arr(self, mode):
        value = self.operand(mode)
        anded = op("and", (reg(A), value), 8)
        result = self.temp(op("or", (op("shr", (anded, c(1, 8)), 8),
                                     op("shl", (ir.zext(flag("c"), 8), c(7, 8)), 8)), 8))
        self.set(A, result)
        self.zn(result)
        self.set_flag("c", ir.bit(result, 6))
        self.set_flag("v", op("xor", (ir.bit(result, 6), ir.bit(result, 5)), 1))

    def op_ane(self, mode):
        value = self.operand(mode)
        result = self.temp(op("and", (reg(A), op("and", (value, reg(X)), 8)), 8))
        self.set(A, result)
        self.zn(result)

    def op_lxa(self, mode):
        value = self.operand(mode)
        self.set(A, value)
        self.set(X, value)
        self.zn(value)

    def op_sbx(self, mode):
        value = self.operand(mode)
        anded = self.temp(op("and", (reg(X), reg(A)), 8))
        self.set_flag("c", op("ule", (value, anded), 1))
        result = self.temp(op("sub", (anded, value), 8))
        self.set(X, result)
        self.zn(result)

    def op_las(self, mode):
        value = self.operand(mode)
        self.set(A, op("or", (value, c(0x51, 8)), 8))
        self.set(X, c(0xFF, 8))
        self.zn(value)

    # the unofficial stores of a register ANDed with the address's high byte + 1
    def and_high_store(self, mode, value):
        if mode == "idy":
            b1 = self.byte(1)
            self.fetch(1)
            low = self.read(c(b1))
            high = self.read(c((b1 + 1) & 0xFF))
            base = self.temp(word(low, high))
            index = reg(Y)
        else:
            self.fetch(1)
            self.fetch(2)
            base = c(self.word_operand())
            index = reg(X if mode == "abx" else Y)
        self.dummy_read(unfixed(base, index))
        high_plus = op("add", (ir.trunc(op("shr", (base, c(8, 8)), 16), 8), c(1, 8)), 8)
        stored = self.temp(op("and", (value, high_plus), 8))
        summed = op("add", (base, ir.zext(index, 16)), 16)
        address = op("select", (page_crossed(base, index),
                                op("or", (op("and", (summed, c(0xFF)), 16),
                                          op("shl", (ir.zext(stored, 16), c(8, 8)), 16)), 16),
                                summed), 16)
        self.write(self.temp(address), stored)

    def op_sha(self, mode):
        self.and_high_store(mode, op("and", (reg(A), reg(X)), 8))

    def op_shx(self, mode):
        self.and_high_store(mode, reg(X))

    def op_shy(self, mode):
        self.and_high_store(mode, reg(Y))

    def op_shs(self, mode):
        anded = self.temp(op("and", (reg(A), reg(X)), 8))
        # (S takes A & X before the store; the stored value is A & X & (high + 1) as SHA's)
        self.set(S, anded)
        self.and_high_store(mode, anded)

    # index registers and transfers
    def implied_set(self, index, value):
        self.implied()
        value = self.temp(value)
        self.set(index, value)
        if index != S:
            self.zn(value)

    def op_inx(self, mode):
        self.implied_set(X, op("add", (reg(X), c(1, 8)), 8))

    def op_iny(self, mode):
        self.implied_set(Y, op("add", (reg(Y), c(1, 8)), 8))

    def op_dex(self, mode):
        self.implied_set(X, op("sub", (reg(X), c(1, 8)), 8))

    def op_dey(self, mode):
        self.implied_set(Y, op("sub", (reg(Y), c(1, 8)), 8))

    def op_tax(self, mode):
        self.implied_set(X, reg(A))

    def op_tay(self, mode):
        self.implied_set(Y, reg(A))

    def op_txa(self, mode):
        self.implied_set(A, reg(X))

    def op_tya(self, mode):
        self.implied_set(A, reg(Y))

    def op_tsx(self, mode):
        self.implied_set(X, reg(S))

    def op_txs(self, mode):
        self.implied_set(S, reg(X))

    # flags
    def set_flag_implied(self, name, value):
        self.implied()
        self.set_flag(name, c(value, 1))

    def op_clc(self, mode):
        self.set_flag_implied("c", 0)

    def op_sec(self, mode):
        self.set_flag_implied("c", 1)

    def op_cli(self, mode):
        self.set_flag_implied("i", 0)

    def op_sei(self, mode):
        self.set_flag_implied("i", 1)

    def op_cld(self, mode):
        self.set_flag_implied("d", 0)

    def op_sed(self, mode):
        self.set_flag_implied("d", 1)

    def op_clv(self, mode):
        self.set_flag_implied("v", 0)

    # the stack
    def op_pha(self, mode):
        self.implied()
        self.push(reg(A))

    def op_php(self, mode):
        self.implied()
        self.push(self.p(True))

    def op_pla(self, mode):
        self.implied()
        self.dummy_read(self.stack_address())
        value = self.pull()
        self.set(A, value)
        self.zn(value)

    def op_plp(self, mode):
        self.implied()
        self.dummy_read(self.stack_address())
        self.set_p(self.pull())

    # control
    def branch(self, condition):
        condition = self.temp(condition)
        self.fetch(1)
        target = self.instruction.target
        following = self.next_address
        self.dummy_read_if(condition, c(following))
        if (target ^ following) & 0xFF00:
            self.dummy_read_if(condition, c((following & 0xFF00) | (target & 0xFF)))
        self.control = Control("branch", target=target, condition=condition)

    def op_bpl(self, mode):
        self.branch(lnot(flag("n")))

    def op_bmi(self, mode):
        self.branch(flag("n"))

    def op_bvc(self, mode):
        self.branch(lnot(flag("v")))

    def op_bvs(self, mode):
        self.branch(flag("v"))

    def op_bcc(self, mode):
        self.branch(lnot(flag("c")))

    def op_bcs(self, mode):
        self.branch(flag("c"))

    def op_bne(self, mode):
        self.branch(lnot(flag("z")))

    def op_beq(self, mode):
        self.branch(flag("z"))

    def op_jmp(self, mode):
        self.fetch(1)
        self.fetch(2)
        if mode == "adr":
            self.control = Control("goto", target=self.instruction.target)
            return
        pointer = self.word_operand()
        low = self.read(c(pointer))
        high = self.read(c((pointer & 0xFF00) | ((pointer + 1) & 0xFF)))   # (the NMOS 6502's page wrap)
        self.control = Control("jump", address=self.temp(word(low, high)))

    def op_jsr(self, mode):
        self.fetch(1)
        self.dummy_read(self.stack_address())
        return_address = (self.pc + 2) & 0xFFFF
        self.push(c(return_address >> 8, 8))
        self.push(c(return_address & 0xFF, 8))
        self.fetch(2)
        self.control = Control("call", target=self.instruction.target)

    def op_rts(self, mode):
        self.implied()
        self.dummy_read(self.stack_address())
        low = self.pull()
        high = self.pull()
        pulled = self.temp(word(low, high))
        self.fetch_at(pulled)
        self.control = Control("return", address=self.temp(op("add", (pulled, c(1)), 16)))

    def op_rti(self, mode):
        self.implied()
        self.dummy_read(self.stack_address())
        self.set_p(self.pull())
        low = self.pull()
        high = self.pull()
        self.control = Control("return", address=self.temp(word(low, high)))

    def op_brk(self, mode):
        self.fetch(1)
        return_address = (self.pc + 2) & 0xFFFF
        self.push(c(return_address >> 8, 8))
        self.push(c(return_address & 0xFF, 8))
        self.push(self.p(True))
        low = self.read(c(VECTOR_IRQ))
        high = self.read(c(VECTOR_IRQ + 1))
        self.set_flag("i", c(1, 1))
        self.control = Control("jump", address=self.temp(word(low, high)))

    def op_kil(self, mode):
        self.fetch(1)
        for address in (0xFFFF, 0xFFFE, 0xFFFE):
            self.dummy_read(c(address))
        self.effect("halt")
        self.control = Control("halt")

    def op_nop(self, mode):
        if mode == "imp":
            self.implied()
        elif mode == "imm":
            self.fetch(1)
        else:
            self.read(self.address(mode, "read"))


def lift(mem, address, bank=0):
    """The Lifter (statements, control) of the instruction at the 16-bit 'address' (mem.read8 of 16-bit CPU
    addresses: a cartridge View)."""
    instruction = dis.decode(mem, address, bank)
    return Lifter(instruction).lift()


def lift_instruction(instruction):
    return Lifter(instruction).lift()
