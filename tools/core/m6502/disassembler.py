# license:BSD-3-Clause
# copyright-holders:Olivier Galibert
"""
Name:        disassembler.py
Description: Ricoh 2A03 (the NES's CPU: an NMOS 6502 without decimal mode) instruction decoder with structured
             operands

Ported from MAME src/devices/cpu/m6502/m6502d.cpp (m6502_base_disassembler::disassemble) with the 2A03's opcode
table, drp2a03.lst (rp2a03_disassembler; nes/oracle/mame/m6502/). The text of every instruction matches MAME's
output exactly: nes/oracle/compare_6502_with_mame.py runs MAME's own disassembler (oracle_rp2a03) and diffs both,
at every offset of every ROM as the CPU sees it, and of an image of every opcode with operands of each kind. On
top of the text, every instruction carries its decoded operand and its control flow, which is what the tools that
analyze the program work with.

All 256 opcodes decode, the unofficial ones as the 2A03 runs them (MAME's names: slo rla sre rra sax lax dcp isb
anc asr arr ane lxa sbx sha shs shx shy las, the multi-byte nops; kil for the twelve that jam the CPU). The 2A03
has the D flag (SED and CLD set and clear it, PHP pushes it) but no decimal mode: MAME's table names its
arithmetic adc_nd, sbc_nd, rra_nd, isb_nd, arr_nd; the mnemonic drops the '_nd' (Instruction.state keeps it).

Addresses: the CPU sees 64 KB. decode() takes a 'mem' with read8(address) of a 16-bit CPU address (the view of
a cartridge's banks: m6502/cartridge.py) and the instruction's 16-bit address; the program counter wraps at
16 bits. 'bank' is only carried into Instruction.address (bank << 16 | address, the instruction's place: see
cartridge.py); every other address an instruction names (its target, its operand) is a 16-bit CPU address.

MAME's text, reproduced as it is (it is what the comparison checks):
- mnemonics in lower case; an indexed operand has a space after the comma ('lda $0300, x', '($10), y',
  '($10, x)'); the accumulator form of the shifts is 'asl a';
- a relative branch prints its 16-bit target;
- BRK is one byte (MAME's table: brk_imp), although the CPU pushes the address past a second, signature, byte;
- kil (the jamming opcodes) prints alone, one byte.

Control flow (Instruction.flow and Instruction.target):
- the eight conditional branches are branches;
- JMP abs (4C) is a jump to its address; JMP (abs) (6C) a jump with no target (the pointer's high byte is read
  from the start of the same page when the pointer is at $xxFF: the NMOS 6502's wrap, the lift's business);
- JSR (20) is a call;
- RTS and RTI are returns;
- BRK is a trap: the CPU goes through the IRQ/BRK vector, and an RTI comes back two bytes past the BRK;
- kil halts the CPU: it never falls through;
- everything else is normal.

Operand modes (Operand.mode, with MAME's addressing mode in brackets):
    implied         (imp, non) no operand
    accumulator     (acc) the accumulator
    immediate       (imm) 'value'
    zero_page       (zpg) 'value' the address in page 0
    zero_page_x     (zpx), zero_page_y (zpy) the same, indexed (wrapping in page 0)
    absolute        (aba, adr) 'value' the 16-bit address
    absolute_x      (abx), absolute_y (aby) the same, indexed
    indirect_x      (idx) ($zp, x): 'value' the zero page address
    indirect_y      (idy) ($zp), y
    indirect        (ind) JMP ($abs): 'value' the pointer's address
    relative        (rel) 'value' the signed offset, 'target' the 16-bit address
"""
from dataclasses import dataclass, field

FLOW_NORMAL = "normal"
FLOW_JUMP = "jump"            # unconditional, never falls through
FLOW_BRANCH = "branch"        # falls through or goes to the target
FLOW_CALL = "call"            # goes to the target and comes back to the next instruction
FLOW_RETURN = "return"
FLOW_TRAP = "trap"            # BRK: through the vector, and back two bytes past it
FLOW_HALT = "halt"            # kil: the CPU jams
FLOW_INVALID = "invalid"      # never on the 2A03; kept so that the tools shared with the other CPUs see it

# MAME's drp2a03.lst: opcode -> MAME's state name (mnemonic, '_nd' for no decimal mode, addressing mode)
_TABLE = """
brk_imp     ora_idx     kil_non     slo_idx     nop_zpg     ora_zpg     asl_zpg     slo_zpg
php_imp     ora_imm     asl_acc     anc_imm     nop_aba     ora_aba     asl_aba     slo_aba
bpl_rel     ora_idy     kil_non     slo_idy     nop_zpx     ora_zpx     asl_zpx     slo_zpx
clc_imp     ora_aby     nop_imp     slo_aby     nop_abx     ora_abx     asl_abx     slo_abx
jsr_adr     and_idx     kil_non     rla_idx     bit_zpg     and_zpg     rol_zpg     rla_zpg
plp_imp     and_imm     rol_acc     anc_imm     bit_aba     and_aba     rol_aba     rla_aba
bmi_rel     and_idy     kil_non     rla_idy     nop_zpx     and_zpx     rol_zpx     rla_zpx
sec_imp     and_aby     nop_imp     rla_aby     nop_abx     and_abx     rol_abx     rla_abx
rti_imp     eor_idx     kil_non     sre_idx     nop_zpg     eor_zpg     lsr_zpg     sre_zpg
pha_imp     eor_imm     lsr_acc     asr_imm     jmp_adr     eor_aba     lsr_aba     sre_aba
bvc_rel     eor_idy     kil_non     sre_idy     nop_zpx     eor_zpx     lsr_zpx     sre_zpx
cli_imp     eor_aby     nop_imp     sre_aby     nop_abx     eor_abx     lsr_abx     sre_abx
rts_imp     adc_nd_idx  kil_non     rra_nd_idx  nop_zpg     adc_nd_zpg  ror_zpg     rra_nd_zpg
pla_imp     adc_nd_imm  ror_acc     arr_nd_imm  jmp_ind     adc_nd_aba  ror_aba     rra_nd_aba
bvs_rel     adc_nd_idy  kil_non     rra_nd_idy  nop_zpx     adc_nd_zpx  ror_zpx     rra_nd_zpx
sei_imp     adc_nd_aby  nop_imp     rra_nd_aby  nop_abx     adc_nd_abx  ror_abx     rra_nd_abx
nop_imm     sta_idx     nop_imm     sax_idx     sty_zpg     sta_zpg     stx_zpg     sax_zpg
dey_imp     nop_imm     txa_imp     ane_imm     sty_aba     sta_aba     stx_aba     sax_aba
bcc_rel     sta_idy     kil_non     sha_idy     sty_zpx     sta_zpx     stx_zpy     sax_zpy
tya_imp     sta_aby     txs_imp     shs_aby     shy_abx     sta_abx     shx_aby     sha_aby
ldy_imm     lda_idx     ldx_imm     lax_idx     ldy_zpg     lda_zpg     ldx_zpg     lax_zpg
tay_imp     lda_imm     tax_imp     lxa_imm     ldy_aba     lda_aba     ldx_aba     lax_aba
bcs_rel     lda_idy     kil_non     lax_idy     ldy_zpx     lda_zpx     ldx_zpy     lax_zpy
clv_imp     lda_aby     tsx_imp     las_aby     ldy_abx     lda_abx     ldx_aby     lax_aby
cpy_imm     cmp_idx     nop_imm     dcp_idx     cpy_zpg     cmp_zpg     dec_zpg     dcp_zpg
iny_imp     cmp_imm     dex_imp     sbx_imm     cpy_aba     cmp_aba     dec_aba     dcp_aba
bne_rel     cmp_idy     kil_non     dcp_idy     nop_zpx     cmp_zpx     dec_zpx     dcp_zpx
cld_imp     cmp_aby     nop_imp     dcp_aby     nop_abx     cmp_abx     dec_abx     dcp_abx
cpx_imm     sbc_nd_idx  nop_imm     isb_nd_idx  cpx_zpg     sbc_nd_zpg  inc_zpg     isb_nd_zpg
inx_imp     sbc_nd_imm  nop_imp     sbc_nd_imm  cpx_aba     sbc_nd_aba  inc_aba     isb_nd_aba
beq_rel     sbc_nd_idy  kil_non     isb_nd_idy  nop_zpx     sbc_nd_zpx  inc_zpx     isb_nd_zpx
sed_imp     sbc_nd_aby  nop_imp     isb_nd_aby  nop_abx     sbc_nd_abx  inc_abx     isb_nd_abx
"""
STATES = tuple(_TABLE.split())
assert len(STATES) == 256
# opcode -> (mnemonic, MAME's addressing mode)
OPCODES = tuple((state.split("_")[0], state.split("_")[-1]) for state in STATES)

# The operand's length and MAME's text for each mode
LENGTHS = {"non": 1, "imp": 1, "acc": 1, "imm": 2, "zpg": 2, "zpx": 2, "zpy": 2, "idx": 2, "idy": 2, "rel": 2,
           "aba": 3, "adr": 3, "abx": 3, "aby": 3, "ind": 3}
_FORMATS = {"acc": " a", "imm": " #${:02x}", "zpg": " ${:02x}", "zpx": " ${:02x}, x", "zpy": " ${:02x}, y",
            "idx": " (${:02x}, x)", "idy": " (${:02x}), y", "aba": " ${:04x}", "adr": " ${:04x}",
            "abx": " ${:04x}, x", "aby": " ${:04x}, y", "ind": " (${:04x})", "rel": " ${:04x}"}
MODE_NAMES = {"non": "implied", "imp": "implied", "acc": "accumulator", "imm": "immediate", "zpg": "zero_page",
              "zpx": "zero_page_x", "zpy": "zero_page_y", "aba": "absolute", "adr": "absolute",
              "abx": "absolute_x", "aby": "absolute_y", "idx": "indirect_x", "idy": "indirect_y",
              "ind": "indirect", "rel": "relative"}

CONDITIONAL_BRANCHES = {"bpl", "bmi", "bvc", "bvs", "bcc", "bcs", "bne", "beq"}
# The opcodes the 6502's designers documented (the rest are the 2A03's unofficial ones, which it runs too)
OFFICIAL = frozenset(
    i for i, (name, mode) in enumerate(OPCODES)
    if name in {"adc", "and", "asl", "bcc", "bcs", "beq", "bit", "bmi", "bne", "bpl", "brk", "bvc", "bvs", "clc",
                "cld", "cli", "clv", "cmp", "cpx", "cpy", "dec", "dex", "dey", "eor", "inc", "inx", "iny", "jmp",
                "jsr", "lda", "ldx", "ldy", "lsr", "ora", "pha", "php", "pla", "plp", "rol", "ror", "rti", "rts",
                "sbc", "sec", "sed", "sei", "sta", "stx", "sty", "tax", "tay", "tsx", "txa", "txs", "tya"}
    and i != 0xEB) | {0xEA}


@dataclass
class Operand:
    mode: str
    value: int = None
    target: int = None


@dataclass
class Instruction:
    address: int              # the place: bank << 16 | the 16-bit CPU address
    opcode: int
    length: int
    mnemonic: str
    text: str                 # MAME's
    operand: Operand
    flow: str = FLOW_NORMAL
    target: int = None        # 16-bit CPU address, where flow goes when it is known from the instruction alone
    state: str = ""           # MAME's state name (adc_nd_idx)
    raw: bytes = field(default=b"", repr=False)

    @property
    def pc(self):
        return self.address & 0xFFFF

    @property
    def official(self):
        return self.opcode in OFFICIAL


class FlatMemory:
    """64 KB as the CPU sees it from one image laid at 'base'; a place nothing maps reads FF."""

    def __init__(self, image=b"", base=0):
        self.image = bytes(image)
        self.base = base

    def read8(self, address):
        offset = (address & 0xFFFF) - self.base
        return self.image[offset] if 0 <= offset < len(self.image) else 0xFF


def _signed8(value):
    return value - 0x100 if value & 0x80 else value


def decode(mem, address, bank=0):
    """Decode the instruction at the 16-bit 'address' (mem.read8 takes 16-bit CPU addresses); 'bank' goes into
    Instruction.address (the place)."""
    pc = address & 0xFFFF

    def byte(i):
        return mem.read8((pc + i) & 0xFFFF)

    opcode = byte(0)
    name, mode = OPCODES[opcode]
    length = LENGTHS[mode]
    operand = Operand(MODE_NAMES[mode])
    text = name
    flow = FLOW_NORMAL
    target = None

    if length == 2:
        operand.value = byte(1)
    elif length == 3:
        operand.value = byte(1) | byte(2) << 8
    if mode == "rel":
        offset = _signed8(operand.value)
        operand.value = offset
        operand.target = target = (pc + 2 + offset) & 0xFFFF
        text += _FORMATS[mode].format(target)
        flow = FLOW_BRANCH
    elif mode in _FORMATS:
        text += _FORMATS[mode].format(operand.value) if operand.value is not None else _FORMATS[mode]

    if name == "jmp":
        flow = FLOW_JUMP
        if mode == "adr":
            target = operand.value
    elif name == "jsr":
        flow = FLOW_CALL
        target = operand.value
    elif name in ("rts", "rti"):
        flow = FLOW_RETURN
    elif name == "brk":
        flow = FLOW_TRAP
    elif name == "kil":
        flow = FLOW_HALT

    raw = bytes(byte(i) for i in range(length))
    return Instruction(((bank & 0xFF) << 16) | pc, opcode, length, name, text, operand, flow, target,
                       STATES[opcode], raw)
