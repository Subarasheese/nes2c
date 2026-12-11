"""
Name:        cartridge.py
Description: an NES cartridge's program ROM as the 2A03 sees it: which board, what each CPU address reads under
             a setting of the board's bank registers, how the CPU's writes change them, and the places code is
             keyed by

Which board: as the reference (nesref, tools/core/nes/reference/ares/board.c) chooses it, after ares's mia: the
dumps of this project (rom/, no header) by their SHA-1 (KNOWN, the table in PLAN.md), then ares's cartridge
database (nes/reference/famicom_db.tsv, from mia's Famicom.bml) by the SHA-256 of the dump without its header,
then the iNES / NES 2.0 header (mapper and submapper to ares's board name, as mia's analyzeINES; the sizes,
battery, mirroring). Mapper numbers stay the iNES ones (NROM 0, UXROM 2, MMC3 4...); a dump known only by the
database gets the number of its board's usual mapper.

The CPU sees the program in $8000-$FFFF through the board's windows, each 'unit' bytes long (8, 16 or 32 KB:
the smallest window the board switches). What the board does with the CPU's writes is data (BOARDS, below), one
Model per kind of board, for every board of ares's that maps the program by registers:
- Fields: the board's registers that decide the program's windows, each with its value at power-on (None where a
  program cannot rely on it; the window with the vectors is known at power-on as the reference has it), whether
  it is a mode (which window does what) or a bank, and its register number (the analysis's shadows name the
  register a byte of RAM keeps by it).
- Registers: which writes set which field, with what decoding:
    Latch     a write to an address that matches (address & mask == match, or a predicate of the address: the VRCs'
              address lines) sets a field to bits of the value (shift, width; into: bits of the field, the
              nibble registers); with the bus conflict, the value is ANDed with the ROM's byte written over
              (UxROM); the address itself can be the value (Action 52's latch)
    Indexed   MMC3's pair: a write to the select address keeps the value written (the register number, the mode
              bits), a write to the data address sets the field the number selects (Namco 118, RAMBO-1, the
              FME-7's command and parameter)
    Serial    MMC1's shift register: five one-bit writes, the fifth's address choosing the register; bit 7 resets
              it. A path that knows the value of the first write but not of the next four (A shifted right each
              time from a value the analysis lost) is taken to go on shifting that value: the serial idiom
- The windows: a function of the fields giving the 8 KB bank of the ROM in each 8 KB of $8000-$FFFF (None: not
  known, or RAM).
Banks (what the analysis follows along every path) is the tuple of the fields' values, in the model's order: for
NROM (), UxROM (bank,), MMC3 (last value written to the select register, R6, R7), MMC1 (control, CHR bank 0, PRG
bank, the shift register, its count, the sequence's first value). banks.windows gives the bank each window holds
(None: unknown). write() gives the Banks after a write of the CPU to the board.

Places: code is keyed by where it is in the ROM and at which CPU address it runs, the place
bank << 16 | address, 'bank' the 8 KB bank of the program ROM the address reads (its ROM offset >> 13, whatever
the board's window size), as the reference (nesref) names them in its traces (a Konami CPU program's places,
konami_cpu/analysis.py, done for the NES's windows). The same bytes at two CPU addresses are two places
(NROM-128's $8000 and $C000: an absolute address in the code means something else in each); a place outside the
ROM (RAM, $6000-$7FFF, the program ROM some boards map at $6000) is None.
"""
import hashlib
from dataclasses import dataclass, field
from pathlib import Path

NROM, MMC1, UXROM, CNROM, MMC3, MMC5, AXROM = 0, 1, 2, 3, 4, 5, 7
HORIZONTAL, VERTICAL, MAPPER_CONTROLLED = "horizontal", "vertical", "mapper"

# SHA-1 of a headerless dump -> (name, mapper, PRG size, CHR ROM size (0: 8 KB of CHR RAM), mirroring, work RAM at
# $6000-$7FFF)
KNOWN = {
    "facee9c577a5262dbe33ac4930bb0b58c8c037f7": ("Super Mario Bros. (World)", NROM, 0x8000, 0x2000, VERTICAL, False),
    "ba8d9227a0d02b62ee6cb9e691fa5a5134c303a8": ("Excitebike (Japan, USA) (En)", NROM, 0x4000, 0x2000, VERTICAL,
                                                 False),
    "6047e52929dfe8ed4708d325766ccb8d3d583c7d": ("Mega Man (USA)", UXROM, 0x20000, 0, VERTICAL, False),
    "ee09b857c90916edd92a20c463485a610b0a76fd": ("Castlevania (USA)", UXROM, 0x20000, 0, VERTICAL, False),
    "979494e7869ac7ab4815fdbd1dc99f893f713fbf": ("Contra (USA)", UXROM, 0x20000, 0, VERTICAL, False),
    "bb894d104c796f69ba16587eb66c0275f5c2fc02": ("Super Mario Bros. 3 (USA) (Rev 1)", MMC3, 0x40000, 0x20000,
                                                 MAPPER_CONTROLLED, True),
}
KNOWN_BOARDS = {NROM: "HVC-NROM-256", UXROM: "HVC-UNROM", MMC3: "HVC-TSROM"}
VECTORS = {"nmi": 0xFFFA, "reset": 0xFFFC, "irq": 0xFFFE}
DATABASE = Path(__file__).resolve().parents[1] / "nes" / "reference" / "famicom_db.tsv"


# ---- the boards' CPU side, as data ----

@dataclass(frozen=True)
class Field:
    name: str
    reset: object = None        # its value at power-on (None: not known)
    mode: bool = False          # a mode (kept when 'fixed' asks which windows never change), not a bank
    register: object = None     # its number for the analysis's shadows (None: no bank register)
    bank: int = 0               # a bank number of this window size: reduced modulo the ROM's count of them


@dataclass(frozen=True)
class Latch:
    """A write to a matching address sets 'field' to (value >> shift) & (2**width - 1), placed at bit 'into' of
    the field (the other bits kept); 'match' is (mask, value) or a predicate of the address."""
    match: object
    field: str
    shift: int = 0
    width: int = 8
    into: int = 0
    conflict: bool = False      # the bus conflict: the value ANDed with the ROM's byte written over
    from_address: bool = False  # the value is the address written to (its low byte is not used)
    when: object = None         # a predicate of the value written: the write sets the field only then

    def matches(self, address):
        if callable(self.match):
            return self.match(address)
        mask, value = self.match
        return address & mask == value


@dataclass(frozen=True)
class Indexed:
    """MMC3's pair: a write matching 'select' keeps its value in 'select_field'; one matching 'data' sets the field
    targets[select & index_mask] (with 'width' bits), or every target when the select register is not known."""
    select: tuple
    data: tuple
    select_field: str
    targets: dict
    index_mask: int = 7
    width: int = 8

    def matches(self, address):
        return any(address & mask == value for mask, value in (self.select, self.data))


@dataclass(frozen=True)
class Serial:
    """MMC1's shift register at the matching addresses: bit 7 resets it (and sets 'reset_mode' bits of the
    'mode_field'); five writes of bit 0 fill it, the fifth's address bits 'selector' choosing the field
    (registers[(address >> 13) & 3])."""
    match: tuple
    registers: dict
    mode_field: str
    reset_mode: int
    shift_field: str = "shift"
    count_field: str = "count"
    first_field: str = "first"

    def matches(self, address):
        mask, value = self.match
        return address & mask == value


@dataclass(frozen=True)
class Model:
    name: str
    unit: int                       # the windows' size
    fields: tuple = ()
    registers: tuple = ()
    slots: object = None            # (fields as a dict, count of 8 KB banks) -> 4 banks of 8 KB, None unknown
    above: bool = False             # a register below $8000 (written there by the program as work RAM is not)


def _fixed32(f, n):
    return (0, 1, 2, 3)


def _bank16(bank, n):
    """The two 8 KB banks of 16 KB bank 'bank' (None: unknown)."""
    return (None, None) if bank is None else (bank * 2, bank * 2 + 1)


def _bank32(bank):
    return (None,) * 4 if bank is None else tuple(bank * 4 + i for i in range(4))


def _last16(n):
    return (n - 2, n - 1)


def _get(f, name):
    return f.get(name)


def _switch16_low(name, last_fixed=True):
    """16 KB switched at $8000 by field 'name', the last 16 KB at $C000."""
    def slots(f, n):
        return _bank16(f[name], n) + _last16(n)
    return slots


def _switch32(name):
    def slots(f, n):
        return _bank32(f[name])
    return slots


def _mmc1_slots(outer):
    def slots(f, n):
        control, prg = f["control"], f["prg"]
        if control is None:
            return (None,) * 4
        high = 0
        if outer:
            chr0 = f["chr0"]
            if chr0 is None:
                return (None,) * 4
            high = chr0 & 0x10
        size, mode = control >> 3 & 1, control >> 2 & 1
        banks = []
        for region in (0, 1):
            if size == 0:
                bank = None if prg is None else (prg & 0x0E) | region
            else:
                bank = 0x0 if region == 0 else 0xF
                if region != mode:
                    bank = prg
            banks.append(None if bank is None else (bank & 0x0F) | high)
        return _bank16(banks[0], n) + _bank16(banks[1], n)
    return slots


def _mmc3_slots(f, n):
    select, r6, r7 = f["select"], f["r6"], f["r7"]
    mode = None if select is None else (select >> 6) & 1
    if mode is None:
        return (None, r7, None, n - 1)
    if mode:
        return (n - 2, r7, r6, n - 1)
    return (r6, r7, n - 2, n - 1)


def _rambo_slots(f, n):
    select, b6, b7, b15 = f["select"], f["r6"], f["r7"], f["r15"]
    mode = None if select is None else (select >> 6) & 1
    if mode is None:
        return (None, b7, None, n - 1)
    return (b15, b7, b6, n - 1) if mode else (b6, b7, b15, n - 1)


def _fme7_slots(f, n):
    def rom(bank):
        return None if bank is None or bank & 0x40 else bank & 0x3F
    return (rom(f["b9"]), rom(f["b10"]), rom(f["b11"]), n - 1)


def _mmc5_slots(f, n):
    mode, b = f["mode"], [f["b0"], f["b1"], f["b2"], f["b3"]]
    if mode is None:
        return (None,) * 4

    def rom(bank, plus=0, clear=0):
        if bank is None or not bank & 0x80:
            return None             # (not known, or PRG-RAM)
        return ((bank & ~clear) | plus) & 0x7F
    if mode == 0:
        return tuple(rom(b[3], i, 3) for i in range(4))
    if mode == 1:
        return (rom(b[1], 0, 1), rom(b[1], 1, 1), rom(b[3], 0, 1), rom(b[3], 1, 1))
    if mode == 2:
        return (rom(b[1], 0, 1), rom(b[1], 1, 1), rom(b[2]), rom(b[3]))
    return tuple(rom(x) for x in b)


def _three8(a, b, c):
    """8 KB at $8000, $A000 and $C000 from three fields, the last 8 KB fixed."""
    def slots(f, n):
        return (f[a], f[b], f[c], n - 1)
    return slots


def _two8(a, b):
    """8 KB at $8000 and $A000 from two fields, the last 16 KB fixed."""
    def slots(f, n):
        return (f[a], f[b], n - 2, n - 1)
    return slots


def _swap8(a, b, mode_field, bit):
    """VRC4, Irem G101 and H3001: 8 KB at $8000 (or $C000 in the other mode) and $A000, the second-to-last bank
    in the other one, the last fixed."""
    def slots(f, n):
        mode = f[mode_field]
        if mode is None:
            return (None, f[b], None, n - 1)
        if mode >> bit & 1:
            return (n - 2, f[b], f[a], n - 1)
        return (f[a], f[b], n - 2, n - 1)
    return slots


def _nibbles(lo, hi):
    def value(f):
        return None if f[lo] is None or f[hi] is None else f[lo] | f[hi] << 4
    return value


def _jf23_slots(f, n):
    banks = [_nibbles(f"p{i}lo", f"p{i}hi")(f) for i in range(3)]
    return (banks[0], banks[1], banks[2], n - 1)


def _action53_slots(f, n):
    mode_value, outer, prg = f["mode"], f["outer"], f["prg"]
    if mode_value is None or outer is None:
        return (None,) * 4
    mode, width = mode_value >> 2 & 3, mode_value >> 4 & 3
    mask = (1 << width) - 1
    if mode < 2:
        if mask and prg is None:
            return (None,) * 4
        return _bank32((outer & ~mask) | ((prg or 0) & mask))
    slots = []
    for region in (0, 1):
        if region == (mode & 1):
            slots += [outer * 4 + region * 2, outer * 4 + region * 2 + 1]
        elif prg is None:
            slots += [None, None]
        else:
            bank = ((outer & ~mask) << 1 | (prg & ((2 << width) - 1))) & 0x1FF
            slots += [bank * 2, bank * 2 + 1]
    return tuple(slots)


def _vrc_pins(a0, a1):
    """The VRCs' register address: A12-A15, and the two address lines the board wires to the chip's A0 and A1."""
    def translate(address):
        return (address & 0xF000) | bool(address & (1 << a0)) | bool(address & (1 << a1)) << 1
    return translate


def _at(translate, *addresses):
    return lambda address: translate(address) in addresses


def _model(name, unit, fields=(), registers=(), slots=None, above=False):
    return Model(name, unit, tuple(fields), tuple(registers), slots, above)


def _bank_field(name, register=0, reset=None, unit=0, mode=False):
    return Field(name, reset, mode, register, unit)


NROM_MODEL = _model("NROM", 0x4000, slots=_fixed32)


def model_of(board_id, prg_size, submapper=0, a0=0, a1=0):
    """The Model of ares's board name 'board_id' (None: a board whose program windows are not modelled)."""
    b = board_id
    if b.startswith("HVC-NROM") or b in ("HVC-CNROM", "HVC-CNROM-SEC", "HVC-CPROM", "SUNSOFT-1", "MAGICFLOOR") \
            or b.startswith("JALECO-JF-0") or b == "JALECO-JF-10":
        return NROM_MODEL
    if b in ("HVC-UNROM", "HVC-UOROM", "HVC-UN1ROM"):
        shift = 2 if b == "HVC-UN1ROM" else 0
        return _model("UxROM", 0x4000, [_bank_field("bank", 0, None, 0x4000)],
                      [Latch((0x8000, 0x8000), "bank", shift, 8 - shift, conflict=submapper != 1)],
                      _switch16_low("bank"))
    if b == "HVC-UNROMA":
        return _model("UxROM (UNROMA)", 0x4000, [_bank_field("bank", 0, None, 0x4000)],
                      [Latch((0x8000, 0x8000), "bank")], lambda f, n: (0, 1) + _bank16(f["bank"], n))
    if b == "IREM-TAM-S1":
        return _model("TAM-S1", 0x4000, [_bank_field("bank", 0, None, 0x4000)],
                      [Latch((0x8000, 0x8000), "bank", 0, 6)], lambda f, n: _last16(n) + _bank16(f["bank"], n))
    simple16 = {
        # board: (match, shift, width)
        "HVC-FJROM": ((0xF000, 0xA000), 0, 4), "HVC-FKROM": ((0xF000, 0xA000), 0, 4),
        "KONAMI-VRC-3": ((0xF000, 0xF000), 0, 4),
        "JALECO-JF-16": ((0x8000, 0x8000), 0, 3), "IREM-IF-12": ((0x8000, 0x8000), 0, 3),
        "BANDAI-74161": ((0x8000, 0x8000), 4, 3), "BANDAI-74161A": ((0x8000, 0x8000), 4, 3),
        "SUNSOFT-2": ((0x8000, 0x8000), 4, 3), "SUNSOFT-3": ((0xF800, 0xF800), 0, 5),
        "SUNSOFT-4": ((0xF000, 0xF000), 0, 3), "BANDAI-FCG": ((0xE00F, 0x6008), 0, 4),
        "BANDAI-LZ93D50": ((0x800F, 0x8008), 0, 4), "BANDAI-DATACH": ((0x800F, 0x8008), 0, 4),
        "BANDAI-KARAOKE": ((0x8000, 0x8000), 0, 4), "UNROM-512": ((0x8000, 0x8000), 0, 5),
        "CAMERICA-BF9093": ((0xC000, 0xC000), 0, 4), "CAMERICA-BF9097": ((0xC000, 0xC000), 0, 4),
    }
    if b in simple16:
        match, shift, width = simple16[b]
        return _model(b, 0x4000, [_bank_field("bank", 0, None, 0x4000)], [Latch(match, "bank", shift, width)],
                      _switch16_low("bank"), above=match[1] < 0x8000)
    if b in ("JALECO-JF-17", "JALECO-JF-19"):
        latch = Latch((0x8000, 0x8000), "bank", 0, 4, when=lambda v: v & 0x80)
        if b == "JALECO-JF-17":
            return _model(b, 0x4000, [_bank_field("bank", 0, None, 0x4000)], [latch], _switch16_low("bank"))
        return _model(b, 0x4000, [_bank_field("bank", 0, None, 0x4000)], [latch],
                      lambda f, n: (0, 1) + _bank16(f["bank"], n))
    simple32 = {
        # board: (match, shift, width, power-on bank)
        "HVC-AMROM": ((0x8000, 0x8000), 0, 4, 0x0F), "HVC-ANROM": ((0x8000, 0x8000), 0, 4, 0x0F),
        "HVC-AN1ROM": ((0x8000, 0x8000), 0, 4, 0x0F), "HVC-AOROM": ((0x8000, 0x8000), 0, 4, 0x0F),
        "HVC-BNROM": ((0x8000, 0x8000), 0, 8, 0), "HVC-GNROM": ((0x8000, 0x8000), 4, 2, 0),
        "HVC-MHROM": ((0x8000, 0x8000), 4, 2, 0), "COLORDREAMS-74*377": ((0x8000, 0x8000), 0, 2, 0),
        "IREM-LROG017": ((0x8000, 0x8000), 0, 4, 0), "JALECO-JF-11": ((0xE000, 0x6000), 4, 2, 0),
        "JALECO-JF-13": ((0xF000, 0x6000), 4, 2, 0), "JALECO-JF-14": ((0xE000, 0x6000), 4, 2, 0),
        "AVE-NINA-001": ((0xFFFF, 0x7FFD), 0, 1, 0), "AVE-NINA-03": ((0xE100, 0x4100), 3, 1, 0),
        "AVE-NINA-06": ((0xE100, 0x4100), 3, 1, 0), "UNL-SA-0037": ((0x8000, 0x8000), 3, 1, 0),
        "TENGEN-800008": ((0x8000, 0x8000), 3, 1, 0), "BANDAI-OEKA": ((0x8000, 0x8000), 0, 2, 0),
        "GTROM": ((0xF000, 0x5000), 0, 4, 0),
    }
    if b in simple32:
        match, shift, width, reset = simple32[b]
        count = max(1, prg_size // 0x8000)
        return _model(b, 0x8000, [_bank_field("bank", 0, reset % count, 0x8000)],
                      [Latch(match, "bank", shift, width)], _switch32("bank"), above=match[1] < 0x8000)
    if b == "ACTION53":
        return _model("Action 53", 0x4000,
                      [Field("reg", 0, True), Field("mode", 0, True), _bank_field("outer", 0x81, 0xFF),
                       _bank_field("prg", 1)],
                      [Indexed((0xF000, 0x5000), (0x8000, 0x8000), "reg", {0x01: "prg", 0x80: "mode", 0x81: "outer"},
                               0x81)],
                      _action53_slots, above=True)
    if b == "MLT-ACTION52":
        def slots(f, n):
            mode, bank = f["mode"], f["bank"]
            if mode is None or bank is None:
                return (None,) * 4
            chip, inner = bank >> 5 & 3, bank & 0x1F
            if mode:
                return tuple((chip << 5 | inner) * 2 + i % 2 for i in range(4))
            return tuple((chip << 5 | (inner & ~1 | region)) * 2 + i for region in (0, 1) for i in (0, 1))
        return _model(b, 0x4000, [Field("mode", 0, True), _bank_field("bank", 0, 0)],
                      [Latch((0x8000, 0x8000), "mode", 5, 1, from_address=True),
                       Latch((0x8000, 0x8000), "bank", 6, 7, from_address=True)], slots)
    if b.startswith("HVC-S") and b.endswith("ROM") or b == "HVC-SFEXPROM":
        outer = b == "HVC-SXROM" and prg_size > 0x40000
        fields = [Field("control", 0x0C, True), _bank_field("chr0", 1, 0), _bank_field("prg", 3, None),
                  Field("shift", 0), Field("count", 0), Field("first", None)]
        return _model("MMC1", 0x4000, fields,
                      [Serial((0x8000, 0x8000), {0: "control", 1: "chr0", 2: None, 3: "prg"}, "control", 0x0C)],
                      _mmc1_slots(outer))
    mmc3 = b.startswith("HVC-T") or b in ("HVC-HKROM", "NES-QJ", "PAL-ZZ", "MC-ACC")
    if mmc3:
        return _model("MMC3" if b != "HVC-HKROM" else "MMC6", 0x2000,
                      [Field("select", None, True), _bank_field("r6", 6, None, 0x2000),
                       _bank_field("r7", 7, None, 0x2000)],
                      [Indexed((0xE001, 0x8000), (0xE001, 0x8001), "select", {6: "r6", 7: "r7"}, 7, 6)],
                      _mmc3_slots)
    if b.startswith("NAMCO-3") and b != "NAMCO-340" or b == "NAMCO-118":
        return _model("Namco 118", 0x2000,
                      [Field("select", None, True), _bank_field("r6", 6, None, 0x2000),
                       _bank_field("r7", 7, None, 0x2000)],
                      [Indexed((0xE001, 0x8000), (0xE001, 0x8001), "select", {6: "r6", 7: "r7"}, 7, 8)],
                      lambda f, n: (f["r6"], f["r7"], 14 % n, 15 % n))
    if b in ("TENGEN-800032", "TENGEN-800037"):
        return _model("RAMBO-1", 0x2000,
                      [Field("select", None, True), _bank_field("r6", 6, None, 0x2000),
                       _bank_field("r7", 7, None, 0x2000), _bank_field("r15", 15, None, 0x2000)],
                      [Indexed((0xE001, 0x8000), (0xE001, 0x8001), "select", {6: "r6", 7: "r7", 15: "r15"}, 15)],
                      _rambo_slots)
    if b == "SUNSOFT-5B":
        return _model("FME-7", 0x2000,
                      [Field("port", None, True), _bank_field("b9", 9), _bank_field("b10", 10),
                       _bank_field("b11", 11)],
                      [Indexed((0xFFFF, 0x8000), (0xFFFF, 0xA000), "port", {9: "b9", 10: "b10", 11: "b11"}, 0x0F)],
                      _fme7_slots)
    if b in ("HVC-PEEOROM", "HVC-PNROM"):
        return _model("MMC2", 0x2000, [_bank_field("bank", 0, None, 0x2000)],
                      [Latch((0xF000, 0xA000), "bank", 0, 4)], lambda f, n: (f["bank"], 13 % n, 14 % n, 15 % n))
    if b.startswith("HVC-E") and b.endswith("ROM"):
        return _model("MMC5", 0x2000,
                      [Field("mode", 3, True), _bank_field("b0", 0x14), _bank_field("b1", 0x15),
                       _bank_field("b2", 0x16), _bank_field("b3", 0x17, 0xFF)],
                      [Latch((0xFFFF, 0x5100), "mode", 0, 2), Latch((0xFFFF, 0x5114), "b0"),
                       Latch((0xFFFF, 0x5115), "b1"), Latch((0xFFFF, 0x5116), "b2"),
                       Latch((0xFFFF, 0x5117), "b3", when=None)],
                      _mmc5_slots, above=True)
    if b == "KONAMI-VRC-1":
        return _model("VRC1", 0x2000, [_bank_field("p0", 0), _bank_field("p1", 1), _bank_field("p2", 2)],
                      [Latch((0xF000, 0x8000), "p0", 0, 4), Latch((0xF000, 0xA000), "p1", 0, 4),
                       Latch((0xF000, 0xC000), "p2", 0, 4)], _three8("p0", "p1", "p2"))
    if b in ("KONAMI-VRC-2", "KONAMI-VRC-2A"):
        return _model("VRC2", 0x2000, [_bank_field("p0", 0), _bank_field("p1", 1)],
                      [Latch((0xF000, 0x8000), "p0", 0, 5), Latch((0xF000, 0xA000), "p1", 0, 5)], _two8("p0", "p1"))
    if b == "KONAMI-VRC-4":
        pins = _vrc_pins(a0, a1)
        return _model("VRC4", 0x2000, [Field("mode", 0, True), _bank_field("p0", 0), _bank_field("p1", 1)],
                      [Latch((0xF000, 0x8000), "p0", 0, 5), Latch((0xF000, 0xA000), "p1", 0, 5),
                       Latch(_at(pins, 0x9002, 0x9003), "mode", 1, 1)], _swap8("p0", "p1", "mode", 0))
    if b == "KONAMI-VRC-6":
        return _model("VRC6", 0x2000, [_bank_field("p16", 0), _bank_field("p8", 1)],
                      [Latch((0xF000, 0x8000), "p16"), Latch((0xF000, 0xC000), "p8")],
                      lambda f, n: _bank16(f["p16"], n) + (f["p8"], n - 1))
    if b == "KONAMI-VRC-7":
        line = 1 << a0

        def vrc7(*addresses):
            return lambda address: ((address & 0xF020) | bool(address & line)) in addresses
        return _model("VRC7", 0x2000, [_bank_field("p0", 0), _bank_field("p1", 1), _bank_field("p2", 2)],
                      [Latch(vrc7(0x8000), "p0"), Latch(vrc7(0x8001), "p1"), Latch(vrc7(0x9000), "p2")],
                      _three8("p0", "p1", "p2"))
    if b in ("NAMCO-163", "NAMCO-175", "NAMCO-340"):
        return _model("Namco 163" if b == "NAMCO-163" else "Namco 340", 0x2000,
                      [_bank_field("p0", 0), _bank_field("p1", 1), _bank_field("p2", 2)],
                      [Latch((0xF800, 0xE000), "p0", 0, 6), Latch((0xF800, 0xE800), "p1", 0, 6),
                       Latch((0xF800, 0xF000), "p2", 0, 6)], _three8("p0", "p1", "p2"))
    if b.startswith("JALECO-JF-2") or b in ("JALECO-JF-37", "JALECO-JF-40"):
        fields, registers = [], []
        for i, base in enumerate((0x8000, 0x8002, 0x9000)):
            fields += [_bank_field(f"p{i}lo", i), _bank_field(f"p{i}hi", i)]
            registers += [Latch((0xF003, base), f"p{i}lo", 0, 4), Latch((0xF003, base + 1), f"p{i}hi", 0, 2)]
        return _model("SS88006", 0x2000, fields, registers, _jf23_slots)
    if b in ("IREM-G101", "IREM-G101A"):
        return _model("G101", 0x2000, [Field("mode", 0, True), _bank_field("p0", 0), _bank_field("p1", 1)],
                      [Latch((0xF000, 0x8000), "p0", 0, 5), Latch((0xF000, 0xA000), "p1", 0, 5),
                       Latch((0xF000, 0x9000), "mode", 1, 1)], _swap8("p0", "p1", "mode", 0))
    if b == "IREM-H3001":
        return _model("H3001", 0x2000, [Field("mode", 0, True), _bank_field("p0", 0), _bank_field("p1", 1)],
                      [Latch((0xFFFF, 0x8000), "p0", 0, 6), Latch((0xFFFF, 0xA000), "p1", 0, 6),
                       Latch((0xFFFF, 0x9000), "mode", 7, 1)], _swap8("p0", "p1", "mode", 0))
    if b in ("TAITO-TC0190", "TAITO-TC0690"):
        mask = 0xA003 if b == "TAITO-TC0190" else 0xE003
        return _model(b[6:], 0x2000, [_bank_field("p0", 0), _bank_field("p1", 1)],
                      [Latch((mask, 0x8000), "p0", 0, 6), Latch((mask, 0x8001), "p1", 0, 6)], _two8("p0", "p1"))
    if b in ("TAITO-X1-005", "TAITO-X1-005A"):
        return _model("X1-005", 0x2000, [_bank_field("p0", 0), _bank_field("p1", 1), _bank_field("p2", 2)],
                      [Latch((0xFFFE, 0x7EFA), "p0", 0, 6), Latch((0xFFFE, 0x7EFC), "p1", 0, 6),
                       Latch((0xFFFE, 0x7EFE), "p2", 0, 6)], _three8("p0", "p1", "p2"), above=True)
    if b == "TAITO-X1-017":
        return _model("X1-017", 0x2000, [_bank_field("p0", 0), _bank_field("p1", 1), _bank_field("p2", 2)],
                      [Latch((0xFFFF, 0x7EFA), "p0", 2, 6), Latch((0xFFFF, 0x7EFB), "p1", 2, 6),
                       Latch((0xFFFF, 0x7EFC), "p2", 2, 6)], _three8("p0", "p1", "p2"), above=True)
    if b == "UNL-SC-127":
        return _model("SC-127", 0x2000, [_bank_field(f"p{i}", i) for i in range(4)],
                      [Latch((0xF007, 0x8000 + i), f"p{i}") for i in range(4)],
                      lambda f, n: tuple(f[f"p{i}"] for i in range(4)))
    return None


def unmodelled(board_id):
    """A board whose windows are not modelled: the last 8 KB taken as fixed (most boards keep the vectors so), the
    rest unknown, every write to $8000-$FFFF a register."""
    return _model(f"{board_id} (not modelled)", 0x2000, [Field("unknown", None)],
                  [Latch((0x8000, 0x8000), "unknown", 0, 0)], lambda f, n: (None, None, None, n - 1))


class Board:
    """A Model for one cartridge: its fields' order, the reset Banks, the windows under Banks, the writes."""

    def __init__(self, model, prg_size):
        self.model = model
        self.names = tuple(f.name for f in model.fields)
        self.index = {name: i for i, name in enumerate(self.names)}
        self.fields = {f.name: f for f in model.fields}
        self.count8 = max(1, prg_size // 0x2000)
        self.prg_size = prg_size
        self.reset = tuple(f.reset for f in model.fields)
        self.probe = tuple(f.reset if f.mode else None for f in model.fields)   # banks unknown, modes at reset
        self.registers_by_number = {f.register: f.name for f in model.fields if f.register is not None}

    def as_dict(self, banks):
        return dict(zip(self.names, banks))

    def slots(self, banks):
        """The 8 KB bank in each 8 KB of $8000-$FFFF (None: not known, or not ROM)."""
        out = self.model.slots(self.as_dict(banks), self.count8)
        return tuple(None if s is None else s % self.count8 for s in out)

    def _store(self, values, name, value):
        spec = self.fields[name]
        if value is not None and spec.bank:
            value %= max(1, self.prg_size // spec.bank)
        values[self.index[name]] = value

    def write(self, banks, address, value, rom_byte):
        values = list(banks)
        for register in self.model.registers:
            if not register.matches(address):
                continue
            if isinstance(register, Latch):
                v = address if register.from_address else value
                if v is not None and register.conflict and rom_byte is not None and not register.from_address:
                    v &= rom_byte           # (the ROM's byte not known: the value as written)
                if v is not None and register.when is not None and not register.when(v):
                    continue
                if v is None and register.when is not None:
                    self._store(values, register.field, None)
                    continue
                if register.width == 0:
                    continue
                bits = None if v is None else (v >> register.shift) & ((1 << register.width) - 1)
                if register.into:
                    old = values[self.index[register.field]]
                    mask = ((1 << register.width) - 1) << register.into
                    bits = None if bits is None or old is None else (old & ~mask) | bits << register.into
                self._store(values, register.field, bits)
            elif isinstance(register, Indexed):
                mask, match = register.select
                if address & mask == match:
                    values[self.index[register.select_field]] = value
                    continue
                select = values[self.index[register.select_field]]
                bits = None if value is None else value & ((1 << register.width) - 1)
                if select is None:
                    for name in register.targets.values():
                        self._store(values, name, None)
                    continue
                name = register.targets.get(select & register.index_mask)
                if name is not None:
                    self._store(values, name, bits)
            elif isinstance(register, Serial):
                self._serial(register, values, address, value)
        if self.model.name == "MMC5" and value is not None and address == 0x5117:
            values[self.index["b3"]] = value | 0x80
        return tuple(values)

    def _serial(self, register, values, address, value):
        shift_i, count_i, first_i = (self.index[register.shift_field], self.index[register.count_field],
                                     self.index[register.first_field])
        if value is not None and value & 0x80:
            values[shift_i], values[count_i], values[first_i] = 0, 0, None
            mode_i = self.index[register.mode_field]
            if values[mode_i] is not None:
                values[mode_i] |= register.reset_mode
            return
        count, shift, first = values[count_i], values[shift_i], values[first_i]
        if count is None:
            return
        if count == 0:
            first = value
        bit = value & 1 if value is not None else (first >> count & 1 if first is not None else None)
        shift = None if bit is None or shift is None else (bit << 4 | shift >> 1) & 0x1F
        count += 1
        if count == 5:
            name = register.registers.get((address >> 13) & 3)
            if name is not None:
                self._store(values, name, shift)
            count, shift, first = 0, 0, None
        values[count_i], values[shift_i], values[first_i] = count, shift, first

    def register_write(self, address):
        if address < 0x8000 and not self.model.above:
            return False
        return any(register.matches(address) for register in self.model.registers)

    def select_write(self, address):
        """Whether a write to 'address' sets an indexed pair's select register (MMC3's $8000), which chooses the
        register the data writes set."""
        for register in self.model.registers:
            if isinstance(register, Indexed) and register.matches(address):
                mask, match = register.select
                if address & mask == match:
                    return True
        return False

    def written_register(self, banks, address):
        """The number of the bank register a write to 'address' sets under 'banks' (None: no bank register, or
        not known): the analysis's shadows."""
        for register in self.model.registers:
            if not register.matches(address):
                continue
            if isinstance(register, Latch):
                return self.fields[register.field].register
            if isinstance(register, Indexed):
                mask, match = register.select
                if address & mask == match:
                    return None
                select = banks[self.index[register.select_field]]
                return None if select is None else select & register.index_mask
            if isinstance(register, Serial):
                name = register.registers.get((address >> 13) & 3)
                return None if name is None else self.fields[name].register
        return None

    def register_value(self, banks, register):
        name = self.registers_by_number.get(register)
        return None if name is None else banks[self.index[name]]


# ---- the iNES header: mia's mapper numbers (ares's mia/medium/famicom.cpp, analyzeINES) ----

INES_BOARDS = {
    0: "HVC-NROM-256", 1: "HVC-SXROM", 2: "HVC-UOROM", 3: "HVC-CNROM", 4: "HVC-TLROM", 5: "HVC-EKROM",
    7: "HVC-AOROM", 9: "HVC-PNROM", 10: "HVC-FKROM", 11: "COLORDREAMS-74*377", 13: "HVC-CPROM",
    16: "BANDAI-LZ93D50", 18: "JALECO-JF-23A", 19: "NAMCO-163", 21: "KONAMI-VRC-4", 22: "KONAMI-VRC-2A",
    23: "KONAMI-VRC-4", 24: "KONAMI-VRC-6", 25: "KONAMI-VRC-4", 26: "KONAMI-VRC-6", 28: "ACTION53",
    30: "UNROM-512", 31: "INL-NSF", 32: "IREM-G101", 33: "TAITO-TC0190", 34: "HVC-BNROM", 35: "UNL-SC-127",
    37: "PAL-ZZ", 47: "NES-QJ", 48: "TAITO-TC0690", 64: "TENGEN-800032", 65: "IREM-H3001", 66: "HVC-GNROM",
    67: "SUNSOFT-3", 68: "SUNSOFT-4", 69: "SUNSOFT-5B", 70: "BANDAI-74161", 71: "CAMERICA-BF9093",
    72: "JALECO-JF-17", 73: "KONAMI-VRC-3", 75: "KONAMI-VRC-1", 76: "NAMCO-3446", 77: "IREM-LROG017",
    78: "JALECO-JF-16", 79: "AVE-NINA-06", 80: "TAITO-X1-005", 82: "TAITO-X1-017", 85: "KONAMI-VRC-7",
    86: "JALECO-JF-13", 87: "JALECO-JF-05", 88: "NAMCO-3433", 89: "SUNSOFT-2", 90: "UNL-JY-COMPANY-A",
    92: "JALECO-JF-19", 93: "SUNSOFT-2", 94: "HVC-UN1ROM", 95: "NAMCO-3425", 96: "BANDAI-OEKA",
    97: "IREM-TAM-S1", 111: "GTROM", 118: "HVC-TKSROM", 119: "HVC-TQROM", 132: "TXC-22211A", 140: "JALECO-JF-11",
    148: "UNL-SA-0037", 150: "UNL-Sachen-74LS374N", 152: "BANDAI-74161A", 153: "BANDAI-LZ93D50",
    154: "NAMCO-3453", 155: "HVC-SXROM", 157: "BANDAI-DATACH", 158: "TENGEN-800037", 159: "BANDAI-LZ93D50",
    172: "TXC-22211B", 173: "TXC-22211C", 180: "HVC-UNROMA", 184: "SUNSOFT-1", 185: "HVC-CNROM-SEC",
    188: "BANDAI-KARAOKE", 206: "NAMCO-118", 207: "TAITO-X1-005A", 209: "UNL-JY-COMPANY-C", 210: "NAMCO-340",
    211: "UNL-JY-COMPANY-B", 218: "MAGICFLOOR", 225: "UNL-BMC-128", 228: "MLT-ACTION52", 229: "UNL-BMC-32",
    232: "CAMERICA-BF9096", 243: "UNL-Sachen-74LS374NA", 255: "UNL-BMC-128",
}
# (mapper, submapper) -> board, and the VRCs' address lines (a0, a1)
INES_SUBMAPPER_BOARDS = {(4, 1): "HVC-HKROM", (4, 3): "MC-ACC", (23, 3): "KONAMI-VRC-2", (25, 3): "KONAMI-VRC-2",
                         (71, 1): "CAMERICA-BF9097", (78, 3): "IREM-IF-12", (232, 1): "CAMERICA-BF9096A"}
VRC_PINS = {21: {2: (6, 7)}, 22: {}, 23: {2: (2, 3)}, 24: {}, 25: {2: (3, 2)}, 26: {}}
VRC_DEFAULT_PINS = {21: (1, 2), 22: (1, 0), 23: (0, 1), 24: (0, 1), 25: (1, 0), 26: (1, 0)}
# a board known only by the database: the mapper its iNES files usually carry
BOARD_MAPPERS = {board: mapper for mapper, board in sorted(INES_BOARDS.items(), reverse=True)}


def _nes2_size(lsb, msb, unit):
    if msb == 0xF:
        return (1 << (lsb >> 2)) * ((lsb & 3) * 2 + 1)
    return (msb << 8 | lsb) * unit


@dataclass
class Header:
    mapper: int
    submapper: int
    prg_size: int
    chr_size: int
    prg_ram: int
    chr_ram: int
    battery: bool
    mirroring: str
    trainer: bool
    nes2: bool


def parse_header(data):
    flags6, flags7 = data[6], data[7]
    mapper = (flags6 >> 4) | (flags7 & 0xF0)
    nes2 = flags7 & 0x0C == 0x08
    submapper = 0
    prg_size, chr_size = data[4] * 0x4000, data[5] * 0x2000
    prg_ram = 0
    chr_ram = 0x2000 if chr_size == 0 else 0
    if nes2:
        mapper |= (data[8] & 0x0F) << 8
        submapper = data[8] >> 4
        prg_size = _nes2_size(data[4], data[9] & 0x0F, 0x4000)
        chr_size = _nes2_size(data[5], data[9] >> 4, 0x2000)
        prg_ram = sum(64 << s for s in (data[10] & 0x0F, data[10] >> 4) if s)
        chr_ram = sum(64 << s for s in (data[11] & 0x0F, data[11] >> 4) if s)
    elif mapper in (0, 1, 4, 5, 9, 10, 19, 21, 23, 25, 26, 32, 34, 35, 68, 69, 73, 85, 118, 153, 155) or flags6 & 2:
        prg_ram = 0x8000 if mapper == 5 else 0x2000
    if flags6 & 8:
        mirroring = "four"
    else:
        mirroring = VERTICAL if flags6 & 1 else HORIZONTAL
    return Header(mapper, submapper, prg_size, chr_size, prg_ram, chr_ram, bool(flags6 & 2), mirroring,
                  bool(flags6 & 4), nes2)


def board_of_header(header):
    """ares's board name for an iNES header (mia's analyzeINES), its VRC address lines, or None."""
    mapper, submapper = header.mapper, header.submapper
    board = INES_SUBMAPPER_BOARDS.get((mapper, submapper))
    if board is None:
        board = INES_BOARDS.get(mapper)
    if mapper == 5 and board:
        board = {0: "HVC-ELROM", 0x2000: "HVC-EKROM", 0x4000: "HVC-ETROM"}.get(header.prg_ram if header.nes2 else
                                                                              0x8000, "HVC-EWROM")
    if mapper == 34 and not ((submapper == 0 and header.chr_size) or submapper == 1):
        board = "HVC-BNROM"
    elif mapper == 34:
        board = "AVE-NINA-001"
    pins = VRC_PINS.get(mapper, {}).get(submapper, VRC_DEFAULT_PINS.get(mapper, (0, 0)))
    if mapper == 85:
        pins = (3 if submapper == 1 else 4, 0)
    return board, pins


def _database():
    entries = {}
    if DATABASE.exists():
        lines = DATABASE.read_text(encoding="utf-8").splitlines()
        names = None
        for line in lines:
            if line.startswith("#"):
                continue
            cells = line.split("\t")
            if names is None:
                names = cells
                continue
            entries[cells[0]] = dict(zip(names, cells))
    return entries


_DB = None


def database():
    global _DB
    if _DB is None:
        _DB = _database()
    return _DB


# ---- the cartridge ----

@dataclass
class Cartridge:
    prg: bytes
    chr: bytes
    mapper: int
    mirroring: str
    wram: bool
    name: str = ""
    board_id: str = ""
    submapper: int = 0
    pins: tuple = (0, 0)
    model: object = field(default=None, repr=False)

    def __post_init__(self):
        if not self.board_id:
            self.board_id = KNOWN_BOARDS.get(self.mapper) or INES_BOARDS.get(self.mapper, "")
        if self.model is None:
            self.model = model_of(self.board_id, len(self.prg), self.submapper, *self.pins)
            if self.model is None:
                self.model = unmodelled(self.board_id)
        self.board_model = Board(self.model, len(self.prg))
        self.unit = self.model.unit
        self.banks = max(1, len(self.prg) // self.unit)
        self.reset_banks = self.board_model.reset
        self.modelled = not self.model.name.endswith("(not modelled)")

    @property
    def board(self):
        return self.model.name

    # ---- the windows ----

    def windows(self, banks):
        """The bank each unit-sized window of $8000-$FFFF holds under 'banks' (None: unknown)."""
        slots = self.board_model.slots(banks)
        per = self.unit // 0x2000
        out = []
        for w in range(0x8000 // self.unit):
            part = slots[w * per:(w + 1) * per]
            first = part[0]
            if first is None or any(s is None for s in part):
                out.append(None)
            elif per == 1:
                out.append(first)
            elif self.board_model.count8 < per:
                out.append(0)
            elif first % per == 0 and all(s == first + i for i, s in enumerate(part)):
                out.append(first // per)
            else:
                out.append(None)
        return tuple(out)

    def place(self, banks, address):
        """The place of CPU address 'address' under 'banks', or None (not the ROM, or a window of unknown bank)."""
        address &= 0xFFFF
        if address < 0x8000:
            return None
        bank = self.windows(banks)[(address - 0x8000) // self.unit]
        if bank is None:
            return None
        offset = (bank * self.unit + (address & (self.unit - 1))) % len(self.prg)
        return (offset >> 13) << 16 | address

    def rom_offset(self, place):
        """The program ROM offset of a place."""
        return ((place >> 16) << 13 | (place & 0x1FFF)) % len(self.prg)

    def unit_bank(self, place):
        """The number of the unit-sized bank (the windows' size) a place's byte is in."""
        return self.rom_offset(place) // self.unit

    def read_place(self, place):
        return self.prg[self.rom_offset(place)]

    def window_of(self, address):
        return ((address & 0xFFFF) - 0x8000) // self.unit

    def fixed(self, address):
        """Whether the window holding CPU address 'address' never changes bank (its bank known whatever the bank
        registers hold, the modes as at power-on)."""
        address &= 0xFFFF
        if address < 0x8000:
            return False
        return self.windows(self.board_model.probe)[self.window_of(address)] is not None

    # ---- the board's registers ----

    def write(self, banks, address, value, rom_byte=None):
        """The Banks after the CPU writes 'value' (an int, or None when not known) to CPU address 'address';
        'rom_byte' the ROM byte at that address where known (a bus conflict)."""
        address &= 0xFFFF
        if not self.board_model.register_write(address):
            return banks
        return self.board_model.write(banks, address, value, rom_byte)

    def register_write(self, address):
        """Whether a write to CPU address 'address' reaches the board's bank registers."""
        return self.board_model.register_write(address & 0xFFFF)

    def select_write(self, address):
        """Whether a write to CPU address 'address' sets a select register (MMC3's $8000), not a bank."""
        model = getattr(self, "board_model", None)
        return bool(model is not None and hasattr(model, "select_write") and model.select_write(address & 0xFFFF))

    def written_register(self, banks, address):
        """The number of the bank register a write to 'address' sets under 'banks' (UxROM's 0, MMC3's R6 and R7
        by their numbers...), None where it sets none or it is not known."""
        return self.board_model.written_register(banks, address & 0xFFFF)

    def register_value(self, banks, register):
        """What bank register 'register' (written_register's number) holds under 'banks' (None: not known)."""
        return self.board_model.register_value(banks, register)

    # ---- the vectors ----

    def vector(self, name):
        """The 16-bit address a vector holds, as the CPU reads it at power-on (the last bank where that window
        is not known)."""
        address = VECTORS[name]
        low, high = self.place(self.reset_banks, address), self.place(self.reset_banks, address + 1)
        if low is not None and high is not None:
            return self.read_place(low) | self.read_place(high) << 8
        offset = len(self.prg) - (0x10000 - address)
        return self.prg[offset] | self.prg[offset + 1] << 8

    def vectors(self):
        return {name: self.vector(name) for name in VECTORS}


class View:
    """The CPU's 64 KB under a setting of the bank registers, for the disassembler: read8(16-bit address); a
    place that is not the ROM, or in a window of unknown bank, reads FF."""

    def __init__(self, cartridge, banks):
        self.cartridge = cartridge
        self.banks = banks
        self.windows = cartridge.windows(banks)

    def read8(self, address):
        address &= 0xFFFF
        if address < 0x8000:
            return 0xFF
        bank = self.windows[(address - 0x8000) // self.cartridge.unit]
        if bank is None:
            return 0xFF
        return self.cartridge.prg[(bank * self.cartridge.unit + (address & (self.cartridge.unit - 1)))
                                  % len(self.cartridge.prg)]

    def known(self, address):
        address &= 0xFFFF
        return address >= 0x8000 and self.windows[(address - 0x8000) // self.cartridge.unit] is not None


def _from_database(body, entry, mapper=None, submapper=0, pins=None):
    prg_size, chr_size = int(entry["prg"]), int(entry["chr"])
    board = entry["board"]
    if mapper is None:
        mapper = BOARD_MAPPERS.get(board, -1)
    mirror = entry["mirror"]
    mirroring = VERTICAL if mirror == "vertical" else HORIZONTAL if mirror == "horizontal" else MAPPER_CONTROLLED
    if pins is None:
        pins = (int(entry["a0"]), int(entry["a1"]))
    return Cartridge(bytes(body[:prg_size]), bytes(body[prg_size:prg_size + chr_size]), mapper, mirroring,
                     int(entry["prg_ram"]) > 0, entry["name"], board, submapper, pins)


def parse_ines(data):
    """A Cartridge from a file with an iNES (or NES 2.0) header: the database's facts where it knows the dump."""
    header = parse_header(data)
    body = data[16:]
    entry = database().get(hashlib.sha256(body).hexdigest())
    if header.trainer:
        body = body[512:]
    board, pins = board_of_header(header)
    if entry is not None:
        return _from_database(body, entry, header.mapper, header.submapper)
    if board is None:
        raise ValueError(f"iNES mapper {header.mapper}: no board of ares's has it")
    prg = bytes(body[:header.prg_size])
    chr_rom = bytes(body[header.prg_size:header.prg_size + header.chr_size])
    mirroring = header.mirroring
    if model_of(board, len(prg)) is not None and header.mapper not in (0, 2, 3, 7, 11, 13, 34, 66, 94, 180):
        mirroring = MAPPER_CONTROLLED if header.mapper not in (0, 2, 3) else mirroring
    return Cartridge(prg, chr_rom, header.mapper, mirroring, header.prg_ram > 0, "", board, header.submapper, pins)


def load(data):
    """The Cartridge of a file's bytes: a dump of this project by its SHA-1, the database by the SHA-256, else the
    iNES header."""
    data = bytes(data)
    if data[:4] == b"NES\x1a":
        return parse_ines(data)
    digest = hashlib.sha1(data).hexdigest()
    if digest in KNOWN:
        name, mapper, prg_size, chr_size, mirroring, wram = KNOWN[digest]
        if len(data) != prg_size + chr_size:
            raise ValueError(f"{name}: {len(data)} bytes, expected {prg_size + chr_size}")
        return Cartridge(data[:prg_size], data[prg_size:], mapper, mirroring, wram, name)
    entry = database().get(hashlib.sha256(data).hexdigest())
    if entry is not None:
        return _from_database(data, entry)
    raise ValueError(f"unknown headerless dump (SHA-1 {digest}): add it to cartridge.KNOWN or give an iNES file")


def load_file(path):
    with open(path, "rb") as f:
        return load(f.read())
