"""Two-pass ProtoCore v2 assembler. Run as a module or as python tools/asm.py FILE.

v2 syntax on top of v1:
  * programs, labels, `.origin` and wrap bounds span 0..63 (a program that
    uses addresses 32..63 needs pair mode, see `AssembledProgram.wide`);
  * `JMP X!=Y, target` (condition 6);
  * `WAIT pol IRQ n` / `IRQ ... n` take n = 0..15: n[2:0] selects one of the
    8 flags (0..3 IRQ flags, 4..7 event flags), n[3] is the WAIT auto-clear bit;
  * `SET dst, label` takes a label below 32 as its immediate;
  * `IRQ CRC_RST` (BTU_RST with index[0] = 1) reloads only the CRC;
  * `OUT dst, STUFF_FLUSH`, `OUT dst, CRC_BIT` and `OUT dst, CRC_ALL` are the BTU
    sub-ops (count 2 / 3 / 4 with the btu bit set).
"""
import argparse
import re
from dataclasses import dataclass
from pathlib import Path

if __package__:
    from . import isa_constants as isa
else:
    import isa_constants as isa


@dataclass
class AssembledProgram:
    words: list
    origin: int
    wrap_bot: int
    wrap_top: int
    labels: dict
    source_map: dict  # absolute PC -> 1-based source line

    @property
    def wide(self):
        """True if the program reaches past 31 and therefore needs pair mode."""
        return self.origin + len(self.words) > isa.IMEM_DEPTH or self.wrap_top >= isa.IMEM_DEPTH


COND = dict(zip(("ALWAYS", "!X", "X--", "!Y", "Y--", "PIN", "X!=Y", "FLAG"),
                (isa.JMP_CONDITIONS[k] for k in
                 ("ALWAYS", "NOT_X", "X_DEC", "NOT_Y", "Y_DEC", "PIN", "X_NE_Y", "FLAG"))))
WAIT_SRC = {"PIN": isa.WAIT_SOURCES["REL_PIN"], "ABS": isa.WAIT_SOURCES["ABS_PIN"],
            "IRQ": isa.WAIT_SOURCES["IRQ"], "EDGE": isa.WAIT_SOURCES["EDGE"]}
SPECIAL = {"TS_LO": 1, "TS_HI": 2, "CRC_LO": 3, "CRC_HI": 4}
SIDE = {k: isa.SIDESET[v] for k, v in (("0", "LOW"), ("1", "HIGH"), ("TOG", "TOGGLE"))}
SUBOP = {k: isa.OUT_BTU_SUBOPS[k] for k in ("STUFF_FLUSH", "CRC_BIT", "CRC_ALL")}
MAX_PC = 2 * isa.IMEM_DEPTH  # pair mode: 64 words
TRANSFORM = {k: isa.MOV_OPS[v] for k, v in
             (("~", "INVERT"), ("::", "BITREV"), ("HI", "HI_BYTE"))}


def _number(token, lo, hi):
    n = int(token, 0)
    if not lo <= n <= hi:
        raise ValueError(f"{token} outside {lo}..{hi}")
    return n


def _encode(line, labels):
    def suffix(pattern, value, default):
        nonlocal line
        match = re.search(pattern, line)
        if not match:
            return default
        line = line[:match.start()] + " " + line[match.end():]
        return value(match[1])

    line = line.upper()
    delay = suffix(r"\[\s*(\d+)\s*\]\s*(?=$|\bSIDE\b)", lambda t: _number(t, 0, 7), 0)
    side = suffix(r"\s+SIDE\s+(0|1|TOG)\s*$", SIDE.__getitem__, 0)
    parts = line.replace(",", " ").replace("~", " ~ ").replace("::", " :: ").split()
    op, *args = parts
    if op == ".WORD" and len(args) == 1 and side == delay == 0:
        return _number(args[0], 0, 65535)
    bits = side << 11 | delay << 8
    if op == "JMP" and len(args) in (1, 2):
        target = args[-1]
        address = labels[target] if target in labels else _number(target, 0, 63)
        if delay > 3:
            raise ValueError("JMP delay exceeds 3")
        bits = side << 11 | COND[args[0] if len(args) == 2 else "ALWAYS"] << 8 | delay << 6 | address
    elif op == "WAIT" and len(args) in (3, 4) and args[3:] in ([], ["TIMEOUT"]):
        bits |= (_number(args[0], 0, 1) << 7 | WAIT_SRC[args[1]] << 5 |
                 bool(args[3:]) << 4 | _number(args[2], 0, 15))
    elif (op == "OUT" and len(args) == 2 and args[1] in SUBOP
          and args[0] != "CRC_FEED"):
        bits |= isa.OUT_DESTINATIONS[args[0]] << 5 | 1 << 4 | SUBOP[args[1]]
    elif op in ("IN", "OUT") and len(args) in (2, 3) and args[2:] in ([], ["BTU"]):
        table = isa.IN_SOURCES if op == "IN" else isa.OUT_DESTINATIONS
        bits |= table[args[0]] << 5 | bool(args[2:]) << 4 | _number(args[1], 1, 8) % 8
    elif op in ("PUSH", "PULL"):
        pull = op == "PULL"
        cond = "IFEMPTY" if pull else "IFFULL"
        allowed = {cond, "BLOCK", "NOBLOCK"} | (set() if pull else SPECIAL.keys())
        choices = SPECIAL.keys() & set(args)
        if (set(args) - allowed or len(set(args)) != len(args) or len(choices) > 1
                or {"BLOCK", "NOBLOCK"} <= set(args)):
            raise ValueError("invalid FIFO modifiers")
        bits |= (pull << 7 | (cond in args) << 6 | ("NOBLOCK" not in args) << 5 |
                 next((SPECIAL[c] for c in choices), 0))
        op = "FIFO"
    elif op == "MOV" and len(args) in (2, 3):
        transform = TRANSFORM[args[1]] if len(args) == 3 else 0
        bits |= isa.MOV_DESTINATIONS[args[0]] << 5 | transform << 3 | isa.MOV_SOURCES[args[-1]]
    elif op == "IRQ" and args:
        if args == ["CRC_RST"]:
            bits |= isa.IRQ_MODES["BTU_RST"] << 4 | 1
        elif args in (["BTU_RST"], ["RESYNC"], ["STAMP"], ["STAMP", "HI"]):
            bits |= isa.IRQ_MODES[args[0]] << 4 | (args[1:] == ["HI"])
        else:
            flags = args[:-1]
            if flags not in ([], ["SET"], ["CLEAR"], ["WAIT"], ["SET", "WAIT"], ["CLEAR", "WAIT"]):
                raise ValueError("invalid IRQ modifiers")
            bits |= ("CLEAR" in flags) << 7 | ("WAIT" in flags) << 6 | _number(args[-1], 0, 15)
    elif op == "SET" and len(args) == 2:
        imm = labels[args[1]] if args[1] in labels else _number(args[1], 0, 31)
        if not 0 <= imm <= 31:
            raise ValueError(f"label {args[1]} = {imm} does not fit a 5-bit SET immediate")
        bits |= isa.SET_DESTINATIONS[args[0]] << 5 | imm
    else:
        raise ValueError(f"invalid instruction {line.strip()}")
    return isa.OPCODES[op] << 13 | bits


def assemble(source):
    """Assemble source text (or a pathlib.Path). Labels are case insensitive."""
    if isinstance(source, Path):
        source = source.read_text()
    origin, bottom, top = 0, None, None
    lines, labels, normalized, source_map = [], {}, {}, {}
    seen_origin = False
    for lineno, raw in enumerate(source.splitlines(), 1):
        line = re.split("[;#]", raw, maxsplit=1)[0].strip()
        pc = origin + len(lines)
        try:
            match = re.match(r"^([A-Za-z_]\w*):\s*", line)
            if match:
                label = match[1]
                if pc >= MAX_PC or label.upper() in normalized:
                    raise ValueError(f"invalid or duplicate label {label}")
                labels[label] = normalized[label.upper()] = pc
                line = line[match.end():]
            if not line:
                continue
            directive = line.lower().split()
            if directive[0] == ".origin":
                if seen_origin or lines or labels or bottom is not None or len(directive) != 2:
                    raise ValueError(".origin must precede the program")
                origin = _number(directive[1], 0, MAX_PC - 1)
                seen_origin = True
            elif directive == [".wrap_target"]:
                if bottom is not None:
                    raise ValueError("duplicate .wrap_target")
                bottom = pc
            elif directive == [".wrap"]:
                if top is not None or not lines:
                    raise ValueError("invalid .wrap")
                top = pc - 1
            else:
                if pc >= MAX_PC:
                    raise ValueError("program exceeds the 64-word paired IMEM")
                source_map[pc] = lineno
                lines.append(line)
        except ValueError as exc:
            raise ValueError(f"line {lineno}: {exc}") from exc
    bottom = origin if bottom is None else bottom
    top = origin + len(lines) - 1 if top is None else top
    if not origin <= bottom <= top:
        raise ValueError("empty program or invalid wrap bounds")
    words = []
    for pc, line in enumerate(lines, origin):
        try:
            words.append(_encode(line, normalized))
        except (KeyError, ValueError) as exc:
            raise ValueError(f"line {source_map[pc]}: {line}: {exc}") from exc
    return AssembledProgram(words, origin, bottom, top, labels, source_map)


def assemble_programs(source):
    """Assemble a multi-program file. Each program starts with a `.program NAME` line;
    returns {name: AssembledProgram} in file order."""
    if isinstance(source, Path):
        source = source.read_text()
    sections, name, lines = {}, None, []
    for raw in source.splitlines():
        match = re.match(r"^\s*\.program\s+(\w+)\s*(?:[;#].*)?$", raw)
        if match:
            if name is not None:
                sections[name] = lines
            name, lines = match[1], []
            if name in sections:
                raise ValueError(f"duplicate .program {name}")
        elif name is not None:
            lines.append(raw)
        elif re.split("[;#]", raw, maxsplit=1)[0].strip():
            raise ValueError("code before the first .program")
    if name is None:
        raise ValueError("no .program sections")
    sections[name] = lines
    return {k: assemble("\n".join(v)) for k, v in sections.items()}


def _name(table, value):
    return next(k for k, v in table.items() if v == value)


def disassemble(word):
    """Return canonical assembly. Reserved bit patterns round-trip with .word."""
    if not isinstance(word, int) or not 0 <= word <= 65535:
        raise ValueError("expected a 16-bit word")
    op = _name(isa.OPCODES, word >> 13)
    side, delay, a = word >> 11 & 3, word >> 8 & 7, word & 255
    field, low = a >> 5, a & 15
    raw = f".word 0x{word:04x}"
    if op == "JMP":
        cond = "" if delay == 0 else _name(COND, delay) + ", "
        line, delay = f"JMP {cond}{a & 63}", a >> 6
    elif op == "WAIT":
        line = f"WAIT {a >> 7} {_name(WAIT_SRC, field & 3)} {low}" + (" TIMEOUT" if a & 16 else "")
    elif op in ("IN", "OUT"):
        if low > 7:
            return raw
        table = isa.IN_SOURCES if op == "IN" else isa.OUT_DESTINATIONS
        subop = {v: k for k, v in SUBOP.items()}.get(low)
        if op == "OUT" and a & 16 and subop and field != isa.OUT_DESTINATIONS["CRC_FEED"]:
            line = f"OUT {_name(table, field)}, {subop}"
        else:
            line = f"{op} {_name(table, field)}, {low or 8}" + (" BTU" if a & 16 else "")
    elif op == "FIFO":
        special = a & 31
        if special > 4 or (a & 128 and special):
            return raw
        line = "PULL" if a & 128 else "PUSH"
        if a & 64:
            line += " IFEMPTY" if a & 128 else " IFFULL"
        line += " BLOCK" if a & 32 else " NOBLOCK"
        if special:
            line += " " + _name(SPECIAL, special)
    elif op == "MOV":
        transform = a >> 3 & 3
        prefix = _name(TRANSFORM, transform) + " " if transform else ""
        line = f"MOV {_name(isa.MOV_DESTINATIONS, field)}, {prefix}{_name(isa.MOV_SOURCES, a & 7)}"
    elif op == "IRQ":
        mode = a >> 4 & 3
        if mode == 0:
            line = "IRQ " + ("CLEAR " if a & 128 else "SET ") + ("WAIT " if a & 64 else "") + str(low)
        elif a == 17:
            line = "IRQ CRC_RST"
        elif a in (16, 32, 48, 49):
            line = "IRQ " + _name(isa.IRQ_MODES, mode) + (" HI" if a == 49 else "")
        else:
            return raw
    else:
        line = f"SET {_name(isa.SET_DESTINATIONS, field)}, {a & 31}"
    if side:
        line += " side " + _name(SIDE, side).lower()
    if delay:
        line += f" [{delay}]"
    return line


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("program", type=Path)
    args = parser.parse_args()
    try:
        program = assemble(args.program)
    except (OSError, ValueError) as exc:
        parser.exit(1, f"{args.program}: {exc}\n")
    for pc, word in enumerate(program.words, program.origin):
        print(f"{pc:02x}  {word:04x}  {disassemble(word)}")


if __name__ == "__main__":
    main()
