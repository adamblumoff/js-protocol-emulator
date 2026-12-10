"""Generate tools/bench_firmware.py: every firmware/*.pasm image, pre-assembled.

The Pico 2 bench suite (tools/bench_suite.py) imports the result, so the board
needs neither tools/asm.py nor PyYAML. Run after editing firmware/:

    python tools/gen_bench_firmware.py            # rewrite tools/bench_firmware.py
    python tools/gen_bench_firmware.py --check    # exit 1 if it is stale

The output depends only on the sources (sorted names and labels, no dates), so
regenerating an unchanged tree is byte-identical.
"""
import argparse
import sys
from pathlib import Path

if __package__:
    from .asm import assemble, assemble_programs
else:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from asm import assemble, assemble_programs

ROOT = Path(__file__).resolve().parents[1]
FIRMWARE = ROOT / "firmware"
OUTPUT = ROOT / "tools" / "bench_firmware.py"

HEADER = '''"""AUTO-GENERATED from firmware/*.pasm by tools/gen_bench_firmware.py -- DO NOT EDIT.

Pre-assembled ProtoCore v2 programs for the MicroPython bench suite. PROGRAMS
holds single-program files, PROGRAM_SETS the multi-program (`.program`) files.
Each entry is a Program with the same fields as tools.asm.AssembledProgram.
"""


class Program:
    def __init__(self, words, origin, wrap_bot, wrap_top, labels):
        self.words = list(words)
        self.origin = origin
        self.wrap_bot = wrap_bot
        self.wrap_top = wrap_top
        self.labels = dict(labels)

    @property
    def wide(self):
        """True if the program reaches past 31 and therefore needs pair mode."""
        return self.origin + len(self.words) > 32 or self.wrap_top >= 32

    def image(self, size=32):
        """`size` words with the program at its origin and zeros elsewhere."""
        words = [0] * size
        for pc, word in enumerate(self.words, self.origin):
            words[pc] = word
        return words


def program(name, part=None):
    """PROGRAMS[name], or PROGRAM_SETS[name][part]."""
    return PROGRAMS[name] if part is None else PROGRAM_SETS[name][part]

'''


def _program_literal(p, indent):
    pad = " " * indent
    rows = []
    for i in range(0, len(p.words), 8):
        rows.append(pad + "        " + ", ".join("0x%04X" % w for w in p.words[i:i + 8]) + ",")
    labels = ", ".join("%r: %d" % (k, v) for k, v in sorted(p.labels.items()))
    return ("Program(\n%s    [\n%s\n%s    ],\n%s    origin=%d, wrap_bot=%d, wrap_top=%d,\n"
            "%s    labels={%s},\n%s)" % (pad, "\n".join(rows), pad, pad, p.origin, p.wrap_bot,
                                        p.wrap_top, pad, labels, pad))


def assemble_all(firmware=FIRMWARE):
    """({name: program}, {name: {part: program}}) for every firmware/*.pasm."""
    singles, sets = {}, {}
    for path in sorted(firmware.glob("*.pasm")):
        text = path.read_text()
        if any(line.strip().startswith(".program") for line in text.splitlines()):
            sets[path.stem] = assemble_programs(text)
        else:
            singles[path.stem] = assemble(text)
    return singles, sets


def render(firmware=FIRMWARE):
    singles, sets = assemble_all(firmware)
    out = [HEADER, "PROGRAMS = {\n"]
    for name in sorted(singles):
        out.append("    %r: %s,\n" % (name, _program_literal(singles[name], 4)))
    out.append("}\n\nPROGRAM_SETS = {\n")
    for name in sorted(sets):
        out.append("    %r: {\n" % name)
        for part in sorted(sets[name]):
            out.append("        %r: %s,\n" % (part, _program_literal(sets[name][part], 8)))
        out.append("    },\n")
    out.append("}\n")
    return "".join(out)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--check", action="store_true", help="fail if the output is stale")
    parser.add_argument("-o", "--output", type=Path, default=OUTPUT)
    args = parser.parse_args()
    text = render()
    if args.check:
        if not args.output.exists() or args.output.read_text() != text:
            sys.exit("%s is stale: run python tools/gen_bench_firmware.py" % args.output)
        return
    args.output.write_text(text)


if __name__ == "__main__":
    main()
