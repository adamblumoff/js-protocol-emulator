#!/usr/bin/env python3
"""Generate Verilog header, Python constants, and Markdown docs from spec/isa.yaml."""

from pathlib import Path
import yaml

ROOT = Path(__file__).resolve().parent.parent
SPEC = ROOT / "spec" / "isa.yaml"

# (opcode, yaml key, Verilog prefix, width)
SUB_MAPS = [
    ("JMP", "conditions", "JMP_", 3),
    ("WAIT", "sources", "WAIT_", 2),
    ("IN", "sources", "IN_", 3),
    ("OUT", "destinations", "OUT_", 3),
    ("OUT", "btu_subops", "BTUOP_", 4),
    ("MOV", "destinations", "MOVD_", 3),
    ("MOV", "ops", "MOVOP_", 2),
    ("MOV", "sources", "MOVS_", 3),
    ("IRQ", "modes", "IRQM_", 2),
    ("SET", "destinations", "SET_", 3),
]


def capability(data: dict) -> int:
    meta = data["meta"]
    features = sum(1 << bit for bit in data["features"].values())
    return (meta["imem_depth"] // 16) << 12 | meta["num_engines"] << 8 | features


def main() -> None:
    data = yaml.safe_load(SPEC.read_text())
    meta = data["meta"]
    regs = data["registers"]
    all_regs = {**regs["global"], **regs["memory"]}
    cap = capability(data)

    # 1. Verilog header: src/isa_defs.vh
    vh = [
        "// AUTO-GENERATED from spec/isa.yaml by tools/gen_isa.py — DO NOT EDIT",
        "`ifndef PROTOCORE_ISA_DEFS_VH",
        "`define PROTOCORE_ISA_DEFS_VH",
        "",
        f"`define PC_NUM_ENGINES  {meta['num_engines']}",
        f"`define PC_IMEM_DEPTH   {meta['imem_depth']}",
        f"`define PC_IMEM_BANKS   {meta['imem_banks']}",
        f"`define PC_FIFO_DEPTH   {meta['fifo_depth']}",
        f"`define PC_VERSION      16'h{meta['version_reg']:04X}",
        f"`define PC_CAPABILITY   16'h{cap:04X}",
        "",
        "// Side-set modes (instr[12:11])",
    ]
    for k, v in data["sideset"].items():
        vh.append(f"`define SS_{k:<8s} 2'd{v}")

    vh.append("")
    vh.append("// Opcodes (instr[15:13])")
    for op, info in data["opcodes"].items():
        vh.append(f"`define OP_{op:<8s} 3'd{info['code']}")

    for op, key, prefix, width in SUB_MAPS:
        vh.append("")
        vh.append(f"// {op} {key}")
        for k, v in data["opcodes"][op][key].items():
            vh.append(f"`define {prefix}{k:<12s} {width}'d{v}")

    vh.append("")
    vh.append("// Hardware event flags (flags[7:4])")
    for k, v in data["events"].items():
        vh.append(f"`define EVT_{k:<12s} {v}")

    vh.append("")
    vh.append("// Register addresses (7-bit)")
    for k, v in all_regs.items():
        vh.append(f"`define REG_{k:<14s} 7'h{v:02X}")

    vh.append("")
    vh.append(f"`define REG_SM_BASE     7'h{regs['per_engine_base']:02X}")
    vh.append(f"`define REG_SM_STRIDE   7'h{regs['per_engine_stride']:02X}")
    vh.append("// Per-engine register offsets")
    for k, v in regs["per_engine"].items():
        vh.append(f"`define SMREG_{k:<10s} 4'h{v:X}")

    vh.append("")
    vh.append("`endif")
    (ROOT / "src" / "isa_defs.vh").write_text("\n".join(vh) + "\n")

    # 2. Python constants: tools/isa_constants.py
    py = [
        '"""AUTO-GENERATED from spec/isa.yaml by tools/gen_isa.py — DO NOT EDIT."""',
        "",
        f"NUM_ENGINES = {meta['num_engines']}",
        f"IMEM_DEPTH = {meta['imem_depth']}",
        f"IMEM_BANKS = {meta['imem_banks']}",
        f"FIFO_DEPTH = {meta['fifo_depth']}",
        f"SRAM_BANKS = {meta['sram_banks']}",
        f"SRAM_WORDS = {meta['sram_words']}",
        f"VERSION = 0x{meta['version_reg']:04X}",
        f"CAPABILITY = 0x{cap:04X}",
        "",
        f"FEATURES = {data['features']!r}",
        f"EVENTS = {data['events']!r}",
        f"SIDESET = {data['sideset']!r}",
        f"OPCODES = { {op: info['code'] for op, info in data['opcodes'].items()}!r }",
    ]
    for op, key, _, _ in SUB_MAPS:
        py.append(f"{op}_{key.upper()} = {data['opcodes'][op][key]!r}")
    py.append(f"GLOBAL_REGS = {all_regs!r}")
    py.append(f"SM_REG_BASE = 0x{regs['per_engine_base']:02X}")
    py.append(f"SM_REG_STRIDE = 0x{regs['per_engine_stride']:02X}")
    py.append(f"SM_REGS = {regs['per_engine']!r}")
    py.append(f"BITFIELDS = { {r: {f: tuple(b) for f, b in fs.items()} for r, fs in data['bitfields'].items()}!r }")
    py.append("")
    py.append("")
    py.append("def sm_reg(sm: int, offset: int) -> int:")
    py.append("    return SM_REG_BASE + sm * SM_REG_STRIDE + offset")
    py.append("")
    py.append("")
    py.append("def field(reg: str, name: str, value: int) -> int:")
    py.append('    """Place value into bit field reg.name (raises if it does not fit)."""')
    py.append("    hi, lo = BITFIELDS[reg][name]")
    py.append("    if value >> (hi - lo + 1):")
    py.append('        raise ValueError(f"{reg}.{name} value {value} does not fit")')
    py.append("    return value << lo")
    (ROOT / "tools" / "isa_constants.py").write_text("\n".join(py) + "\n")

    # 3. Markdown reference: docs/ISA.md
    md = [
        "# ProtoCore v2 Instruction Set & Register Reference",
        "",
        "*(Auto-generated from `spec/isa.yaml`; cycle-level behaviour is in `spec/semantics.md`)*",
        "",
        f"`VERSION` = `0x{meta['version_reg']:04X}`, `CAPABILITY` = `0x{cap:04X}` "
        f"(IMEM bank depth/16, engines, feature bits).",
        "",
        "Feature bits: " + ", ".join(f"`[{v}] {k}`" for k, v in data["features"].items()),
        "",
        "## Instruction Encoding (16-bit, single-cycle)",
        "",
        "| Bits | Field | Meaning |",
        "|---|---|---|",
        "| `[15:13]` | `opcode` | 3-bit operation (`JMP`, `WAIT`, `IN`, `OUT`, `FIFO`, `MOV`, `IRQ`, `SET`) |",
        "| `[12:11]` | `sideset` | Parallel side-set pin update (`0=NONE`, `1=LOW`, `2=HIGH`, `3=TOGGLE`) |",
        "| `[10:8]` | `delay` | Inline extra wait cycles `0..7` (for `JMP`, `[10:8]` is condition and `[7:6]` is delay `0..3`) |",
        "| `[7:0]` | `operand` | Opcode-specific operand |",
        "",
        "## Opcodes",
        "",
    ]
    for op, info in data["opcodes"].items():
        md.append(f"### `{op}` (opcode `{info['code']}`)")
        md.append(info["summary"])
        md.append("")
        for k, v in info.items():
            if isinstance(v, dict) and k != "fields":
                md.append(f"**{k}:** " + ", ".join(f"`{ek}={ev}`" for ek, ev in v.items()))
                md.append("")
    md.append("## Event Flags")
    md.append("")
    md.append("Engines address `flags[7:0] = {evt_flags[3:0], irq_flags[3:0]}` with `index[2:0]` "
              "in `WAIT IRQ` and `IRQ`.")
    md.append("")
    md.append("| Flag index | Event |")
    md.append("|---|---|")
    for k, v in data["events"].items():
        md.append(f"| `{v + 4}` (evt `{v}`) | `{k}` |")
    md.append("")
    md.append("## Register Map")
    md.append("")
    md.append("| Address | Name |")
    md.append("|---|---|")
    for k, v in all_regs.items():
        md.append(f"| `0x{v:02X}` | `{k}` |")
    md.append("")
    md.append(
        f"Per-engine registers live at `0x{regs['per_engine_base']:02X} + sm * 0x{regs['per_engine_stride']:02X} + offset`:"
    )
    md.append("")
    md.append("| Offset | Name |")
    md.append("|---|---|")
    for k, v in regs["per_engine"].items():
        md.append(f"| `+0x{v:02X}` | `{k}` |")
    md.append("")
    md.append("## Bit Fields")
    md.append("")
    for reg, fields in data["bitfields"].items():
        md.append(f"**`{reg}`:** " + ", ".join(
            f"`{name}[{hi}:{lo}]`" if hi != lo else f"`{name}[{hi}]`" for name, (hi, lo) in fields.items()))
        md.append("")
    (ROOT / "docs" / "ISA.md").write_text("\n".join(md) + "\n")
    print("Generated src/isa_defs.vh, tools/isa_constants.py, docs/ISA.md")


if __name__ == "__main__":
    main()
