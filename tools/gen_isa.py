#!/usr/bin/env python3
"""Generate Verilog header, Python constants, and Markdown docs from spec/isa.yaml."""

from pathlib import Path
import yaml

ROOT = Path(__file__).resolve().parent.parent
SPEC = ROOT / "spec" / "isa.yaml"


def main() -> None:
    data = yaml.safe_load(SPEC.read_text())

    # 1. Verilog header: src/isa_defs.vh
    vh = [
        "// AUTO-GENERATED from spec/isa.yaml by tools/gen_isa.py — DO NOT EDIT",
        "`ifndef PROTOCORE_ISA_DEFS_VH",
        "`define PROTOCORE_ISA_DEFS_VH",
        "",
        f"`define PC_NUM_ENGINES  {data['meta']['num_engines']}",
        f"`define PC_IMEM_DEPTH   {data['meta']['imem_depth']}",
        f"`define PC_FIFO_DEPTH   {data['meta']['fifo_depth']}",
        "",
        "// Side-set modes (instr[12:11])",
    ]
    for k, v in data["sideset"].items():
        vh.append(f"`define SS_{k:<8s} 2'd{v}")

    vh.append("")
    vh.append("// Opcodes (instr[15:13])")
    for op, info in data["opcodes"].items():
        vh.append(f"`define OP_{op:<8s} 3'd{info['code']}")

    # Sub-enums
    sub_maps = [
        ("JMP", "conditions", "JMP_", 3),
        ("WAIT", "sources", "WAIT_", 2),
        ("IN", "sources", "IN_", 3),
        ("OUT", "destinations", "OUT_", 3),
        ("MOV", "destinations", "MOVD_", 3),
        ("MOV", "ops", "MOVOP_", 2),
        ("MOV", "sources", "MOVS_", 3),
        ("IRQ", "modes", "IRQM_", 2),
        ("SET", "destinations", "SET_", 3),
    ]
    for op, key, prefix, width in sub_maps:
        vh.append("")
        vh.append(f"// {op} {key}")
        for k, v in data["opcodes"][op][key].items():
            vh.append(f"`define {prefix}{k:<10s} {width}'d{v}")

    vh.append("")
    vh.append("// Global register addresses (7-bit)")
    for k, v in data["registers"]["global"].items():
        vh.append(f"`define REG_{k:<14s} 7'h{v:02X}")

    vh.append("")
    vh.append(f"`define REG_SM_BASE     7'h{data['registers']['per_engine_base']:02X}")
    vh.append(f"`define REG_SM_STRIDE   7'h{data['registers']['per_engine_stride']:02X}")
    vh.append("// Per-engine register offsets")
    for k, v in data["registers"]["per_engine"].items():
        vh.append(f"`define SMREG_{k:<10s} 4'h{v:X}")

    vh.append("")
    vh.append("`endif")
    (ROOT / "src" / "isa_defs.vh").write_text("\n".join(vh) + "\n")

    # 2. Python constants: tools/isa_constants.py
    py = [
        '"""AUTO-GENERATED from spec/isa.yaml by tools/gen_isa.py — DO NOT EDIT."""',
        "",
        f"NUM_ENGINES = {data['meta']['num_engines']}",
        f"IMEM_DEPTH = {data['meta']['imem_depth']}",
        f"FIFO_DEPTH = {data['meta']['fifo_depth']}",
        "",
        f"SIDESET = {data['sideset']!r}",
        f"OPCODES = { {op: info['code'] for op, info in data['opcodes'].items()}!r }",
    ]
    for op, key, prefix, _ in sub_maps:
        name = f"{op}_{key.upper()}"
        py.append(f"{name} = {data['opcodes'][op][key]!r}")
    py.append(f"GLOBAL_REGS = {data['registers']['global']!r}")
    py.append(f"SM_REG_BASE = 0x{data['registers']['per_engine_base']:02X}")
    py.append(f"SM_REG_STRIDE = 0x{data['registers']['per_engine_stride']:02X}")
    py.append(f"SM_REGS = {data['registers']['per_engine']!r}")
    py.append("")
    py.append("def sm_reg(sm: int, offset: int) -> int:")
    py.append("    return SM_REG_BASE + sm * SM_REG_STRIDE + offset")
    (ROOT / "tools" / "isa_constants.py").write_text("\n".join(py) + "\n")

    # 3. Markdown reference: docs/ISA.md
    md = [
        "# ProtoCore Instruction Set & Register Reference",
        "",
        "*(Auto-generated from `spec/isa.yaml`)*",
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
    md.append("## Register Map")
    md.append("")
    md.append("| Address | Name |")
    md.append("|---|---|")
    for k, v in data["registers"]["global"].items():
        md.append(f"| `0x{v:02X}` | `{k}` |")
    md.append("")
    md.append(
        f"Per-engine registers live at `0x{data['registers']['per_engine_base']:02X} + sm * 0x{data['registers']['per_engine_stride']:02X} + offset`:"
    )
    md.append("")
    md.append("| Offset | Name |")
    md.append("|---|---|")
    for k, v in data["registers"]["per_engine"].items():
        md.append(f"| `+0x{v:02X}` | `{k}` |")
    (ROOT / "docs" / "ISA.md").write_text("\n".join(md) + "\n")
    print("Generated src/isa_defs.vh, tools/isa_constants.py, docs/ISA.md")


if __name__ == "__main__":
    main()
