# ProtoCore — General-Purpose Protocol Emulator ASIC

An open-source, reprogrammable protocol emulator ASIC designed for the **Jane Street Protocol Emulator ASIC Competition** on **Tiny Tapeout IHP 130nm CMOS5L (`8x4` tiles)**.

## Architecture at a Glance
- **4 PIO-style single-cycle pin engines (`SM0`–`SM3`)** sharing a 32 × 16-bit instruction store with zero-overhead hardware `.wrap_target`/`.wrap` loops, 2-bit side-set (`0`, `1`, `toggle`), inline delays, `WAIT` with timeout/edge detect, and 12-bit edge-resync clock dividers.
- **Protocol-agnostic Bitstream Transform Units (BTU):** Programmable 1–16-bit LFSR/CRC, configurable run-length bit stuffer/destuffer (USB 6-bit, CAN 5-bit), and NRZ/NRZI/Manchester/differential line coder — turning Low-Speed USB and 10BASE-T TX into pure firmware programs.
- **Host-free Inter-Engine Bridging & Passive Pin Tap:** Linked FIFOs allow one engine's RX FIFO to feed another engine's TX directly in silicon, while passive internal pin tapping + a 16-bit cycle timestamp counter enable concurrent live sniffing.
- **Single-Clock Host SPI Loader (`ui_in[2:0]` / `uo_out[0]`):** Keeps all 8 `uio[7:0]` pads free for bidirectional protocols, with per-pin hardware open-drain safety (`uio_out[i]` tied to `0` when enabled).
- **Single-Source ISA Spec (`spec/isa.yaml`):** `tools/gen_isa.py` generates `src/isa_defs.vh`, `tools/isa_constants.py`, and `docs/ISA.md`.

## Repository Layout
- `spec/` — Single-source ISA YAML (`isa.yaml`) and cycle-exact semantics contract (`semantics.md`)
- `src/` — Synthesizable Verilog-2005 RTL (`project.v`, `protocore_top.v`, `proto_engine.v`, `bitstream_unit.v`, `host_spi.v`, `isa_defs.vh`)
- `tools/` — ISA generator (`gen_isa.py`), assembler/disassembler (`asm.py`), cycle-accurate golden ISS (`iss.py`), RP2350 MicroPython driver (`rp2350_driver.py`), and RTL mutation tester (`mutate.py`)
- `firmware/` — 9 protocol programs (`uart_tx`, `uart_rx`, `spi_master`, `i2c_master`, `ps2_rx`, `usb_ls_tx`, `usb_ls_device` (two 64-word engine pairs: a bidirectional low-speed USB device SIE), `eth_10baset_tx`, `bridge_sniffer`)
- `test/` — Gate-level-compatible cocotb protocol + lockstep differential test suite
- `formal/` — SymbiYosys formal verification proofs (k-induction, BMC, cover) and mutation report
- `tests_py/` — Assembler and golden ISS pytest suite
- `docs/` — Tiny Tapeout datasheet (`info.md`) and generated ISA reference (`ISA.md`)

## Verification Summary
- **Lint & Synthesis:** Zero warnings in Verilator (`--lint-only -Wall`), Icarus (`-g2012 -Wall`), and Yosys (`check -assert`).
- **Toolchain & ISS:** 45/45 pytest passing, including exhaustive 65,536-word assemble↔disassemble round-trip verification.
- **Cocotb Protocol + Lockstep Differential Suite:** 9/9 passing across all 8 protocols + randomized programs comparing `uo_out`, `uio_out`, and `uio_oe` against `ProtoCoreISS` on every single clock cycle (204k+ cycles in CI, 460k+ additional random soak cycles), verified on both RTL and synthesized gate-level netlist with zero `X`/`Z`.
- **Formal Verification (SymbiYosys):** 9/9 tasks passing (k-induction on `pc_fifo`, `bitstream_unit`, and top-level open-drain/reset safety; BMC depth 20 on engine stall/side-set invariance; 12 cover witnesses).
- **Mutation Testing:** 12/12 realistic RTL bugs injected across all modules killed (**100% kill rate**).
