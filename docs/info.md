## How it works

**ProtoCore** (`tt_um_adamblumoff_protocore`) is a general-purpose, reprogrammable protocol emulator ASIC targeting Tiny Tapeout IHP 130nm CMOS5L (`8x4` tiles). Rather than implementing hard-coded UART, SPI, or I2C peripherals, ProtoCore provides four single-cycle, PIO-style programmable pin engines (`SM0`–`SM3`) backed by a shared 64 × 16-bit instruction memory, linkable inter-engine FIFOs, passive internal pin tapping, hardware open-drain I/O, and protocol-agnostic bitstream primitives.

### Key Architectural Blocks
- **Single-Clock Host SPI Port (`ui_in[2:0]` / `uo_out[0]`):** Oversampled SPI Mode-0 24-bit register/program loader (`CS_N`, `SCK`, `MOSI`, `MISO`) operating entirely in the `clk` domain with 2-FF input synchronizers and zero clock-domain crossings. Leaves all 8 bidirectional `uio[7:0]` pads free for protocols.
- **4 Parameterized PIO-Style Pin Engines:** 16-bit single-cycle ISA (`JMP`, `WAIT` with optional `Y` timeout & edge detect, `IN`, `OUT`, `PUSH`/`PULL`, `MOV`, `IRQ`, `SET`) with 2-bit parallel side-set (`NONE`, `LOW`, `HIGH`, `TOGGLE`), inline delays, zero-overhead hardware `.wrap_target`/`.wrap` loops, 12-bit clock dividers with edge-resync, and 4×8-bit TX/RX FIFOs.
- **Linkable Inter-Engine FIFOs & Passive Pin Tap:** Any engine's `PULL` can source bytes directly from another engine's RX FIFO (enabling host-free hardware protocol bridges such as UART↔I2C or SPI↔UART). Setting `tap_internal` lets an engine passively observe another engine's driven pads and record 16-bit cycle timestamps into its RX FIFO for concurrent protocol analysis and clock-stretch profiling.
- **Protocol-Agnostic Bitstream Transform Units (BTU):** Each engine includes a programmable 1–16-bit LFSR/CRC (configurable polynomial, width, seed, and bit order), a configurable run-length bit stuffer/destuffer (e.g., 6 consecutive bits for USB, 5 for CAN), and a line coder (`NRZ`, `NRZI`, `Manchester`, differential pair). Complex protocols such as Low-Speed USB (1.5 Mbps) and 10BASE-T Ethernet TX run as pure firmware programs without protocol-specific silicon.
- **Safety & Reset Hygiene:** Every output is registered and every input passes through a 2-FF synchronizer. Per-pin hardware open-drain mode (`OD_MASK`) ties `uio_out[i] = 0` so firmware can never drive an open-drain bus high. Active-low reset (`rst_n = 0`) halts all engines and forces `uio_oe = 8'h00`.

### Demonstrated Firmware Programs
All eight protocols live in `firmware/*.pasm` and share the 64-word instruction store:
1. **UART TX** (6 words) and **UART RX** (8 words), 8N1 LSB-first
2. **SPI Master** (14 words), full-duplex modes 0–3
3. **I²C Master** (21 words), hardware open-drain with active SCL clock-stretching support
4. **PS/2 Keyboard RX** (21 words), device-clocked bidirectional frame capture
5. **Low-Speed USB TX** (23 words), 1.5 Mbps NRZI + 6-bit bit-stuffing + CRC5/CRC16 + SE0 EOP
6. **10BASE-T Ethernet TX** (17 words), 10 Mbps Manchester-encoded frame with FCS
7. **Concurrent Bridge + Timestamped Edge Sniffer** (18 words), host-free inter-engine streaming

## How to test

1. **Upload & run via the RP2350 demo board** using `tools/rp2350_driver.py` over SPI Mode 0 on `ui_in[0]=CS_N`, `ui_in[1]=SCK`, `ui_in[2]=MOSI`, `uo_out[0]=MISO` (at `SCK ≤ clk / 6`, e.g., up to 8 MHz at 50 MHz `clk`).
2. Read `VERSION` (`0x09`) → expects `0x5043` (`"PC"`).
3. Assemble any `.pasm` program with `python tools/asm.py firmware/<name>.pasm`, upload words to `IMEM_ADDR` (`0x03`) / `IMEM_DATA` (`0x04`), verify via readback, configure `CLKDIV`/`EXECCTRL`/`PINCTRL`/`OD_MASK`/`PIN_OWNER`, and set `CTRL` (`0x00`) to start the desired engine(s).
4. Run the automated verification suites locally:
   - `pytest -v tests_py/` (assembler round-trip of all 65,536 words + ISS protocol tests)
   - `cd test && make` (cocotb RTL & gate-level protocol + cycle-accurate lockstep differential tests)
   - `bash formal/run_formal.sh` (SymbiYosys formal induction, BMC, and cover proofs)
   - `python tools/mutate.py` (12-mutant RTL fault-injection kill-rate audit)

## External hardware

- Standard Tiny Tapeout demo board (RP2350 host drives `clk`, `rst_n`, and host SPI on `ui_in[2:0]` / `uo_out[0]`).
- For open-drain protocols (**I²C**, **PS/2**), attach external pull-up resistors (e.g., 4.7 kΩ to 3.3 V) on the selected `uio` pins via a Pmod.
- For **10BASE-T Ethernet** or **Low-Speed USB** physical bench testing, use an external line driver / Pmod transceiver matching the target electrical standard.
