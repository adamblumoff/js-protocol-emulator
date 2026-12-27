# ProtoCore v2

ProtoCore lets you change the wire protocol after fabrication. A host loads programs over a dedicated SPI port. Four independent state machines can then sample pins, drive outputs and exchange bytes without involving the host in each transfer. All eight bidirectional pins are available to those programs.

The [FPGA bridge demo](tools/bench_suite.py) sends `Bridge!\n` into a UART at 1 Mb/s. SM0 receives each byte. SM1 pulls it directly from SM0’s receive FIFO and shifts it out on SPI at 2.5 MHz. SM2 watches the same MOSI signal internally, leaving SM3 free.

```text
UART RX (uio0) ──► SM0 RX FIFO ──► SM1 ──► MOSI (uio1) and SCK (uio2)
                                    ▲        │
                   MISO (uio3) ─────┘        └─ MOSI tap ─► SM2 ─► DMA-B ─► SRAM
```

After the transfer, the bench checks the eight output bytes, the target’s eight replies and the spacing of MOSI edges within each byte. Changing SM1’s program and pin configuration changes the output protocol. The [RTL and gate test](test/test.py) uses the same linked FIFO and edge sniffer to forward UART to UART.

ProtoCore targets 40 MHz in 8 × 4 Tiny Tapeout tiles on IHP 130 nm CMOS5L for the [Jane Street Protocol Emulator ASIC Competition](https://blog.janestreet.com/protocol-emulator-asic-competition/). The frozen design passed timing, precheck and gate simulation in the official Tiny Tapeout build. The [verification record](docs/tapeout.md) details the remaining electrical warnings and release checks.

[Explore the die](https://adamblumoff.github.io/js-protocol-emulator/) · [Add a protocol](#new-protocols-on-a-frozen-chip) · [Try the simulator](#write-a-pulse-protocol-in-five-minutes) · [Read the datasheet](docs/info.md) · [Look up an instruction](docs/ISA.md) · [Inspect board captures](docs/captures/README.md) · [Wire the FPGA bench](fpga/tang25k/README.md)

## New protocols on a frozen chip

The design has been frozen since 13 December 2026. These programs came later and change nothing in the layout.

| Program | What it adds | Tested |
|---|---|---|
| [CAN 2.0 node](docs/can.md) | Sends and receives 11 and 29-bit frames at up to 1 Mb/s. Arbitration, CRC-15, bit stuffing and the ACK all run on the chip. | Simulator, RTL, routed netlist, and [FPGA against can2040](docs/can.md#on-the-bench) |
| [I²C with reads](firmware/i2c_transfer.pasm) | Register reads with a repeated start at 100 and 400 kHz, clock stretching and NACK handling. | Simulator, RTL, routed netlist, and FPGA against the RP2350's I²C peripheral |

CAN is the harder test of the architecture. A receiver must check a checksum and answer within one bit time, and a sender must notice a lost bit before the next one starts. The chip contains no CAN controller. The program combines the stuffing unit, a programmable CRC, clock recovery and four engines that signal each other. On the FPGA bench it exchanged frames with an independent CAN implementation at four rates up to 1 Mb/s and won and lost arbitration without an error. A CAN transceiver and a commercial controller remain untested.

## Write a pulse protocol in five minutes

Start in the repository root with Python 3.11 or newer. These two commands need no hardware or third-party packages.

```sh
python tools/asm.py examples/pulse.pasm
python -m examples.pulse
```

The first command prints eight instructions. The second loads them into the cycle simulator, writes `0, 1, 0` to SM0's transmit FIFO and samples `uio0` once per clock. Each `#` is one high clock.

```text
..##.....######......##.........................
High ticks [2, 6, 2]
```

Each FIFO byte carries one symbol in bit 0. A zero holds the pin high for two ticks, a one for six. The pin idles low between symbols. Here is the complete [program](examples/pulse.pasm).

```asm
.wrap_target
        SET PINDIRS, 1
        PULL BLOCK
        OUT X, 1
        JMP !X, short
        SET PINS, 1 [5]
        JMP idle side 0
short:  SET PINS, 1 [1]
idle:   SET PINS, 0
.wrap
```

1. `SET PINDIRS` makes `uio0` an output. `PULL BLOCK` waits for input without toggling the pin.
2. The [simulator setup](examples/pulse.py) selects right shifts, so `OUT X, 1` takes the least significant bit. `JMP !X` selects the short pulse when that bit is zero.
3. Each `SET` costs one tick plus the delay in brackets. The long path lowers the pin during the jump with `side 0`. The short path falls through to `idle`.
4. Change `[5]` to `[3]` and rerun `python -m examples.pulse`. The middle pulse now lasts four clocks, or 100 ns at 40 MHz. Restore `[5]` before running the example test.

For a board program, put the source in `firmware/` and run `python tools/gen_bench_firmware.py`. The [Pico driver](tools/rp2350_driver.py) provides `upload`, `configure`, `enable` and `put`. For this eight-word program, `bank=0` selects SM0 alone. Omitting the bank broadcasts to all four. See the [board example](docs/info.md#how-to-test) for a complete UART transmission.

## What is on the chip

UART framing, SPI clock phase and I²C bus sequencing live in [firmware](firmware/). Hardware handles operations that would otherwise consume several instructions per bit, such as updating a CRC or inserting a stuffed bit. Two engines can share instruction space when a protocol needs more code. The [USB device](firmware/usb_ls_device.pasm) uses both pairs, one for line timing and one for packet decisions.

| Block | What a program can use |
|---|---|
| Four pin engines | Each has 32 × 16-bit instruction memory, eight-entry TX and RX FIFOs, side-set, delays and hardware loops. Pair SM0+1 or SM2+3 for 64 instructions. |
| Timing and bit processing | Fractional dividers, edge resynchronization, clock recovery, NRZI and Manchester coding, stuffing, sync matching and per-engine CRCs up to 16 bits. |
| 10BASE-T receiver | Fixed logic that recovers Manchester data on `uio1`, checks each frame and queues it in SRAM. Every other protocol here is received by a program. |
| Packet memory | Two DMA channels move bytes between engine FIFOs and a 512-byte SRAM bank. A shared CRC-32 unit checks or appends a frame checksum. |
| Logic analyzer | A second 512-byte SRAM bank stores run-length encoded pin observations. A pattern or flag can trigger capture. |
| Host and pins | Mode 0 SPI, burst transfers, interrupts, synchronized inputs, registered outputs and per-pin open drain. `VERSION` reads `0x5044` and `CAPABILITY` reads `0x24FF`. |

See the [generated ISA](docs/ISA.md), [cycle semantics](spec/semantics.md) and [firmware](firmware/) for the register fields, timing rules and working programs.

## What the bench demonstrates

A Pico 2 acts as host and protocol peer for a Tang Primer 25K FPGA. The FPGA substitutes block RAM for the ASIC SRAM macros. The [capture notes](docs/captures/README.md) distinguish eight archived DL16 traces from later board runs. Replay the traces with `python tools/check_captures.py`.

| Program | What the bench established |
|---|---|
| [UART](firmware/uart_rx.pasm) | The archived trace shows `ProtoCor` in both directions at 1 Mb/s, 8N1. A later run verified all 29 bytes each way with the Pico and DL16. |
| [SPI controller](firmware/spi_master.pasm) | All four modes passed at five divider settings from 312.5 kHz to 5 MHz. The archived SPI and bridge traces show 625 kHz and 2.5 MHz. A later DL16 run measured 5 MHz. The application controls chip select. |
| [I²C controller](firmware/i2c_master.pasm) | The write-only program waits for clock stretching and reports ACK or NACK per byte. The capture shows a NACK at address `0x52`, then a successful three-byte write. |
| [PS/2 receiver](firmware/ps2_rx.pasm) | The trace includes two copies of scan code `0x5A`, one with deliberately bad parity and one with correct parity. |
| [Low-speed USB](firmware/usb_ls_device.pasm) | The Pico requested a descriptor and withheld an ACK. The device repeated the DATA1 packet. Host software services SETUP requests. Enumeration on a physical PC remains unverified. |
| [10BASE-T](docs/info.md#10base-t-transceiver) | The archived trace shows an ARP request and reply with valid frame checksums. Later tests exercised [queued reception](docs/ethernet.md) at logic level. Twisted-pair operation needs an external line interface and remains unverified. |

## Verification

CI uses [OSS CAD Suite 2026-12-13](https://github.com/YosysHQ/oss-cad-suite-build/releases/tag/2026-12-13) for lint, bench simulation and formal checks. Verilator 5.032 reports false `BLKSEQ` warnings for temporary variables in the CRC function. Use the pinned suite to reproduce CI with all warnings enabled.

Install Icarus Verilog separately for cocotb so it uses your virtual environment’s Python. In a fresh Python 3.12 environment, set `OSS_CAD_SUITE` to the extracted suite directory and run the following commands from the repository root.

```sh
python -m pip install -r test/requirements.txt -r tests_py/requirements.txt
python tools/gen_bench_firmware.py --check
PATH="$OSS_CAD_SUITE/bin:$PATH" python -m pytest -q tests_py -k 'not test_sram_fpga_shim_matches_ihp_macro_model and not soak'
(cd test && make COCOTB_TEST_FILTER="'^(?!.*test_lockstep_random_differential)'" && python -m cocotb_tools.check_results results.xml)
PATH="$OSS_CAD_SUITE/bin:$PATH" bash formal/run_formal.sh
```

The dev container sets `OSS_CAD_SUITE` and preinstalls both environments. Skip the pip command and use `/ttsetup/bench/bin/python` for pytest. The default environment keeps Tiny Tapeout’s own Python dependencies for layout and cocotb.

The [test workflow](.github/workflows/test.yaml) also regenerates the ISA files and checks for differences. The commands above exclude the long randomized SRAM comparison and soak tests. The [formal tasks](formal/) cover engine stalls, FIFOs, bit processing, CRC, memory arbitration and pad safety. The [mutation report](formal/mutation_report.json) records the faults tested against a specific RTL revision.
