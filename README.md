# ProtoCore v2

ProtoCore is a programmable I/O chip for the Jane Street Protocol Emulator ASIC Competition. It targets a 40 MHz clock and an 8 × 4 tile footprint on Tiny Tapeout IHP 130 nm CMOS5L. A host loads small programs over SPI. All eight bidirectional pins remain available for the protocols those programs implement.

**Features frozen for tapeout.** See the [verification record and release checklist](docs/tapeout.md) for the ASIC configuration, evidence and remaining checks.

The [UART-to-SPI bridge](tools/bench_suite.py) shows why the engines can share data. Once configured, the first engine receives a byte, the second clocks it onto SPI, and the third timestamps MOSI transitions. The host can read the results afterward.

```text
UART RX ──► SM0 ── linked FIFO ──► SM1 ──► MOSI / SCK
                                   │
                                   └── pin tap ──► SM2 ── DMA-B ──► timestamps
```

[Try the simulator](#write-a-pulse-protocol-in-five-minutes) · [Inspect board captures](docs/captures/README.md) · [Wire the FPGA bench](fpga/tang25k/README.md) · [Read the datasheet](docs/info.md)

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

The protocol uses one FIFO byte per symbol. A zero holds the pin high for two ticks, a one for six. The pin idles low between symbols. Here is the complete [program](examples/pulse.pasm).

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

For a board program, put the source in `firmware/` and run `python tools/gen_bench_firmware.py`. The [Pico driver](tools/rp2350_driver.py) provides `upload`, `configure`, `enable` and `put`. Pass `bank=0` to `upload` to write just SM0's bank. Omitting the bank broadcasts to all four.

## What is on the chip

| Block | What a program can use |
|---|---|
| Four pin engines | Each has 32 × 16-bit instruction memory, eight-entry TX and RX FIFOs, side-set, delays and hardware loops. Pair SM0+1 or SM2+3 for 64 instructions. |
| Timing and bit processing | Fractional dividers, edge resynchronization, clock recovery, NRZI and Manchester coding, stuffing, sync matching and per-engine CRCs up to 16 bits. |
| Packet memory | Two DMA channels move bytes between engine FIFOs and a 512-byte SRAM bank. A shared CRC-32 unit checks or appends a frame checksum. |
| Logic analyzer | A second 512-byte SRAM bank stores run-length encoded pin observations. A pattern or flag can trigger capture. |
| Host and pins | Mode 0 SPI, burst transfers, interrupts, synchronized inputs, registered outputs and per-pin open drain. `VERSION` reads `0x5044` and `CAPABILITY` reads `0x24FF`. |

See the [generated ISA](docs/ISA.md), [cycle semantics](spec/semantics.md) and [firmware](firmware/) for the register fields, timing rules and working programs.

## What the bench demonstrates

The Tang Primer 25K runs the ASIC RTL with FPGA memory in place of the two IHP SRAM macros. A Pico 2 runs the host driver and plays the protocol peers. The [archived DL16 traces](docs/captures/README.md) predate the latest driver changes. Recheck them with `python tools/check_captures.py`.

| Protocol | Evidence and limits |
|---|---|
| UART, I²C and PS/2 | The Pico PIO bench and DL16 both verified all 29 UART bytes in each direction at 1 Mb/s. The I²C trace includes NACK and ACK. The PS/2 trace includes a deliberately bad parity bit. |
| SPI and bridge | Measured SCK is 625 kHz at divider 8 and 2.5 MHz at divider 2. All four modes passed at dividers 16, 8, 4, 2 and 1. The DL16 measured 5 MHz at divider 1. |
| Low-speed USB | The Pico-host capture includes a descriptor request and a repeated DATA1 after a withheld ACK. Host software services SETUP requests. Physical Linux enumeration remains unverified. |
| 10BASE-T | The [Manchester receiver](docs/info.md#10base-t-transceiver) queues up to eight 64-byte frames or two 256-byte frames. Sustained throughput depends on how fast the host drains the queue. The pins require an external line interface for twisted pair. |

## Verification

Install Icarus Verilog, Verilator and the OSS CAD Suite for RTL and formal work. From a Python virtual environment, run the following checks. NumPy and PyUSB are only needed for the DL16 transport tests and new captures.

```sh
python -m pip install -r test/requirements.txt PyYAML mpy-cross numpy pyusb
python tools/gen_bench_firmware.py --check
python -m pytest -q tests_py -k 'not test_sram_fpga_shim_matches_ihp_macro_model'
(cd test && make COCOTB_TEST_FILTER="'^(?!.*test_lockstep_random_differential)'")
bash formal/run_formal.sh
```

The [test workflow](.github/workflows/test.yaml) also regenerates the ISA files and checks for differences. The commands above exclude the long randomized SRAM comparison and differential soak. The [formal tasks](formal/) cover engine stalls, FIFOs, bit processing, CRC, memory arbitration and pad safety. The [mutation report](formal/mutation_report.json) records the faults tested against a specific RTL revision.
