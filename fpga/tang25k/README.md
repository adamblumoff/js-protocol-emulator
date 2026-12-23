# ProtoCore v2 on the Sipeed Tang Primer 25K Dock

FPGA bench target for the ProtoCore v2 Tiny Tapeout design. The unmodified ASIC RTL
(`src/project.v` and below, `tt_um_adamblumoff_protocore`) runs at **40.000 MHz** on the
GW5A-LV25MG121 of the Tang Primer 25K, with the two IHP SRAM macros replaced by
`sram_fpga_shim.v`. A Raspberry Pi Pico 2 is the SPI host and every protocol peer
(`tools/bench_suite.py`).

| File | Role |
| --- | --- |
| `tang25k_top.v` | Board top: PLL, reset synchroniser, `uio[7:0]` tristates, status LEDs, debug pins |
| `tang25k_pll_40m.v` | GW5A `PLLA`: 50 MHz (E2) to exactly 40 MHz |
| `sram_fpga_shim.v` | `RM_IHPSG13_1P_256x16_c2_bm_bist` stand-in (same ports, same timing), BSRAM |
| `tang25k.cst` | Pin constraints (3.3 V LVCMOS33) |
| `sim/gw5a_plla_model.v` | Behavioural `PLLA` for Icarus/Verilator only |
| `Makefile` | Open-source build and flashing |

## Build and flash

Toolchain: [OSS CAD Suite](https://github.com/YosysHQ/oss-cad-suite-build) (yosys,
nextpnr-himbaechel, Apicula `gowin_pack`, openFPGALoader), looked up on `PATH` and in
`~/.local/opt/oss-cad-suite/bin` (override with `OSS_CAD_SUITE=`).

```sh
make -C fpga/tang25k build          # build/protocore_tang25k.fs
make -C fpga/tang25k report         # utilisation, Fmax, bitstream size
make -C fpga/tang25k flash          # SRAM load over the Dock's USB-JTAG (lost at power-off)
make -C fpga/tang25k flash-persist  # write the on-board SPI flash
```

The flow is:

```sh
yosys -p "read_verilog -I../../src <core> sram_fpga_shim.v tang25k_pll_40m.v tang25k_top.v;
          synth_gowin -top tang25k_top -family gw5a -nolutram -setundef -run :map_luts;
          read_verilog -icells -lib -specify -DTIMING=1 +/abc9_model.v;
          abc9 -maxlut 8 -W 800; clean;
          synth_gowin -top tang25k_top -family gw5a -nolutram -setundef \
                      -json build/synth.json -run map_cells:"
nextpnr-himbaechel --top tang25k_top --json build/synth.json --write build/pnr.json \
    --device GW5A-LV25MG121NES --vopt cst=tang25k.cst --vopt sspi_as_gpio --freq 40 \
    --seed 11 --placer-heap-timingweight 28 --placer-heap-critexp 3
gowin_pack --sspi_as_gpio --cpu_as_gpio --ready_as_gpio --done_as_gpio \
    -d GW5A-25A -o build/protocore_tang25k.fs build/pnr.json
openFPGALoader -b tangprimer25k [-f] build/protocore_tang25k.fs
```

`src/sram_bb.v` (the ASIC black box) is not read. `build/` is git-ignored and `make build`
reproduces it; copy `build/protocore_tang25k.fs` to a machine that only flashes.

- `--sspi_as_gpio`: the 50 MHz oscillator pin E2 is also the SSPI WPN pin.
- `--ready_as_gpio --done_as_gpio`: the two core-board LEDs sit on the configuration pins
  READY (E8) and DONE (D7); Apicula releases them as user I/O with these flags.
- `--cpu_as_gpio`: as in Apicula's `examples/gw5a` flow.

### Rising-edge reference image

The reference image predates the parallel FIFO arbitration change. Its
queued Manchester receiver with EtherType filtering and optional early
sampling was built with Yosys 0.71+185, nextpnr-0.11.1-144 and Apicula with
`GW5A-25A.msgpack.xz`. Recheck timing when rebuilding from current RTL.

| Resource | Used | Available |
| --- | --- | --- |
| LUT4 | 16,401 | 23,040 (71.2 %) |
| MUX2_LUT5 / LUT6 / LUT7 / LUT8 | 2,852 / 548 / 210 / 79 | |
| ALU | 1,524 | 17,280 (8.8 %) |
| DFF | 5,315 | 23,040 (23.1 %) |
| BSRAM | 32 | 56 (57 %) |
| PLLA | 1 | 6 |
| IOB | 20 | 85 |

- **Fmax (clk_40m, routed): 40.71 MHz, PASS at 40 MHz** (1.8 % above target).
- `build/protocore_tang25k.fs`: 6,910,892 bytes (uncompressed). `gowin_pack` finishes with
  no errors.
- One nextpnr note: `ui_in[3]` (L5, a GCLK-capable pin) is routed through general routing
  instead of the dedicated clock path; it is a plain data input, so this is expected.

**Timing.** The critical path runs from engine 2's wide-mode register to its program
counter. Routing accounts for 16.36 ns of 24.56 ns. With the filter and early sampling
logic, the previous seed 3 and timing weight 25 reached 38.87 MHz. Seed 11, timing
weight 28 and criticality exponent 3 reached 40.71 MHz. Use the final routed frequency
in `make report` to check timing. Changes to `ABC9_W` rebuild synthesis. Changing
`SEED`, `TIMING_WEIGHT` or `CRITEXP` reruns placement and routing. Run `make clean`
after replacing tools in place.

`GW5A-LV25MG121NC1/I0` (the production grade) gives the same delays as `...NES` in this
nextpnr version (both 38.45 MHz on the same netlist), so the Makefile keeps Apicula's
`NES` device name.

### Current RTL

The frozen RTL no longer met timing with that recipe (39.61 MHz). Seed 7 with
`--placer-heap-alpha 0.55 --placer-heap-beta 0.82 --tmg-ripup` reached **41.05 MHz**
with OSS CAD Suite 2026-12-02. This image ran the CAN bench, and these are the defaults now. Seed 3 reached 40.30 MHz and seed 5 failed at 38.73 MHz.

### Experimental dual-edge Ethernet receiver

The four-engine build reached **47.74 MHz** on the Tang Primer 25K.
At 40 MHz the critical path takes 20.945 ns, leaving **4.055 ns**.
The prior dual-edge image had 0.217 ns to spare. The tested placement
used seed 5, timing weight 28, criticality exponent 3, alpha 0.55,
beta 0.82 and timing-driven rip-up. It uses 13,984 LUT4s, 3,460 flip-flops
and 38 BSRAMs.

From the repository root, keep the experiment in a separate build directory.

```sh
devcap make -C fpga/tang25k BUILD=build/ddr MRX_DDR=1 build report
```

The previous critical path included a large instruction mux implemented in
logic. The Tang dual-edge recipe sets `PC_FPGA_IMEM` to use four synchronous
block RAMs. Each bank samples the next owner and the address the program
counter or host will hold after the edge. A simultaneous write to that
address is forwarded. The engine still executes one instruction per tick.
The ASIC and default Tang configurations retain the asynchronous banks.

`PC_MRX_DDR` samples RD on both edges of the 40 MHz clock, giving eight
samples per 10 Mb/s bit. After two synchronizer stages per phase, both
samples are registered together before pin selection. This adds one clock
of receiver latency. The only half-cycle transfer runs directly from the
falling-edge synchronizer to a rising-edge register.

The build writes `report.json` and `route.sdf` and runs
[check_ddr.py](check_ddr.py) before packing. It checks all eight pins,
including the rising and falling synchronizers and the half-cycle
transfer. The reported margins use the modeled clock paths, data routes,
clock-to-Q delays and setup and hold limits. On RD (G10, bit 1) the
half-cycle setup and hold margins were 11.553 and 13.346 ns. The modeled
difference between paths from the same input buffer to the two sampling
flops was bounded by 83 ps on RD. These estimates assume a 50% duty cycle.
They exclude external jitter, metastability and analog behavior at the pad.
Verify the actual route each time. The ASIC has separate timing constraints.

#### First invalid frame

The FPGA records the last 32,768 synchronized samples (409.6 µs).
It freezes complete 16-bit words on the first frame counted by `MRX_BAD`,
even if filtered or dropped. The final incomplete word can omit up to seven
idle pairs. Traffic and counters continue. This trigger cannot detect
traffic that never acquired sync, or a valid frame lost to a full queue.

On a running `Eth10BaseTTrx` named `trx`, read the snapshot before stopping
RX. Use the current [Pico driver](../../tools/rp2350_driver.py).

```python
shot = trx.rx_failure()
if shot is not None:
    samples = shot.pop("samples")
    print(shot)
    print(samples.hex())
```

An unsupported image raises `RuntimeError`. A supported one returns
`None` until triggered. Each byte starts with the oldest sample in bit 0,
alternating rising and falling. Reset or writing `MRX_CTRL` clears the
snapshot. Use `trx.stop_rx()` then `trx.arm_rx()` to capture another
failure. This also clears the queue and counters.

| FPGA-only register | Readout |
| --- | --- |
| `0x70` | Bits 15–12 = D, 11 frozen, 10 wrapped, 9 final level, 8–6 trailing bit count, 5 filtered, 4 storage missed, 3 CRC mismatch, 2 bad ending, 1 overflow, 0 too short |
| `0x71` | Decoded byte count, capped at 256 |
| `0x72–73` | Raw CRC state, low word first, before final XOR |
| `0x74` | Prior good frames modulo 65,536 |
| `0x75` | Next trace write index when frozen. Write a word index to seek |
| `0x76` | Trace word. Reads advance and wrap at 2,048 |
| `0x77` | Format identifier `0xDD01` |

[Captured failure](../../tests_py/data/ethernet_ddr_glitch.txt) contains
the expected frame and a byte-aligned excerpt of the sampled waveform.
The [replay test](../../tests_py/test_bench_suite.py) checks the corrupted
frame and repeats the decode after changing just the single discrepant sample.
The trace identifies the sampled error, but does not locate its electrical source.

## Clock, reset and LEDs

- **PLL**: `PLLA`, internal feedback, integer dividers only.
  PFD = 50 / IDIV 1 = 50 MHz, VCO = 50 x FBDIV 1 x MDIV 24 = 1200 MHz (800..1600),
  CLKOUT0 = 1200 / ODIV0 30 = **40.000 MHz** (exact; the oscillator's tolerance only).
  `gowin_pack` computes the charge pump and loop filter from PFD and VCO
  (`GW5A_25A.get_pll_attrvals`); `ICP_SEL`/`LPF_RES` are left unset on purpose.
- **Reset**: the core's `rst_n` is low while the PLL is unlocked, while `ext_rst_n`
  (Pico 2 GP6, internal pull-up) is low, or while S2 (H10, high when pressed, internal
  pull-down) is pressed. Both pins pass a 2-flop synchroniser; release is stretched by
  16 clocks. Everything in the 40 MHz domain is cleared asynchronously by PLL unlock, so
  no power-up values are needed.
- **LEDs** (core board): `led_ready` (E8) = 1 Hz heartbeat counted on the 40 MHz clock,
  `led_done` (D7) = PLL locked and core out of reset. `LED_ON` (default 1, LED on when the
  pin is high) flips the polarity if a board revision differs.
- **Debug** (J6): `dbg_clk_div` (H8) = clk_40m / 4 = 10.000 MHz square wave (frequency
  counter / scope check of the PLL), `dbg_lock` (H5) = PLL lock.

## SRAM shim

`sram_fpga_shim.v` keeps the macro's module name and full port list, so `src/project.v`
instantiates it unchanged as `sram0` / `sram1`. On `posedge A_CLK` with `A_MEN = 1`:
`A_WEN = 1` writes `(mem & ~A_BM) | (A_DIN & A_BM)` and holds `A_DOUT`; otherwise `A_REN = 1`
loads `A_DOUT <= mem[A_ADDR]`; every other cycle holds both. That is the IHP model's
behaviour for every access `src/sram_port.v` issues (it never raises `A_WEN` and `A_REN`
together, the one case the shim does not model: the macro's write-through). Contents and
`A_DOUT` power up as zero; `A_DLY` and the BIST pins are ignored.

The per-bit mask maps each of the 16 bit lanes to its own single-port BSRAM (16 per bank,
32 total). yosys prints four warnings from its own Gowin BSRAM techmap
(`brams_map_gw5a.v:114`, narrow-width data padding); they are not from this design.
`tests_py/test_bench_suite.py` checks the shim against the IHP behavioural model for
40,000 random cycles per bank (reads, bit- and byte-masked writes, idle holds, two banks).

## Pinout and wiring

All I/O is 3.3 V LVCMOS33. FPGA ball names follow Apicula's
`examples/gw5a/primer25k.cst`; find each PMOD pin by its ball on the Dock silkscreen or
schematic. **Connect GND between the Dock and the Pico 2; do not tie the two 3V3 rails
together** (each board is powered from its own USB port).

### PMOD J6: host SPI and control

| Ball | Port | FPGA pin | ProtoCore | Pico 2 | DL16 |
| --- | --- | --- | --- | --- | --- |
| G5 | `host_cs_n` | in, pull-up | `ui_in[0]` HOST_CS_N | GP5 (CS_N) | CH8 |
| G8 | `host_sck` | in, pull-down | `ui_in[1]` HOST_SCK | GP2 (SPI0 SCK) | CH9 |
| H7 | `host_mosi` | in | `ui_in[2]` HOST_MOSI | GP3 (SPI0 TX) | CH10 |
| J5 | `host_miso` | out, 8 mA | `uo_out[0]` HOST_MISO | GP4 (SPI0 RX) | CH11 |
| F5 | `ext_rst_n` | in, pull-up | core reset (low = reset) | GP6 | - |
| G7 | `host_irq` | out, 8 mA | `uo_out[1]` | GP7 | CH12 |
| H8 | `dbg_clk_div` | out, 8 mA | 10 MHz from clk_40m | - | scope |
| H5 | `dbg_lock` | out, 8 mA | PLL lock | - | - |

### PMOD J4: protocol bus `uio[7:0]`

Bidirectional (`uio[i] = uio_oe[i] ? uio_out[i] : 'z'`), no pull, 8 mA. Eight straight
wires to the Pico 2 serve every stage; tap them for the logic analyzer.

| Ball | `uio` | Pico 2 | DL16 |
| --- | --- | --- | --- |
| G11 | `uio[0]` | GP8 | CH0 |
| G10 | `uio[1]` | GP9 | CH1 |
| D11 | `uio[2]` | GP10 | CH2 |
| D10 | `uio[3]` | GP11 | CH3 |
| B11 | `uio[4]` | GP12 | CH4 |
| B10 | `uio[5]` | GP13 | CH5 |
| C11 | `uio[6]` | GP14 | CH6 |
| C10 | `uio[7]` | GP15 | CH7 |

#### Alternate Pico wiring

`--alt-pins` moves `uio[0..3]` to GP16, GP17, GP18 and GP19 in order.
`uio[4..7]` stay on GP12 through GP15. The J6 host wiring stays the same.
Use `bench_suite.use_alt_pins()` before creating a bench in the MicroPython REPL.
The [archived two-channel captures](../../docs/captures/README.md) used this map
with a different probe order from the eight-channel example above.

### PMOD J5: GP outputs and inputs (optional probes)

| Ball | Port | ProtoCore |
| --- | --- | --- |
| A11 | `gp_out[0]` | `uo_out[2]` |
| A10 | `gp_out[1]` | `uo_out[3]` |
| E11 | `gp_out[2]` | `uo_out[4]` |
| E10 | `gp_out[3]` | `uo_out[5]` |
| K11 | `gp_out[4]` | `uo_out[6]` |
| L11 | `gp_out[5]` | `uo_out[7]` |
| L5 | `gp_in[0]` | `ui_in[3]` (pull-down) |
| K5 | `gp_in[1]` | `ui_in[4]` (pull-down) |

`ui_in[7:5]` are tied to 0. With `firmware/usb_ls_device.pasm` loaded, `uo_out[7]` (L11) is
the DATA toggle and `uo_out[5:1]` (G7, A11, A10, E11, E10) the protocol engine's state.

### Wiring diagram

```
 Tang Primer 25K Dock                     Raspberry Pi Pico 2         DL16 logic analyzer
 ---------------------                     -------------------         -------------------
 J6  G5  host_cs_n   <-------------------- GP5  CS_N ---------------+-> CH8
 J6  G8  host_sck    <-------------------- GP2  SPI0 SCK -----------+-> CH9
 J6  H7  host_mosi   <-------------------- GP3  SPI0 TX ------------+-> CH10
 J6  J5  host_miso   --------------------> GP4  SPI0 RX ------------+-> CH11
 J6  F5  ext_rst_n   <-------------------- GP6  RST_N
 J6  G7  host_irq    --------------------> GP7  IRQ ----------------+-> CH12
 J4  G11 uio[0]      <-------------------> GP8  ---------------------+-> CH0
 J4  G10 uio[1]      <-------------------> GP9  ---------------------+-> CH1
 J4  D11 uio[2]      <-------------------> GP10 ---------------------+-> CH2
 J4  D10 uio[3]      <-------------------> GP11 ---------------------+-> CH3
 J4  B11 uio[4]      <-------------------> GP12 ---------------------+-> CH4
 J4  B10 uio[5]      <-------------------> GP13 ---------------------+-> CH5
 J4  C11 uio[6]      <-------------------> GP14 ---------------------+-> CH6
 J4  C10 uio[7]      <-------------------> GP15 ---------------------+-> CH7
 J4/J6 GND           --------------------- GND  ---------------------+-- GND
```

### What the bench puts on `uio` (all over the same eight wires)

| Stage / test | uio0 (GP8) | uio1 (GP9) | uio2 (GP10) | uio3 (GP11) |
| --- | --- | --- | --- | --- |
| 2 UART 1 Mb/s | RX <- Pico UART TX | TX -> Pico PIO RX | | |
| 2 SPI modes 0-3 | MOSI -> PIO | SCK -> PIO | MISO <- PIO | |
| 2 I2C (open drain) | SDA, Pico pull-up | SCL, Pico pull-up | | |
| 2 PS/2 RX | DATA <- PIO | CLK <- PIO | | |
| 2 UART->SPI bridge | RX <- Pico UART TX | MOSI -> PIO | SCK -> PIO | MISO <- PIO |
| 3 DMA + LA | bytes out, Pico inputs (pull-down) on all of uio[7:0] | | | |
| 4 LS USB | D- , Pico pull-up | D+, Pico pull-down | | |
| 4 10BASE-T | TD -> PIO, Pico pull-down | RD <- PIO | | |

Run the bench from a host with the Pico 2 on USB:

```sh
tools/deploy_pico2.sh --stage all       # default wiring, or --stage 1 / 2 / 3 / 4
# For alternate wiring use this command instead
tools/deploy_pico2.sh --stage all --alt-pins
```

Stage 2 uses UART1 TX on GP8 by default or UART0 TX on GP16 with alternate wiring.
Leave the unused hardware RX pin free (GP21 or GP1 respectively). PIO samples the
FPGA TX wire on GP9 or GP17 at eight times the baud rate and checks the stop bit.
The bench sends the known message in both directions independently. SPI uses eight
engine ticks per bit, giving 625 kHz at divider 8 and 2.5 MHz for the bridge at divider 2.

Stage 4 uses the Pico as a logic-level USB host and Ethernet peer. It does not
establish Linux enumeration or twisted-pair operation. The [Ethernet driver](../../docs/ethernet.md)
probes for the hardware receive queue. Older images use SM1 and SM2 to sample RD
and SM3 to detect idle. The bench prints which receiver supplied a valid frame. Do not connect another active host while the Pico is
driving the bus.

The Pico measures the link pulse with a short diagnostic that copies the TX drive
instruction and drives TD low at the release boundary. The normal firmware releases
TD to a weak pull-down, so the observed falling edge includes the line discharge.
The on-chip analyzer times rising edges on the unmodified firmware. At 40 MHz the
expected interval is 640,002 clocks (16.00005 ms).

### Faster host reads

The default Pico SPI clock is 4 MHz. On the 120 MHz Pico profile, call
`bench.try_fast_spi()` after `bench.reset()` and before starting traffic.
It requests 4.8 MHz, then reads VERSION and CAPABILITY 32 times each.
A mismatch returns `False` and restores the default rate. A bus exception
also restores the default rate and propagates the error. A successful
probe is a startup check. Validate SRAM reads and frame checksums on the
actual wiring. Native 6 MHz SPI gave incorrect register values on this rig.

### External 10BASE-T check

Use an isolated link with a peer set to 10 Mb/s half duplex and address
`10.0.0.1`. The interface must accept a 3.3 V Manchester transmit signal
on J4 G11 (TD) with idle release, and drive a squelched, idle-low receive
signal on J4 G10 (RD). Use a compatible line driver, receiver and isolation
magnetics. A bare jack or an RMII module cannot connect directly to these
signals. Disconnect the Pico peer leads from TD and RD, keep the J6 host
connections and common ground, and leave the regular peer stages off.

Run the following on the Pico with the bench files installed.

```python
import bench_suite as b
b.use_alt_pins()
b.external_arp(timeout_us=30_000_000)
```

While it listens, send an ARP request for `10.0.0.2` from the isolated
peer. The routine checks the received FCS, stages one reply and resets
the FPGA on exit. Count this as a cable pass only when the peer receives
the reply from `02:00:00:c0:ff:ee`. DMA completion alone cannot verify
the external transmit path.
