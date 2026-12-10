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
    --seed 7 --placer-heap-timingweight 30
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

### Results

`make build` from a clean tree (oss-cad-suite: Yosys 0.71+185, nextpnr-0.11.1-144,
Apicula with `GW5A-25A.msgpack.xz`), about 14 minutes on 4 cores:

| Resource | Used | Available |
| --- | --- | --- |
| LUT4 | 15,672 | 23,040 (68 %) |
| MUX2_LUT5 / LUT6 / LUT7 / LUT8 | 2,781 / 491 / 147 / 42 | |
| ALU | 1,372 | 17,280 (7 %) |
| DFF | 5,052 | 23,040 (21 %) |
| BSRAM | 32 | 56 (57 %) |
| PLLA | 1 | 6 |
| IOB | 20 | 85 |

- **Fmax (clk_40m, routed): 41.78 MHz, PASS at 40 MHz** (4.4 % margin).
- `build/protocore_tang25k.fs`: 6,803,884 bytes (uncompressed); `gowin_pack` finishes with
  no errors.
- One nextpnr note: `ui_in[3]` (L5, a GCLK-capable pin) is routed through general routing
  instead of the dedicated clock path; it is a plain data input, so this is expected.

**How timing was closed.** The critical paths are inside the unmodified core (pair-mode
IMEM fetch into engine decode, OSR count and `pc`, about 25 logic levels), and routing is
about 63 % of their delay. yosys' default mapping (`abc9 -W 500`) reached only
38.3-38.6 MHz across seeds, placer settings and `--tmg-ripup`. Mapping with
`abc9 -W 800` (a wire-delay estimate closer to the routed average) plus placer timing weight
30 and seed 7 reaches 41.78 MHz. Synthesis and placement are deterministic: a rebuild
reproduces the same netlist (24,148 cells) and the same result. If a toolchain update
moves the result below 40 MHz, nextpnr stops with a timing error; re-tune with
`make SEED=<n> TIMING_WEIGHT=<w> ABC9_W=<w> build`.

`GW5A-LV25MG121NC1/I0` (the production grade) gives the same delays as `...NES` in this
nextpnr version (both 38.45 MHz on the same netlist), so the Makefile keeps Apicula's
`NES` device name.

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
| 2 UART 1 Mb/s | RX <- Pico UART1 TX | TX -> Pico UART1 RX | | |
| 2 SPI modes 0-3 | MOSI -> PIO | SCK -> PIO | MISO <- PIO | |
| 2 I2C (open drain) | SDA, Pico pull-up | SCL, Pico pull-up | | |
| 2 PS/2 RX | DATA <- PIO | CLK <- PIO | | |
| 2 UART->SPI bridge | RX <- Pico UART1 TX | MOSI -> PIO | SCK -> PIO | MISO <- PIO |
| 3 DMA + LA | bytes out, Pico inputs (pull-down) on all of uio[7:0] | | | |
| 4 LS USB | D- , Pico pull-up | D+, Pico pull-down | | |
| 4 10BASE-T | TD -> PIO, Pico pull-down | RD <- PIO | | |

Run the bench from a host with the Pico 2 on USB:

```sh
tools/deploy_pico2.sh --stage all       # or --stage 1 / 2 / 3 / 4
```
