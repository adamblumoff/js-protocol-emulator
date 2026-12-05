## How it works

**ProtoCore v2** (`tt_um_adamblumoff_protocore`) is a reprogrammable protocol emulator for Tiny Tapeout IHP 130 nm CMOS5L (`8x4` tiles, 40 MHz). It has no UART, SPI, I²C, USB or Ethernet hardware. Instead, four PIO-style pin engines (`SM0`–`SM3`) run small programs, backed by two hardened IHP SRAM banks, two FIFO↔SRAM DMA channels, a CRC-32 unit and an RLE logic analyzer. `VERSION` reads `0x5044` and `CAPABILITY` reads `0x24FF`. `spec/semantics.md` defines every clock of behaviour; the Python golden model (`tools/iss.py`) matches the RTL cycle for cycle.

### Blocks

- **Host SPI port** (`ui_in[2:0]`, `uo_out[0]`): SPI mode 0, 24-bit register frames `{wr, addr[6:0]}, data[15:0]`, oversampled in the `clk` domain (2-FF synchronizers, no second clock). Burst writes and burst reads move IMEM, FIFO and SRAM data with one frame. All eight `uio` pads stay free for protocols.
- **Four pin engines**: a 16-bit, single-cycle ISA (`JMP`, `WAIT` with a `Y` timeout, `IN`, `OUT`, `PUSH`/`PULL`, `MOV`, `IRQ`, `SET`). Each engine has side-set, delays, hardware wrap loops (with a conditional exit), a 12-bit clock divider with an 8-bit fraction, and 8-entry TX/RX FIFOs with background autopush and autopull. Each engine has its own 32-word IMEM bank; engines 0+1 and 2+3 can pair into one 64-word engine. An engine can pull from another engine's RX FIFO, so engines can bridge to each other without the host. Shared IRQ flags and four hardware event flags (`DMA_A_DONE`, `DMA_B_DONE`, `LA_DONE`, `CRC32_OK`) coordinate engines, DMA and the host.
- **DPLL clock recovery**: an engine's divider can resync on one or both edges of an input pin. A programmable window ignores edges away from the expected phase, and a missing edge raises a carrier-loss flag. An unlocked DPLL acquires on the next edge, and only one edge is accepted per window. While the window is on, virtual input pin 14 holds the line level after the last accepted edge. On Manchester data that is the decoded bit.
- **Bitstream transform unit** (per engine): a 1–16-bit CRC with a residue-check pin; bit stuffing and destuffing (USB stuffs a 0 after six 1s); NRZ, NRZI, Manchester and differential line coding; SE0/EOP detection; and a sync-pattern matcher.
- **Memory subsystem**: two 256 × 16 SRAM macros. Bank 0 holds packets: the host mailbox, DMA-A and DMA-B each get fixed, interference-free arbiter slots. Bank 1 belongs to the logic analyzer. The DMA channels move bytes between an engine FIFO and bank 0. TX supports 8-byte chunks with commit (USB); RX stops on an end-of-frame flag. The byte-parallel CRC-32 unit (IEEE 802.3 by default) appends the FCS to a DMA-A transmission or checks the residue of a DMA-B reception and raises `CRC32_OK`. The RLE logic analyzer samples the pads into bank 1 while armed (one word per change, extension words for long gaps; pattern or flag trigger; post-trigger count), with no host traffic.
- **Safety**: every output is registered and every input synchronized. Per-pin open-drain mode (`OD_MASK`) can never drive a bus high, and output inversion is per pin. A stopped, restarted or paired-away engine releases its pads. Reset clears every pad enable.

### Firmware (`firmware/*.pasm`)

| Program | Words | What it does |
|---|---|---|
| `uart_tx`, `uart_rx` | 6, 8 | 8N1 UART |
| `spi_master` | 14 | SPI master, modes 0–3 |
| `i2c_master` | 21 | I²C master, open drain, clock stretching |
| `ps2_rx` | 21 | PS/2 keyboard receiver |
| `usb_ls_tx` | 23 | Low-speed USB packet transmitter |
| `usb_ls_device` | 2 × 64 | Low-speed USB device SIE: enumerates on its own, SETUP ring and descriptor chunks via DMA |
| `eth_10baset_tx` | 17 | 10BASE-T Manchester transmitter fed by the host FIFO |
| `eth_10baset_trx` | 32 + 11 | 10BASE-T transceiver: link pulses, TX from SRAM with hardware FCS, DPLL RX into SRAM with hardware CRC-32 check |
| `bridge_sniffer` | 18 | host-free bridge + timestamped edge sniffer |

**10BASE-T transceiver** (`eth_10baset_trx`, uio0 = TD, uio1 = RD): at 40 MHz a 10 Mb/s bit is 4 clocks. The TX engine (SM0, 32 words) sends link pulses (100 ns, every 16 ms by default). On a start flag it sends the preamble and SFD, then streams the frame from bank 0 through DMA-A. The CRC-32 unit appends the FCS, then TX holds the 300 ns TP_IDL, all with exact 50 ns half bits and no gaps. The RX engine (SM1, 11 words) recovers the clock with the DPLL and finds the SFD. It shifts one decoded bit per tick into the autopush FIFO, and DMA-B stores the frame in bank 0 while the CRC-32 unit checks it. Carrier loss ends the frame. `tools/rp2350_driver.py` (`Eth10BaseTTrx`) adds ARP and ICMP echo replies and decodes the logic analyzer captures.

## How to test

1. On the demo board, wire the RP2350's SPI (mode 0, `SCK` ≤ `clk`/6) to `ui_in[0]` = `CS_N`, `ui_in[1]` = `SCK`, `ui_in[2]` = `MOSI`, `uo_out[0]` = `MISO`. Set `clk` to 40 MHz.
2. Copy `tools/rp2350_driver.py` and `tools/isa_constants.py` to the RP2350. Read `VERSION` (`0x09`): expect `0x5044`. Read `CAPABILITY` (`0x0A`): expect `0x24FF`.
3. Assemble a program (`python tools/asm.py firmware/<name>.pasm`), load it with `ProtoCoreDriver.upload()`, configure the engine, and set `CTRL`. The USB device and the 10BASE-T transceiver have ready-made start plans (`usb_start_plan`, `eth_start_plan`), plus the `UsbLsDevice` and `Eth10BaseTTrx` classes.
4. Run the verification locally:
   - `pytest -v tests_py/`: assembler, ISS protocol tests and the RP2350 driver helpers.
   - `cd test && make`: the cocotb suite (12 tests, RTL or `GATES=yes`). Every rising edge is checked for X/Z and compared with `ProtoCoreISS` in lockstep. It covers UART, SPI, I²C, PS/2, USB TX, LS USB device enumeration, 10BASE-T TX/RX with ARP, DMA/CRC-32/logic analyzer, and a random differential soak.
   - `bash formal/run_formal.sh`: SymbiYosys proofs (induction, BMC, cover).
   - `python tools/mutate.py`: RTL fault-injection audit (12 mutants).

## External hardware

- Tiny Tapeout demo board: the RP2350 provides `clk`, `rst_n` and the host SPI.
- Open-drain protocols (I²C, PS/2): pull-up resistors (for example 4.7 kΩ to 3.3 V) on the chosen `uio` pins.
- Low-speed USB: D− on uio0 and D+ on uio1 through 27 Ω series resistors, and a 1.5 kΩ pull-up from D− to 3.3 V.
- 10BASE-T: a line driver for TD (uio0, enabled while the pad drives) and a squelched line receiver for RD (uio1, low while idle), with the usual 10BASE-T magnetics (for example a Pmod with an RJ45 MagJack). The pins carry logic-level Manchester at 10 Mb/s.
