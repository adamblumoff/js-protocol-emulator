## How it works

**ProtoCore v2** (`tt_um_adamblumoff_protocore`) is a reprogrammable protocol emulator for Tiny Tapeout IHP 130 nm CMOS5L (`8x4` tiles, 40 MHz). A fixed SPI port loads and controls four PIO-style pin engines. The engines (`SM0`–`SM3`) run small programs, backed by two hardened IHP SRAM banks, two FIFO↔SRAM DMA channels, a CRC-32 unit and an RLE logic analyzer. `VERSION` reads `0x5044` and `CAPABILITY` reads `0x24FF`. `spec/semantics.md` defines every clock of behaviour; the Python golden model (`tools/iss.py`) matches the RTL cycle for cycle.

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
| `usb_ls_device` | 2 × 64 | Low-speed USB device SIE with a SETUP ring and DMA descriptor chunks. The host driver services requests and sets the address. |
| `eth_10baset_tx` | 17 | 10BASE-T Manchester transmitter fed by the host FIFO |
| `eth_10baset_trx` | 32 (4 × 32 on older images) | SM0 transmits with hardware FCS. The Manchester receiver queues frames in bank 0. |
| `bridge_sniffer` | 18 | host-free bridge + timestamped edge sniffer |

### 10BASE-T transceiver

At 40 MHz a 10 Mb/s bit spans four clocks. Fixed sampling phases can drift off the midpoint during a long frame. The original firmware also parked after one frame while the host read it over SPI. At 4 MHz, even the raw transfer of 64 bytes takes 128 µs. The next preamble can start just 9.6 µs after the FCS.

`Eth10BaseTTrx.start()` uses SM0 for link pulses and transmit on `uio0` (TD). The [Manchester receiver](../src/manchester_rx.v) samples `uio1` (RD, squelched low at idle). It uses the previous midpoint and up to four following bit cells to distinguish midpoint transitions from boundaries, adjusting the sample by at most one clock per bit. It searches for the SFD and checks the CRC-32 residue in hardware. Phase correction has finite range. Jitter and drift can still cause losses.

On images with `MRX_HEAD[15]` set, capture continues while the host reads. Bank 0 holds eight 64-byte blocks. A 65-byte frame uses two blocks and a 256-byte frame uses four. `poll_rx()` returns `None` or removes one frame and returns `(bytes_including_fcs, valid)`. Check validity before using the bytes. Repeated `arm_rx()` calls preserve unread frames. `rx_stats()` returns 16-bit wrapping counts of valid frames, invalid frames after sync and drops. The first two include filtered frames and frames lost to a full queue. Read the counters before stopping.

For sustained traffic on a queue-capable image, allocate a `bytearray` once and use
`poll_rx_into()`. It returns `None` when empty, the positive byte count for a valid
frame, or the negative byte count for an invalid frame. Both counts include the
FCS. A short buffer raises `ValueError` and leaves the frame queued. The SPI driver
caches transfer views on first use of each rounded word count. Subsequent reads
of those sizes avoid allocating a frame or result tuple.

```python
buf = bytearray(256)
while running():
    n = trx.poll_rx_into(buf)
    if n is not None and n > 0:
        process_frame(buf, n)  # Consume the first n bytes before reusing buf.
```

Only the first `abs(n)` bytes are updated. Use `poll_rx()` when the application
needs an immutable frame to keep after the next read. Buffer reuse reduces
garbage collection pauses. It cannot compensate for a sustained input rate
above the host's SPI throughput.

Use `start(ethertype=0x0806)` to queue only frames with the outer ARP EtherType. Check `rx_filtered()` for the number intentionally excluded. This matches bytes 12–13, so a VLAN-tagged ARP frame has a different outer type. The default accepts all types. If you request a feature an older board lacks, the driver raises an error.

On the default image, `start(prefer_early=True)` biases an ambiguous pair of early transitions after a long stable phase. It was designed for a measured Pico fractional-clock pattern. Other clocks can favor the opposite choice, so this option is off by default. Neither setting bypasses CRC validation.

The [experimental Tang build](../fpga/tang25k/README.md#experimental-dual-edge-ethernet-receiver) uses both clock edges. At 10 Mb/s, a boundary transition is normally four samples after the previous midpoint and the next midpoint is eight samples away. The receiver ignores transitions less than seven samples apart. With `prefer_early=True` it also accepts a transition at six samples, exactly halfway between those cases. The queue, filter and CRC checks are shared with the default receiver.

The Pico driver reuses SPI commands and buffers for same-size reads. It swaps SRAM word order in place and returns an independent byte string. It releases the descriptor after the data transfer and copy succeed.

The driver is half duplex. Reserve bank 0 and CRC-32 for receive. `stop_rx()` and `send()` discard unread frames and clear receive statistics. Wait for `tx_done()` before calling `arm_rx()` after a send. Stopping the state machines alone leaves the receiver active.

Older images and `start(use_queue=False)` use SM1 and SM2 to sample RD one clock apart. SM3 detects idle and commits both copies of one frame. The driver checks SM1 with the hardware CRC and SM2 in software. Use a bounded poll and rearm after each result. The [regressions](../tests_py/test_bench_suite.py) exercise both paths through the SPI pins.

## How to test

1. On the demo board, wire the RP2350's SPI (mode 0, `SCK` ≤ `clk`/6) to `ui_in[0]` = `CS_N`, `ui_in[1]` = `SCK`, `ui_in[2]` = `MOSI`, `uo_out[0]` = `MISO`. Set `clk` to 40 MHz.
2. Copy `tools/rp2350_driver.py` and `tools/isa_constants.py` to the RP2350. Read `VERSION` (`0x09`): expect `0x5044`. Read `CAPABILITY` (`0x0A`): expect `0x24FF`.
3. Assemble a program (`python tools/asm.py firmware/<name>.pasm`), load it with `ProtoCoreDriver.upload()`, configure the engine, and set `CTRL`. The USB device and the 10BASE-T transceiver have ready-made start plans (`usb_start_plan`, `eth_start_plan`), plus the `UsbLsDevice` and `Eth10BaseTTrx` classes.
4. Follow the [verification instructions](../README.md#verification) for the assembler, simulator, cocotb, MicroPython and formal checks. The [mutation report](../formal/mutation_report.json) records 20 injected faults. The [board captures](captures/README.md) document the Pico-host USB transactions and logic-level Ethernet tests. Linux USB enumeration remains unverified.

## External hardware

- Tiny Tapeout demo board: the RP2350 provides `clk`, `rst_n` and the host SPI.
- Open-drain protocols (I²C, PS/2): pull-up resistors (for example 4.7 kΩ to 3.3 V) on the chosen `uio` pins.
- Low-speed USB: D− on uio0 and D+ on uio1 through 27 Ω series resistors, and a 1.5 kΩ pull-up from D− to 3.3 V.
- 10BASE-T requires a line driver for TD (uio0, enabled while the pad drives), a squelched line receiver for RD (uio1, low while idle) and suitable magnetics. The pins carry raw logic-level Manchester at 10 Mb/s. A MagJack alone lacks the driver and receiver. Modules that expose only SPI, MII or RMII cannot connect directly.
