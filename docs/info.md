## How it works

ProtoCore v2 is a programmable I/O chip for Tiny Tapeout IHP 130 nm CMOS5L. The design occupies 8 × 4 tiles and targets 40 MHz. A host loads programs over SPI. Four state machines (SM0–SM3) then run independently on a common clock.

### Host and pins

The host port uses SPI mode 0, MSB first. Each transfer starts with a write bit and a seven-bit register address, followed by 16 bits of data. Keep chip select low to transfer more words at the same address. Burst transfers can load instructions, feed FIFOs or access SRAM. The chip synchronizes the SPI inputs to its own clock.

All eight bidirectional pins remain available for protocols. Programs can also sample five dedicated inputs and drive seven dedicated outputs. Each output has one owner. Another engine can observe the registered output internally without a jumper.

Reset disables all bidirectional drivers. Stopping an engine or pairing it away releases its bidirectional pins. In open-drain mode a pin can pull low or release the line. An external resistor pulls it high.

### Programs and timing

Each engine has 32 words of 16-bit instruction memory and separate eight-byte transmit and receive FIFOs. Pair SM0 with SM1 or SM2 with SM3 to run a 64-word program. The second engine in a pair gives up independent execution.

A program can wait for an edge, time out using register Y, shift bits, branch, signal another engine or change pin direction. A side-set field changes a pin during another instruction. A delay field holds the result for extra ticks. Hardware loops wrap between two program addresses without a jump.

Each engine divides the chip clock independently with a 12-bit integer and an 8-bit fraction. For example, at 40 MHz a divider of five gives eight ticks per bit at 1 Mb/s. Clock recovery can resynchronize on selected edges, reject edges outside a phase window and flag a missing edge.

Programs can use hardware for NRZI, Manchester and differential signaling, bit stuffing, sync detection and CRCs from 1 to 16 bits. For low-speed USB, the link program handles bit timing and the second pair handles packet decisions. The host services SETUP requests and sets the device address.

### Moving and observing data

An engine can pull bytes directly from another engine’s receive FIFO. In the bridge demo, SM0 receives UART bytes, SM1 sends them over SPI and SM2 records the low byte of the timestamp at each MOSI edge, starting with a falling edge. DMA-B copies the timestamps to SRAM.

Two 256 × 16 SRAM banks hold 512 bytes each. Bank 0 gives the host and two DMA channels separate access slots. DMA-A can transmit eight-byte chunks and repeat a chunk until acknowledged. A shared CRC-32 unit can append a frame check sequence (FCS) on transmit or verify it on receive.

Bank 1 stores run-length encoded logic analyzer samples. A pin pattern or flag can trigger capture. The analyzer records changes and extends long intervals with extra words. Programs can coordinate through shared flags for DMA completion, capture completion and CRC status.

### Firmware

The programs in `firmware/` use the same instruction set. Counts are in 16-bit words.

| Program | Words | Function |
|:--------------------|-----:|:------------------------------|
| `uart_tx`, `uart_rx` | 6, 8 | UART, 8N1 |
| `spi_master` | 14 | Modes 0–3, external chip select |
| `i2c_master` | 21 | Open-drain writes, ACK sampling and clock stretching |
| `i2c_transfer` | 29 | I²C writes, reads and repeated starts at up to 400 kHz |
| `ps2_rx` | 21 | Keyboard input with parity check |
| `bridge_sniffer` | 18 | UART forwarding and edge timestamps |
| `usb_ls_tx` | 23 | Low-speed USB packet transmission |
| `usb_ls_device` | 2 × 64 | USB link and packet handling |
| `eth_10baset_tx` | 17 | Manchester output from the host FIFO |
| `eth_10baset_trx` | 2 × 32 | Transmit and fallback receive programs |
| `can` | 64 + 7 + 32 | CAN 2.0A/B node: arbitration, ACK, CRC-15 |

### 10BASE-T transceiver

At 10 Mb/s each bit spans four chip clocks. The driver loads both programs. SM0 generates link pulses and transmits on `uio0`. The receive program is a fallback for older FPGA images. A dedicated Manchester receiver on `uio1` uses the previous midpoint and up to four following bit cells to distinguish data transitions from bit boundaries. It checks the frame delimiter, length and CRC-32. Jitter and drift can still cause losses.

The half-duplex driver reserves bank 0 and CRC-32 while receiving. Frames occupy whole 64-byte blocks. The queue fits eight 64-byte frames or two 256-byte frames, including FCS. This absorbs short bursts. Sustained reception depends on how fast the host drains the queue. Check each frame’s validity before use. See `docs/ethernet.md` for filtering, counters and buffer reuse.

## How to test

Select the project, start the 40 MHz clock and pulse `rst_n` low across a rising edge. Reload the program after power loss or project deselection. Leave `uio0` free for the UART output.

Connect the RP2350 host to `ui_in[0]` (active-low chip select), `ui_in[1]` (SCK), `ui_in[2]` (MOSI) and `uo_out[0]` (MISO). Configure a MicroPython SPI object named `spi` for mode 0, MSB first at 4 MHz. Use an output pin named `cs`, initially high. The driver recommends at least three chip clocks per half SCK period.

Copy `rp2350_driver.py`, `isa_constants.py` and `bench_firmware.py` from `tools/` to the RP2350. Run this example after reset.

```python
from rp2350_driver import ProtoCoreDriver
from bench_firmware import program

d = ProtoCoreDriver(spi, cs)
assert d.read_reg(0x09) == 0x5044  # VERSION
assert d.read_reg(0x0A) == 0x24FF  # CAPABILITY

p = program("uart_tx")
d.upload(p.words, origin=p.origin, bank=0)
d.configure(0, p.wrap_bot, p.wrap_top,
            clkdiv=5, out_right=True)
d.enable(0, restart=True)
sent = d.put(0, 0x55)
assert sent
```

Probe `uio0` with a logic analyzer set to 1 Mb/s, 8N1. Expect idle high, a low start bit, alternating data bits beginning with one, then a high stop bit. Each bit lasts 1 µs. The decoded byte is `0x55`.

For a single program, run `python tools/asm.py firmware/uart_tx.pasm` to inspect the instructions. For files with multiple programs, use `python tools/gen_bench_firmware.py` to rebuild the board images. The driver provides `UsbLsDevice`, `Eth10BaseTTrx` and `CanController` for these multi-program images. The repository README includes a hardware-free example and verification instructions.

## External hardware

- **Host** — The Tiny Tapeout demo board supplies the clock, reset and host SPI through its RP2350.
- **I²C and PS/2** — Use pull-ups on the selected pins, for example 4.7 kΩ to 3.3 V.
- **Low-speed USB** — The example uses D− on `uio0` and D+ on `uio1`, each through 27 Ω, with a 1.5 kΩ pull-up from D− to 3.3 V. Physical PC enumeration remains unverified.
- **CAN** — Connect a 3.3 V transceiver with TXD on `uio0` and RXD on `uio1`. The FPGA bench tested it at logic level against can2040, not through a transceiver. See `docs/can.md`.
- **10BASE-T** — The pins carry logic-level Manchester signals. Twisted pair requires a line driver enabled while `uio0` drives, a receiver that holds `uio1` low at idle and suitable magnetics. A MagJack alone lacks the driver and receiver. Modules exposing only SPI, MII or RMII cannot connect directly. Cable operation remains unverified.
