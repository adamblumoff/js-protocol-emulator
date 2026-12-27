# ProtoCore CAN 2.0 node

[can.pasm](../firmware/can.pasm) turns the chip into a CAN 2.0A/B node with 11 and 29-bit identifiers at up to 1 Mb/s. The program was written after the RTL was frozen. It uses all four engines and changes nothing in the design.

It runs on the [FPGA bench](#on-the-bench) against can2040, an independent CAN implementation, at logic level. No CAN transceiver or commercial controller has been connected yet.

## What runs on the chip

| Engine | Job |
|---|---|
| SM0+SM1 | Counts the idle time, sends the frame with stuffing and CRC-15, reads every bit back for arbitration, and drives the ACK slot for received frames |
| SM2 | Samples RXD at 75 % of the bit, resynchronizes on every falling edge and removes stuffed bits |
| SM3 | Follows the header to find the end of the CRC, requests the ACK, and streams the frame to SRAM through DMA-B |

The host only loads frames and reads results. Arbitration and the ACK need no host reaction.

## Wiring

Use a CAN transceiver with 3.3 V logic levels. Connect `uio0` to TXD and `uio1` to RXD. Three outputs show the state of the node and make useful scope triggers.

| Pin | High while |
|---|---|
| `uo_out[1]` | no frame is on the bus |
| `uo_out[2]` | this node is transmitting |
| `uo_out[3]` | from SOF, and again after a good CRC |

## Host driver

`CanController` is part of the [Pico driver](../tools/rp2350_driver.py). Neither poll blocks.

```python
from rp2350_driver import ProtoCoreDriver, CanController
from bench_firmware import PROGRAM_SETS

can = CanController(ProtoCoreDriver(spi, cs), PROGRAM_SETS["can"])
can.start(500000)
can.send(0x123, b"hello")          # extended=True for a 29-bit identifier
while can.poll_tx() is None:       # True once acknowledged, False after 16 tries without
    pass
frame = can.poll_rx()              # (ident, data, extended, remote, dlc) or None
```

A frame is sent again after every lost arbitration, as CAN requires. `tx_results` counts the outcomes of the last frame. The bit rate must be 1 MHz divided by a whole number up to 25.

Received frames wait in a 512-byte ring in bank 0, which holds about 34 full 11-bit frames. The DMA channel never stops while the host keeps up. If the ring fills, the chip stops acknowledging. A sender then repeats its frame, unless another node on the bus acknowledged it. The host checks each record's length and CRC again, because an interrupted frame leaves a partial record behind.

The chip looks for a new frame at least every 26 bit times when the bus is idle.

## Limits

- The node is passive about errors. It withholds the ACK for a damaged frame and stops sending after a bit error, but never transmits an error flag and keeps no error counters. It is not a conformant ISO 11898-1 controller.
- Length codes 9 to 15 are legal in CAN and mean eight bytes. The receiver does not acknowledge or deliver such frames. A sender with no other neighbor would repeat them forever.
- There are no identifier filters. The host sees every valid frame.
- CAN FD is not supported.

## On the bench

The Tang Primer 25K ran the frozen RTL at 40 MHz. The Pico 2 was the host, the second node and the bus. [can2040](https://github.com/KevinOConnor/can2040) played the other node, and a PIO program combined both transmitters onto RXD. The usual `uio0` and `uio1` wires are enough.

| Test on 22 December 2026 | 125 kb/s | 250 kb/s | 500 kb/s | 1 Mb/s |
|---|---|---|---|---|
| Frames each way | 150 of 150 | 150 of 150 | 150 of 150 | 150 of 150 |
| Forced arbitration, chip to can2040 | 50 of 50 | 50 of 50 | 50 of 50 | 50 of 50 |
| Forced arbitration, can2040 to chip | 200 of 200 | 200 of 200 | 200 of 200 | 200 of 200 |
| Arbitration lost by chip, can2040 | 21, 29 | 23, 27 | 26, 24 | 17, 8 |

can2040 counted no parse errors and every frame arrived once and in order. The frames mix both identifier lengths, remote frames and 0 to 8 data bytes. This is a functional check. It says nothing about CAN signal levels, long cables, clock error or sustained load.

A [recording of RXD and TXD](captures/can_arbitration_250mhz.vcd) from 27 December shows this at 1 Mb/s. The chip acknowledges two frames, loses arbitration to identifier `0x2A4` at the eighth identifier bit, acknowledges the winner, then sends its own frame 2.9 ms later. The MicroPython host accounts for that delay, because it queues each retry.

The bench found a fault that the simulator had missed. The first driver stopped the receive DMA to rewind its buffer. A MicroPython host needs longer for that than the chip can buffer, so frames went unacknowledged.

To repeat it, build the [can2040 module](../tools/can_bench/Makefile), then mount the files without writing to the Pico.

```sh
make -C tools/can_bench MPY_DIR=~/micropython CAN2040_DIR=~/can2040 PICO_SDK_PATH=~/pico-sdk
mkdir -p build/can && cp tools/{isa_constants,rp2350_driver,bench_firmware,bench_suite}.py \
  tools/can_bench/canbench.py tools/can_bench/canpeer.mpy build/can
mpremote mount build/can exec "import canbench; canbench.main()"   # alternate wiring
```

The files in `tools/can_bench` are under GPL-3.0, like can2040. Nothing else depends on them.

## Verification

An [independent node](../test/can_node.py), written from the protocol definition, shares the bus with the chip and records every error it sees.

- The [bus tests](../tests_py/test_can.py) run the simulator. They cover arbitration between up to four stations at 1 Mb/s with ±0.5 % clock error or 250 ns of transceiver delay, recovery from line noise, a full receive ring, and another node's SOF at every clock around our own.
- The [pin-level test](../test/test.py) loses arbitration, acknowledges the winner and then sends its own frame. It compares every clock with the simulator. It also passes on the routed netlist from the [official build](https://github.com/adamblumoff/js-protocol-emulator/actions/runs/51997985793), a zero-delay check of the logic that will be fabricated.

```sh
python -m pytest -q tests_py/test_can.py
(cd test && make COCOTB_TEST_FILTER=can)
```
