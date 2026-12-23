# ProtoCore CAN 2.0 node

[can.pasm](../firmware/can.pasm) turns the chip into a CAN 2.0A/B node with 11 and 29-bit identifiers at up to 1 Mb/s. The program was written after the RTL was frozen. It uses all four engines and changes nothing in the design.

It has run in simulation and on the routed netlist, but not on a board. No CAN transceiver or commercial controller has been connected yet.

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

Received frames wait in a 496-byte ring, which holds about 34 full 11-bit frames. The host checks each record's length and CRC again, because an interrupted frame leaves a partial record behind.

## Limits

- The node is passive about errors. It withholds the ACK for a damaged frame and stops sending after a bit error, but never transmits an error flag and keeps no error counters. It is not a conformant ISO 11898-1 controller.
- Length codes 9 to 15 are legal in CAN and mean eight bytes. The receiver does not acknowledge or deliver such frames. A sender with no other neighbor would repeat them forever.
- There are no identifier filters. The host sees every valid frame.
- CAN FD is not supported.

## Verification

An [independent node](../test/can_node.py), written from the protocol definition, shares the bus with the chip and records every error it sees.

- The [bus tests](../tests_py/test_can.py) run the simulator. They cover arbitration between up to four stations at 1 Mb/s with ±0.5 % clock error or 250 ns of transceiver delay, recovery from line noise, and another node's SOF at every clock around our own.
- The [pin-level test](../test/test.py) loses arbitration, acknowledges the winner and then sends its own frame. It compares every clock with the simulator. It also passes on the routed netlist from the [official build of 4aad99a](https://github.com/adamblumoff/js-protocol-emulator/actions/runs/49144242950), a zero-delay check of the logic that will be fabricated.

```sh
python -m pytest -q tests_py/test_can.py
(cd test && make COCOTB_TEST_FILTER=can)
```
