# ProtoCore 10BASE-T driver

The [datasheet](info.md#10base-t-transceiver) describes the logic-level interface. This guide covers the MicroPython `Eth10BaseTTrx` driver and the fallback for older FPGA images.

## Why the receiver has a queue

At 40 MHz a 10 Mb/s bit spans four clocks. Fixed sampling phases can drift off the midpoint during a long frame. The original firmware also stopped after one frame while the host read it over SPI. At 4 MHz, even the raw transfer of 64 bytes takes 128 µs. The next preamble can start just 9.6 µs after the FCS.

`Eth10BaseTTrx.start()` uses SM0 for link pulses and transmit on `uio0` (TD). The [Manchester receiver](../src/manchester_rx.v) samples `uio1` (RD, squelched low at idle). It uses the previous midpoint and up to four following bit cells to distinguish midpoint transitions from boundaries, adjusting the sample by at most one clock per bit. It searches for the SFD and checks the CRC-32 residue in hardware. Phase correction has finite range. Jitter and drift can still cause losses.

## Reading frames

With `MRX_HEAD[15]` set, the receiver can capture the next frame while the host reads the previous one. Bank 0 holds eight 64-byte blocks. A 65-byte frame uses two blocks and a 256-byte frame uses four.

`poll_rx()` returns `None` or removes one frame and returns `(bytes_including_fcs, valid)`. Check validity before using the bytes. Repeated `arm_rx()` calls preserve unread frames. The [Pico driver](../tools/rp2350_driver.py) swaps SRAM word order in place and releases the descriptor after the data transfer and copy succeed.

`rx_stats()` returns 16-bit wrapping counts of valid frames, invalid frames after sync and drops. The first two include filtered frames and frames lost to a full queue. Read the counters before stopping.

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

## Filtering and phase selection

Use `start(ethertype=0x0806)` to queue only frames with the outer ARP EtherType. Check `rx_filtered()` for the number intentionally excluded. This matches bytes 12–13, so a VLAN-tagged ARP frame has a different outer type. The default accepts all types. If you request a feature an older board lacks, the driver raises an error.

On the default image, `start(prefer_early=True)` biases an ambiguous pair of early transitions after a long stable phase. It was designed for a measured Pico fractional-clock pattern. Other clocks can favor the opposite choice, so this option is off by default. Neither setting bypasses CRC validation.

The [experimental Tang build](../fpga/tang25k/README.md#experimental-dual-edge-ethernet-receiver) uses both clock edges. At 10 Mb/s, a boundary transition is normally four samples after the previous midpoint and the next midpoint is eight samples away. The receiver ignores transitions less than seven samples apart. With `prefer_early=True` it also accepts a transition at six samples, exactly halfway between those cases. The queue, filter and CRC checks are shared with the default receiver.

## Switching between receive and transmit

The driver is half duplex. Reserve bank 0 and CRC-32 for receive. `stop_rx()` and `send()` discard unread frames and clear receive statistics. Wait for `tx_done()` before calling `arm_rx()` after a send. Stopping the state machines alone leaves the receiver active.

## Fixed-phase fallback

The [startup plan](../tools/rp2350_driver.py) loads the 32-word transmit and receive programs into SM0 and SM1. The queued driver leaves only SM0 running after setup. On older images or with `start(use_queue=False)`, the driver copies the receive program to SM2 and SM3 as well. SM1 and SM2 run the same code at different phases to sample RD one clock apart. SM3 detects idle and commits both copies of one frame. The driver checks SM1 with the hardware CRC and SM2 in software. Use a bounded poll and rearm after each result. The [regressions](../tests_py/test_bench_suite.py) exercise both paths through the SPI pins.
