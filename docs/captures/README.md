# ProtoCore v2 logic analyzer captures

These eight VCDs came from the December 2026 Tang Primer 25K and Pico 2 bench. The ALIENTEK DL16 sampled two 3.3 V logic signals at 250 MHz, one sample every 4 ns. The original exporter stamped every file with the same date. The headers do not establish the exact time of each run. The files predate the dual-window Ethernet driver, PIO UART receiver and stricter USB checks.

## Replay the measurements

```sh
python tools/check_captures.py
python -m pytest -q tests_py/test_captures.py
```

The [decoder](../../tools/check_captures.py) uses only the Python standard library. It samples VCD edges directly, without importing the simulator, board driver or firmware. The [tests](../../tests_py/test_captures.py) compare the decoded transfers with the bench inputs. Open any VCD in a waveform viewer to inspect the edges.

| Trace | CH0 / CH1 | What is visible |
|---|---|---|
| [UART](stage2_uart_250mhz.vcd) | TX / RX | Both sides send `ProtoCor` at 1 Mb/s, 8N1. The FPGA sends individual bytes with gaps of roughly 310 µs. The trace covers only the first eight bytes. |
| [SPI](stage2_spi_250mhz.vcd) | SCK / MOSI | Median rising-edge interval 1.6 µs, or 625 kHz. MISO is outside this capture. |
| [Bridge](stage2_bridge_250mhz.vcd) | MISO / SCK | Median rising-edge interval 400 ns, or 2.5 MHz. The probes moved for this run. |
| [I²C](stage2_i2c_250mhz.vcd) | SCL / SDA | Address `0x52` first gets a NACK. The next write gets ACKs for address byte `a4` and payload `35 c7 01`. |
| [PS/2](stage2_ps2_250mhz.vcd) | CLK / DATA | Six scan codes. The first `5a` has bad parity, the second has good parity. |
| [USB LS](stage4_usb_ls_250mhz.vcd) | D+ / D− | SETUP, DATA0, ACK, IN, DATA1, IN, repeated DATA1, ACK, IN, DATA0. This window ends during the descriptor transfer. |
| [Ethernet ARP](stage4_eth_10baset_arp_250mhz.vcd) | RD / TD | A 64-byte request and 64-byte reply, including wire-order FCS `a875d21c` and `4a5eafca`. The decoder checks Manchester pairs, preamble, SFD, EtherType and CRC-32. |
| [Link pulses](stage4_eth_nlp_250mhz.vcd) | RD / TD | Median period 16.000208 ms. The released line decays through a pull-down. Its observed high time includes that decay and cannot establish the active drive width. |

## Interpreting earlier measurements

- The old SPI sweep divided 10 MHz by the divider. `spi_master.pasm` takes four ticks per half-cycle, so the rates at dividers 16, 8, 4, 2 and 1 are **312.5 kHz, 625 kHz, 1.25 MHz, 2.5 MHz and 5 MHz**. Only dividers 8 and 2 have independent clock traces here.
- The earlier hardware UART receive path sometimes reported zero bytes on the Pico. The TX waveform rules out a silent FPGA for this capture. It cannot establish a particular pin-mux or UART fault. Stage 2 now samples that wire with PIO and exercises each direction separately.
- Two earlier Ethernet runs received 947 and 960 intact frames out of 1,000. The latter classified 40 length failures before checking CRC. Those summaries do not show that CRC caught every error. The archived ARP exchange is one success. It cannot establish a loss rate or prove that every loss had the same cause.
- The previous USB clock experiment used five trials per setting. The reported −2.5% to +4.5% range was exploratory. Neither that experiment nor this Pico-host trace establishes compliance or interoperability with a Linux host.

## December 11 follow-up on the Dell

These results are from a separate Tang 25K and Pico 2 run with alternate pins. The eight archived VCDs above remain unchanged.

- The Pico and FPGA exchanged the full 29-byte UART message in each direction. The DL16 independently decoded both transfers. All four SPI modes passed at each of the five dividers. The DL16 measured a 200 ns SCK period at divider 1.
- A 40 MHz Pico PIO stimulus stretched Manchester half-cell 162 from 50 to 75 ns. This recreates the sampled slip in the +100 ppm simulation, without changing the oscillator frequency. SM1 returned six bytes. SM2 recovered the exact 64-byte request with a valid FCS. The driver rejected a corrupted FCS, then accepted a clean request on SM1 after rearming. This functional check does not measure packet loss.
- The DL16 independently verified both ARP frames and measured about 16.0002 ms between link pulses. The [active-fall diagnostic](../../fpga/tang25k/README.md) measured 100 ns on the Pico. The released line stayed above the DL16 threshold for about 1.47 µs in total.

### Ethernet receiver stress test

On the same logic-level bench, the dual-window receiver delivered 36,831 of 40,000 valid frames intact. The [fixed-phase receiver](../ethernet.md#fixed-phase-fallback) delivered all 30,000 rotating ARP requests and all 10,000 mixed frames (1,000 per length at 64, 65, 96, 127, 128, 129, 192, 240, 255 and 256 bytes including FCS). The second sample phase recovered 97 of the 40,000. A separate sweep received every length from 64 to 256 bytes and rejected an oversized frame with a valid 256-byte prefix.

The host rearmed between frames. This measures isolated reception at 10 Mb/s on the pins. It does not establish sustained throughput or twisted-pair performance. In separate trials, all 500 bad FCS inputs were rejected and all 500 good controls passed. Stretching half-cell 162 by 25 ns still caused 5 misses in 512 trials, down from 43. The [regression](../../tests_py/test_bench_suite.py) replays the first 254 transition intervals of an earlier failure with a modeled tail.

A separate drift experiment rounded a −100 ppm target period to 8.33 ns Pico ticks. The 256-byte case lost 31 of 256 frames. Changing when the generator rounded each edge moved the cumulative advance from three ticks to two and eliminated misses in that trial. This shows sensitivity to accumulated timing error. A calibrated source is needed to measure oscillator tolerance.

### Queued Manchester receiver

The [new receiver](../info.md#10base-t-transceiver) ran on the 40 MHz Tang Primer 25K with a Pico 2 driving RD at logic level. Adding the queue cost 436 LUT4s and 216 flip-flops in that build, with no increase in block RAM. See the [rising-edge reference image](../../fpga/tang25k/README.md#rising-edge-reference-image) for FPGA resource use. The archived VCDs above predate this build.

- All 40,000 isolated frames in the same workload matched byte for byte. All 193 sizes from 64 through 256 bytes passed. Both out-of-range sizes and the oversized input with a valid prefix were rejected. All 500 good and 500 corrupted FCS controls were classified correctly.
- At a 9.6 µs gap the fixed-phase driver delivered the first frame alone in each of 12 trials per burst type. The hardware queue delivered every frame in order in 112 trials each of two 64-byte frames, two 256-byte frames and eight 64-byte frames. The [regression](../../tests_py/test_bench_suite.py) also exercises wrap, queue exhaustion and concurrent reads.
- A longer burst can fill the queue even as the host drains it. At 4 MHz SPI, 20 bursts of 256 short frames yielded 340 delivered and 4,780 dropped. For 20 bursts of 128 long frames, 200 were delivered and 2,360 dropped. The hardware counted all 7,680 as valid. The host checked every delivered frame, including those left in the queue at the end.
- Ten Pico clock and fractional-divider combinations gave 2,558 exact matches out of 2,560, up from 2,449. Both misses were at 140.4 MHz with divider 1797/256. The rounded ±100 ppm experiment passed 1,536/1,536 including nominal controls. Changing the rounding phase in a separate −100 ppm sweep gave 2,296/2,304. Stretching half-cell 162 by 25 ns lost 1/512. These tests mix variation in the average rate with edge jitter.

A follow-up at 140.4 MHz delivered 4,059 of 4,096 frames. The host saw 36 altered frames with a failed validity check and one missing result. The hardware counted 37 bad frames and one drop. This is still a failing clock profile.

At nominal frequency, each continuous test replayed a 32 KiB Pico DMA ring for 2.097 seconds. Most gaps were 9.6 µs. The ring added 3.2 µs every 195 short frames or 80 µs every 59 long frames. With two runs per size the hardware counted 62,400 short and 18,880 long frames as valid. The MicroPython driver retrieved 1,472 and 821 respectively including the final drain. An experimental preallocated SPI loop compared raw word order and retrieved 5,627 and 2,972 in separate runs of the same size. Every remaining frame was accounted for by the drop counter. Use this interface for bounded bursts or selective capture. Even ideal 4 MHz SPI falls short of the offered 7.62 and 9.28 Mb/s of frame data.

## Frozen design, 27 December

The image was rebuilt from the frozen RTL and routed at 41.05 MHz. Every check passed on it: UART 2 of 2, SPI 4 of 4, I²C 3 of 3, PS/2 1 of 1, USB 11 of 11 and Ethernet ARP 5 of 5. The [CAN recording](can_arbitration_250mhz.vcd) is from the same session. The eight traces above were not replaced.

USB first failed 2 checks. The DL16 showed complete replies with valid CRCs. The Pico needs about 0.4 ms to inspect each word it receives, and its 3 ms limit ended before the last one. The limit is now 10 ms.

## Take another capture

Use the [board wiring guide](../../fpga/tang25k/README.md) and a common ground. The historical setup used `--alt-pins`. Connect DL16 CH0 to GP17 (`uio1`) and CH1 to GP16 (`uio0`). For the bridge alone, move CH0 to GP19 (`uio3`) and CH1 to GP18 (`uio2`). These probe assignments differ from the general-purpose channel numbering in the board guide.

Install libusb, give the current user access to the analyzer and Pico, and select the Pico serial device. Run from the repository root.

```sh
python -m pip install numpy pyusb mpremote
python tools/dl16/dl16_capture.py --probe
tools/deploy_pico2.sh --port /dev/ttyACM0
python tools/dl16/bench_capture.py uart --alt-pins --port /dev/ttyACM0 --out captures
```

The runner arms the analyzer and starts the named Pico check. Other choices are `spi`, `i2c`, `ps2`, `bridge`, `usb_ls`, `eth_10baset_arp` and `eth_nlp`. It refuses to overwrite a VCD and returns failure if the Pico check fails. For default wiring omit `--alt-pins` and use GP9/GP8 or GP11/GP10 for the bridge. The `eth_nlp` option starts the idle transceiver without the width diagnostic used by the regular stage 4 check. Verify its pulse period from the VCD.

`python tools/check_captures.py captures` expects all eight filenames and the archived transfer shapes. For a different trigger or a longer run, inspect the individual signals first. The portable runner was verified on hardware for both Ethernet captures.

The optional standalone [DL16 utilities](../../tools/dl16/) use the protocol from [ALIENTEK ATK-Logic](https://github.com/alientek-openedv/atk-logic) and are distributed separately under [GPL-3.0](../../tools/dl16/COPYING). The chip, Pico firmware and offline decoder have no dependency on those utilities.
