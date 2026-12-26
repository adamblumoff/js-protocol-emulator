# ProtoCore v2 tapeout record

**The official Tiny Tapeout build passed with electrical warnings.** [Run 51812483079](https://github.com/adamblumoff/js-protocol-emulator/actions/runs/51812483079) laid out the [design frozen at a0e3b29](https://github.com/adamblumoff/js-protocol-emulator/commit/a0e3b295f40d912664cd15ce931703398e568418) and met the 25 ns clock constraint at all three extracted corners. All 10 prechecks and all 14 gate tests passed. Fanout, transition and capacitance warnings remain open. The [release checklist](#release-checklist) tracks the submission separately.

## What will be fabricated

The [project definition](../info.yaml) selects `tt_um_adamblumoff_protocore`, an 8 × 4 tile design on IHP SG13CMOS5L. The 1724.16 × 710.64 µm template holds four programmable engines and two 256 × 16 SRAMs. One SRAM buffers packets. The other records pin activity so a program can capture a trace while moving data.

The [pulse example](../examples/pulse.pasm) needs eight instructions on one engine. The [bridge](../firmware/bridge_sniffer.pasm) runs three engines concurrently. The [USB device](../firmware/usb_ls_device.pasm) instead pairs the engines to run two 64-word programs. All three use the same [instruction set](ISA.md) and [timing rules](../spec/semantics.md).

The ASIC reads instructions combinationally and samples Manchester input on rising edges. The optional [Tang experiments](../fpga/tang25k/README.md) use block RAM for instructions and both clock edges for sampling. Their timing margins and extra trace recorder apply only to the FPGA. The ASIC build leaves `PC_FPGA_IMEM` and `PC_MRX_DDR` undefined.

## Verification approach

We checked the design at four levels. Each answers a different question.

1. **Do the pins implement the protocol?** The [cocotb harness](../test/test.py) configures the chip over SPI and feeds the same inputs to the [Python simulator](../tools/iss.py). On every clock after reset it compares output values and output enables and rejects unknown or floating values. Independent monitors decode the wires to catch mistakes shared by both implementations. For example, the UART bridge test decodes each forwarded byte and checks the sniffer’s timestamps against observed output edges.
2. **What happens at the boundaries?** The [formal tasks](../formal/) check FIFO ordering, stalled engines, bit transforms, CRC, memory arbitration, DMA restart and pad safety. Cover traces exercise cases such as a simultaneous pop and push on a full FIFO. Bounded checks establish behavior only to their specified depth. The [mutation report](../formal/mutation_report.json) records fault injection on the revision it names.
3. **Can we reproduce a board failure?** A Pico 2 and Tang Primer 25K exposed ambiguous Manchester transitions. The [replay test](../tests_py/test_bench_suite.py) feeds [five captured inputs](../tests_py/data/ethernet_140mhz.txt) through the simulator and FPGA RTL. The default sampler rejects all five. With `prefer_early=True` it recovers the expected bytes and valid checksums on all five. Other clock patterns can favor the default, so the option stays off. The [capture notes](captures/README.md) distinguish these experiments from the archived DL16 traces.
4. **Did implementation preserve behavior and meet timing?** We repeated the directed tests on the routed netlist using PDK cell models and a functional SRAM model. This zero-delay simulation checks logic and integration. Static timing analysis uses extracted wire delays and cell libraries to check setup and hold.

At the freeze, the local run passed 140 Python and toolchain tests, 16 formal tasks and the same 11 directed tests at RTL and gate level, with no skips in either directed run. CAN and I²C register tests have been added since. On the official build’s netlist, all 13 directed tests and the randomized lockstep test passed. Generated ISA and firmware files matched their sources. The [reproduction commands](../README.md#verification) exclude soak tests and the randomized SRAM comparison.

**Limits of the evidence.** The board runs used FPGA hardware. USB enumeration was simulated and the bench used a Pico host. Enumeration on a physical PC, Ethernet over twisted pair, analog margins and sustained lossless reception remain unverified.

## Why the first layout failed

The [first layout at 1a0f9c9](https://github.com/adamblumoff/js-protocol-emulator/commit/1a0f9c9d4084b3cfc56ee39b62cb36d17375fd91) passed all 11 directed gate tests and all 10 prechecks. Extracted timing still found 65 failing paths from `reg_wr_en` to the SM2 transmit FIFO at the slow corner. Worst setup slack was −1.799 ns.

Planning underestimated the capacitance of long wires. We used the first layout’s extracted wires to set the Metal2–Metal4 planning estimate to 0.190 fF/µm. Only `LAYERS_RC` changed in the resolved [configuration](../src/config.json). The RTL, 25 ns clock target, margins, extraction rules and checks stayed the same.

## Revised layout results

These results come from [run 51812483079](https://github.com/adamblumoff/js-protocol-emulator/actions/runs/51812483079), built with the Tiny Tapeout `ttihp27a` flow and LibreLane 3.1.0. Earlier builds used 3.1.0rc1, which places the same inputs differently. The table gives the worst slack after routing and parasitic extraction. Positive values indicate remaining time under the model.

| Corner | Voltage | Temperature | Setup slack | Hold slack |
|---|---:|---:|---:|---:|
| Fast | 1.32 V | −40 °C | +16.203 ns | +0.065 ns |
| Typical | 1.20 V | 25 °C | +14.214 ns | +0.231 ns |
| Slow | 1.08 V | 125 °C | +8.775 ns | +0.530 ns |

**Electrical warnings.** One SM1 transmit FIFO register drives 0.311 pF against a 0.300 pF library limit, at every corner. Six nets exceed the library fanout limit of eight, with 9–12 loads. One net exceeds the transition limit at the slow corner, at 2.667 ns against 2.507 ns. Every constrained path still has positive modeled slack, but these loads and transitions exceed the characterized range. The flow treats these warnings as nonfatal. No waiver was applied.

**Routing and power.** Global routing finished with zero overflow. Detailed routing reported zero DRC errors and zero antenna violations. Magic found no illegal overlaps and LVS matched. The [Metal4 stripe extension](../librelane_plugin_sram_pdn.py) connected both SRAMs to the grid. The flow also reports 14,012 power-grid violations, counted before that extension runs. After it, the final check found every VPWR and VGND shape connected. Final IR analysis confirmed that each macro’s `VDD!` and `VDDARRAY!` connect to VPWR and `VSS!` to VGND. Worst modeled drops were 0.182 mV on VPWR and 0.198 mV on VGND.

**Artifact checks.** The 10 prechecks included KLayout SG13CMOS5L DRC, pin placement, boundary, layer and Verilog syntax checks. The GDS, LEF and netlist used for verification matched the final routed artifacts byte for byte. From the repository root, `sha256sum --check docs/asic-inputs.sha256` verifies the [19 build inputs](asic-inputs.sha256). Only `src/config.json` changed among those inputs between layouts.

## AI assistance

AI tools helped write RTL, firmware, tests and documentation, analyze captured failures and run the physical flow. We used independent protocol decoders, formal properties, board measurements and extracted timing to check results that a simulator and RTL could both get wrong.

## Release checklist

The feature set is frozen. Reopen the design only for a reproducible defect, signoff failure or shuttle requirement. Any changed build input needs a reviewed manifest update and fresh layout evidence.

- [ ] Confirm the [official Tiny Tapeout workflow](../.github/workflows/gds.yaml) on the submission revision. Archive the run URL, commit, tool versions, timing reports, GDS, LEF, netlist and precheck report together.
- [ ] Check that the public repository includes the sources, examples, tests, captures and verification write-up. Submit its link by **18 January 2027, 23:59 AoE** under the [competition rules](https://blog.janestreet.com/protocol-emulator-asic-competition/#submission-and-judging).
