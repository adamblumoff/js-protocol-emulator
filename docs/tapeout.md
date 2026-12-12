# ProtoCore v2 tapeout record

**Feature freeze · 12 December 2026 · Physical signoff pending**

The candidate is the design identified by [these SHA-256 hashes](asic-inputs.sha256). From the repository root, run `sha256sum --check docs/asic-inputs.sha256`. This covers the project description, RTL, generated ISA header, SRAM abstract, layout configuration and power scripts. CI checks the same list. A matching digest identifies the inputs only.

Reopen the design for a reproducible functional defect, a physical signoff failure or a shuttle requirement. Record the failing case, make the smallest correction and rerun the affected checks. Any change to a build input requires a reviewed manifest update and fresh layout evidence. Additional protocols, optional FPGA experiments and throughput tuning can wait until after submission.

## What will be fabricated

The [project definition](../info.yaml) selects `tt_um_adamblumoff_protocore`, 8 × 4 tiles on IHP SG13CMOS5L, with a 40 MHz target (25 ns). The Tiny Tapeout template measures 1724.16 × 710.64 µm. The [layout configuration](../src/config.json) places two 256 × 16 IHP SRAMs alongside the logic. One stores packets and the other stores analyzer samples.

Four engines each have 32 programmable instructions. Pairing two engines trades parallelism for 64 instructions. A program can wait on an edge, branch on a bit, change pin direction, hold a level for a chosen interval and pass data to another engine without host intervention. The [pulse example](../examples/pulse.pasm) encodes two pulse widths using ordinary instructions. The [bridge test](../test/test.py) runs reception, transmission and observation concurrently. These examples illustrate how to add behavior after fabrication. See the [ISA](ISA.md), [cycle semantics](../spec/semantics.md) and [datasheet](info.md).

The ASIC reads its instruction banks combinationally and samples Manchester input on rising edges. Leave `PC_FPGA_IMEM` and `PC_MRX_DDR` undefined. The optional Tang build uses block RAM and both clock edges. Its trace recorder and timing margins apply only to that build.

## Verification approach

1. **Observe the external contract.** The [cocotb tests](../test/test.py) configure the chip through its SPI pins. The [Python simulator](../tools/iss.py) sees the same inputs. After reset the harness checks output data and output enables every cycle, including unknown or floating values. Independent protocol monitors also check the wire behavior. This catches cases where the model and RTL agree on the same wrong encoding.
2. **Check invariants and reachability.** [SymbiYosys tasks](../formal/) cover FIFO ordering, stalled engines, bit transforms, CRC, memory arbitration, DMA restart and pad safety. Cover traces show that selected situations occur. Bounded checks only establish behavior within their depth. The [mutation report](../formal/mutation_report.json) is historical evidence for the revision it names.
3. **Cross-check with physical pins.** A Tang Primer 25K and Pico 2 exercised the protocol programs. The [DL16 captures](captures/README.md) can be decoded independently of the simulator. They come from earlier FPGA builds. The Pico USB exchange and simulated enumeration leave physical PC enumeration unverified. Ethernet used logic-level Manchester. Cable interoperability, analog margins and sustained lossless reception remain unverified.
4. **Repeat at gate level.** Use the final routed netlist, the PDK cell models and the functional SRAM model with the same pin-level checks. This tests synthesis and integration. Extracted static timing analysis separately checks whether paths meet the clock constraints.

AI assistance included RTL and firmware work, test development, analysis of captured failures, running the physical flow and drafting documentation. The checks above provide independently inspectable evidence. A shared modeling mistake can still escape a differential test.

## Release checklist

These results apply to the frozen inputs. Keep the [official Tiny Tapeout workflow](../.github/workflows/gds.yaml) and its artifacts tied to the exact submission revision.

- [x] Tiny Tapeout generated the user configuration and accepted the datasheet structure.
- [x] Generated ISA and firmware match their sources. All 11 directed RTL tests and 16 formal tasks passed. The randomized differential soak was excluded.
- [x] Local placement, clock tree and global routing completed. Global routing ended with zero overflow. The antenna recheck after diode insertion found zero violating nets and pins.
- [x] The [Metal4 stripe extension](../librelane_plugin_sram_pdn.py) ran for both SRAMs. OpenROAD confirmed VPWR and VGND connectivity after template application.
- [ ] Complete detailed routing. Check final route violations, antennas, slew, capacitance and the 14 fanout violations reported after global routing. Verify extracted setup and hold at fast, typical and slow corners at 25 ns.
- [ ] Confirm both SRAM supplies and ground connect in the final layout, the IR-drop report shows connected VPWR and VGND shapes, and layout versus schematic (LVS) matches. Review any overlap markers against the physical SRAM layout.
- [ ] Pass the Tiny Tapeout GDS flow and precheck, including KLayout DRC, pin placement, boundary and layer checks. The early power check runs before stripe extension and Magic DRC is disabled for the SRAM. Neither is evidence of a clean final layout.
- [ ] Pass gate-level simulation on the same artifact. Archive the run URL, commit, tool versions, timing reports, GDS, LEF, netlist and precheck report together.
- [ ] Confirm the public repository includes all sources, examples, tests, captures and this write-up. Submit its link by **18 January 2027, 23:59 AoE**. See the [competition FAQ](https://blog.janestreet.com/protocol-emulator-asic-competition/#submission-and-judging).
