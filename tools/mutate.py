#!/usr/bin/env python3
"""Run independent ProtoCore RTL mutants against formal and pin-level SPI checks."""

import argparse
from dataclasses import asdict, dataclass
from hashlib import sha256
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
from time import perf_counter
from xml.etree import ElementTree


ROOT = Path(__file__).resolve().parents[1]
CAD_BIN = Path.home() / ".local/opt/oss-cad-suite/bin"
RTL = (
    "project.v", "host_spi.v", "bitstream_unit.v", "proto_engine.v",
    "protocore_top.v", "sram_port.v", "mem_subsys.v", "dma_engine.v",
    "crc32_unit.v", "logic_analyzer.v", "manchester_rx.v",
)
SRAM_MODELS = Path("test/sram_model")

# This bench exercises the production wrapper through SPI and the physical pads.
# It is self-contained so the default run works without a Cocotb installation.
SPI_BENCH = r"""
`timescale 1ns/1ps
`include "isa_defs.vh"

module mutation_spi_tb;
  reg clk = 0, rst_n = 0;
  reg [7:0] ui_in = 8'h01, uio_in = 8'd0;
  wire [7:0] uo_out, uio_out, uio_oe;
  tt_um_adamblumoff_protocore dut (
      .clk(clk), .rst_n(rst_n), .ena(1'b1),
      .ui_in(ui_in), .uo_out(uo_out), .uio_in(uio_in),
      .uio_out(uio_out), .uio_oe(uio_oe)
  );
  always #5 clk = ~clk;

  localparam [15:0] PULL_BLOCK = 16'h80a0;
  localparam [6:0] SM0_EXEC = 7'h11, SM0_TX = 7'h13, SM0_PC = 7'h15;
  localparam [6:0] SM1_EXEC = 7'h21, SM1_RX = 7'h24;
  reg [15:0] reply;
  string test_name;

  task automatic cycles(input integer count);
    repeat (count) @(negedge clk);
  endtask

  task automatic begin_frame;
    ui_in[0] = 0;
    cycles(4);
  endtask

  task automatic end_frame;
    ui_in[0] = 1;
    cycles(4);
  endtask

  task automatic spi_bits(input integer count, input [23:0] data, output reg [15:0] received);
    received = 0;
    for (integer i = count - 1; i >= 0; i = i - 1) begin
      ui_in[2] = data[i];
      cycles(3);
      ui_in[1] = 1;
      cycles(3);
      received = {received[14:0], uo_out[0]};
      ui_in[1] = 0;
      cycles(3);
    end
  endtask

  task automatic spi_write(input [6:0] addr, input [15:0] data);
    reg [15:0] ignored;
    begin_frame();
    spi_bits(24, {1'b1, addr, data}, ignored);
    end_frame();
  endtask

  task automatic spi_read(input [6:0] addr, output reg [15:0] data);
    begin_frame();
    spi_bits(24, {1'b0, addr, 16'd0}, data);
    end_frame();
  endtask

  task automatic check(input logic condition, input string property_name);
    if (condition !== 1'b1) begin
      $display("ORACLE FAIL %s", property_name);
      $fatal(1, "ProtoCore SPI check failed");
    end
  endtask

  task automatic check_shift(input logic right, input [2:0] first, input [2:0] second);
    spi_write(`REG_CTRL, 16'h0010);             // stop and restart engine 0
    spi_write(SM0_EXEC, {1'b0, right, 2'd0, 6'd3, 6'd0});
    spi_write(SM0_TX, 16'h00b2);
    spi_write(`REG_CTRL, 16'h0001);
    cycles(8);
    check(uio_out[2:0] == first, "OUT_FIRST_SLICE");
    spi_read(SM0_PC, reply);
    check(reply == {8'h03, 5'd0, second}, "OUT_SECOND_SLICE");
  endtask

  // Manchester frames on uio1 for the queued Ethernet receiver. A bit is four clocks,
  // plus one after every `stretch` bits to model a slow transmitter.
  integer line_bits = 0, stretch = 0;
  reg [31:0] fcs;

  task automatic line_bit(input logic value);
    uio_in[1] = !value;
    cycles(2);
    uio_in[1] = value;
    cycles(2);
    line_bits = line_bits + 1;
    if (stretch != 0 && line_bits % stretch == 0) cycles(1);
  endtask

  task automatic line_byte(input logic [7:0] value);
    for (int i = 0; i < 8; i++) begin
      line_bit(value[i]);
      fcs = (fcs >> 1) ^ ((fcs[0] ^ value[i]) ? 32'hEDB88320 : 32'd0);
    end
  endtask

  // `size` counts the four FCS bytes. Byte n carries n, except for the EtherType.
  task automatic ethernet_frame(input integer size, input logic [15:0] ethertype,
                                input logic good_fcs);
    logic [31:0] check_bits;
    for (int i = 0; i < 7; i++) line_byte(8'h55);
    line_byte(8'hd5);
    fcs = 32'hffffffff;
    for (int i = 0; i < size - 4; i++)
      line_byte(i == 12 ? ethertype[15:8] : i == 13 ? ethertype[7:0] : i[7:0]);
    check_bits = ~fcs ^ {31'd0, !good_fcs};
    for (int i = 0; i < 4; i++) line_byte(check_bits[8 * i +: 8]);
    uio_in[1] = 1;
    cycles(12);
    uio_in[1] = 0;
    cycles(60);
  endtask

  task automatic receiver_on(input logic [15:0] ethertype, input logic filter);
    spi_write(`REG_SYS_CFG, 16'h0001);
    spi_write(`REG_CRC32_CTRL, 16'h005f);       // receiver, IEEE 802.3
    spi_write(`REG_MRX_TYPE, ethertype);
    spi_write(`REG_MRX_CTRL, {8'hd5, 6'b0001_00, filter, 1'b1});
  endtask

  task automatic expect_head(input logic [15:0] value, input string property_name);
    spi_read(`REG_MRX_HEAD, reply);
    check(reply == value, property_name);
    spi_write(`REG_MRX_HEAD, 16'd1);            // release it
  endtask

  initial begin
    cycles(3);
    rst_n = 1;
    cycles(3);
    if (!$value$plusargs("case=%s", test_name)) $fatal(1, "missing +case");
    case (test_name)
      "spi_write": begin
        spi_write(`REG_IMEM_ADDR, 16'd5);
        begin_frame();
        spi_bits(24, {1'b1, `REG_IMEM_DATA, 16'hca53}, reply);
        spi_bits(16, 24'h00326d, reply);
        end_frame();
        spi_read(`REG_IMEM_ADDR, reply);
        check(reply == 16'd7, "SPI_BURST_POINTER");
        spi_write(`REG_IMEM_ADDR, 16'd5);
        spi_read(`REG_IMEM_DATA, reply);
        check(reply == 16'hca53, "SPI_FIRST_WORD");
        spi_write(`REG_IMEM_ADDR, 16'd6);
        spi_read(`REG_IMEM_DATA, reply);
        check(reply == 16'h326d, "SPI_SECOND_WORD");
      end
      "out_shift": begin
        spi_write(`REG_IMEM_DATA, PULL_BLOCK);  // PULL
        spi_write(`REG_IMEM_DATA, 16'h6003);    // OUT PINS, 3
        spi_write(`REG_IMEM_DATA, 16'h6043);    // OUT X, 3
        spi_write(`REG_IMEM_DATA, 16'h0003);    // JMP 3
        check_shift(0, 3'd5, 3'd4);
        check_shift(1, 3'd2, 3'd6);
      end
      "jmp_x_dec": begin
        spi_write(`REG_IMEM_DATA, 16'h0202);    // JMP X_DEC, 2
        spi_write(`REG_IMEM_DATA, 16'h0001);    // JMP 1
        spi_write(`REG_IMEM_DATA, 16'h0002);    // JMP 2
        spi_write(`REG_CTRL, 16'h0001);
        spi_read(SM0_PC, reply);
        check(reply == 16'h01ff, "JMP_ZERO_WRAP");
        spi_write(`REG_CTRL, 16'h0010);
        spi_write(`REG_IMEM_ADDR, 16'd3);
        spi_write(`REG_IMEM_DATA, 16'he042);    // SET X, 2
        spi_write(`REG_IMEM_DATA, 16'h0202);    // JMP X_DEC, 2
        spi_write(SM0_EXEC, {4'd0, 6'd5, 6'd3});
        spi_write(`REG_CTRL, 16'h0011);
        spi_read(SM0_PC, reply);
        check(reply == 16'h0201, "JMP_NONZERO_BRANCH");
      end
      "pin_owner": begin
        spi_write(`REG_IMEM_DATA, 16'he001);    // Engine 0: SET PINS, 1
        spi_write(`REG_IMEM_DATA, 16'he000);    // Engine 1: SET PINS, 0
        spi_write(SM0_EXEC, 16'h0000);
        spi_write(SM1_EXEC, {4'd0, 6'd1, 6'd1});
        spi_write(`REG_CTRL, 16'h0033);
        cycles(4);
        check(uio_out[0] == 1'b1, "PIN_OWNER_ZERO");
        spi_write(`REG_PIN_OWNER_LO, 16'h0001);
        check(uio_out[0] == 1'b0, "PIN_OWNER_ONE");
      end
      "linked_fifo": begin
        spi_write(`REG_IMEM_DATA, PULL_BLOCK);  // Engine 0: PULL
        spi_write(`REG_IMEM_DATA, 16'h6048);    // OUT X, 8
        spi_write(`REG_IMEM_DATA, 16'h0002);    // JMP 2
        spi_write(SM0_EXEC, {4'd1, 6'd2, 6'd0});
        spi_write(SM0_TX, 16'h00a7);            // Decoy in the host TX FIFO
        spi_write(`REG_IMEM_ADDR, 16'd8);
        spi_write(`REG_IMEM_DATA, 16'he055);    // Engine 1: SET X, 21
        spi_write(`REG_IMEM_DATA, 16'h4028);    // IN X, 8
        spi_write(`REG_IMEM_DATA, 16'h8020);    // PUSH block
        spi_write(`REG_IMEM_DATA, 16'h000b);    // JMP 11
        spi_write(SM1_EXEC, {4'd0, 6'd11, 6'd8});
        spi_write(`REG_CTRL, 16'h0001);
        spi_read(SM0_PC, reply);
        check(reply == 16'h0000, "LINK_EMPTY_STALLS");
        spi_write(`REG_CTRL, 16'h0023);      // Run both, restart only engine 1
        spi_read(SM0_PC, reply);
        check(reply == 16'h0215, "LINK_DELIVERS_PEER_RX");
        spi_read(SM1_RX, reply);
        check(reply == 16'h0000, "LINK_POPS_PEER_RX");
      end
      "open_drain": begin
        spi_write(`REG_IMEM_DATA, 16'he000);    // SET PINS, 0
        spi_write(`REG_IMEM_DATA, 16'h20a1);    // WAIT 1, absolute pin 1
        spi_write(`REG_IMEM_DATA, 16'he001);    // SET PINS, 1
        spi_write(`REG_IMEM_DATA, 16'h0003);    // JMP 3
        spi_write(`REG_OD_MASK, 16'd1);
        spi_write(`REG_CTRL, 16'h0001);
        cycles(4);
        check(uio_oe[0] && !uio_out[0], "PAD_DRIVES_LOW");
        spi_write(`REG_CTRL, 16'h0000);
        check(!uio_oe[0] && !uio_out[0], "STOPPED_PAD_RELEASES");
        spi_write(`REG_CTRL, 16'h0001);
        check(uio_oe[0] && !uio_out[0], "PAD_DRIVES_ON_RESUME");
        uio_in[1] = 1;
        cycles(8);
        check(!uio_oe[0] && !uio_out[0], "RUNNING_PAD_RELEASES");
        uio_in[1] = 0;
        spi_write(`REG_CTRL, 16'h0011);
        check(uio_oe[0] && !uio_out[0], "PAD_DRIVES_ON_RESTART");
        rst_n = 0;
        cycles(1);
        check(uio_oe == 0 && uio_out == 0, "PAD_RESET_RELEASES");
      end
      "mrx_valid": begin                        // {present, ready, valid, 0, block, length}
        receiver_on(16'd0, 0);
        ethernet_frame(64, 16'h0800, 1);
        ethernet_frame(64, 16'h0800, 0);
        ethernet_frame(63, 16'h0800, 1);
        expect_head({4'b1110, 3'd0, 9'd64}, "MRX_GOOD_FRAME");
        expect_head({4'b1100, 3'd1, 9'd64}, "MRX_BAD_FCS");
        expect_head({4'b1100, 3'd2, 9'd63}, "MRX_RUNT");
      end
      "mrx_queue": begin
        receiver_on(16'd0, 0);
        ethernet_frame(130, 16'h0800, 1);       // blocks 0 to 2
        for (int i = 0; i < 6; i++) ethernet_frame(64, 16'h0800, 1);
        spi_read(`REG_MRX_DROPS, reply);
        check(reply == 16'd1, "MRX_FULL_QUEUE_DROPS");
        expect_head({4'b1110, 3'd0, 9'd130}, "MRX_LONG_FRAME");
        expect_head({4'b1110, 3'd3, 9'd64}, "MRX_POP_FREES_EVERY_BLOCK");
      end
      "mrx_filter": begin
        receiver_on(16'h0806, 1);
        ethernet_frame(64, 16'h0906, 1);
        ethernet_frame(64, 16'h0800, 1);
        ethernet_frame(64, 16'h0806, 1);
        spi_read(`REG_MRX_FILTERED, reply);
        check(reply == 16'd2, "MRX_FILTER_COUNTS");
        expect_head({4'b1110, 3'd0, 9'd64}, "MRX_FILTER_PASSES_MATCH");
      end
      "mrx_drift": begin
        receiver_on(16'd0, 0);
        stretch = 250;                          // 0.1 %, ten times the IEEE limit
        ethernet_frame(64, 16'h0800, 1);
        expect_head({4'b1110, 3'd0, 9'd64}, "MRX_TRACKS_DRIFT");
      end
      default: $fatal(1, "unknown +case=%s", test_name);
    endcase
    $display("ORACLE PASS %s", test_name);
    $finish;
  end
endmodule
"""


@dataclass(frozen=True)
class Mutant:
    id: str
    module: str
    bug: str
    file: str
    original: str
    replacement: str
    oracle: str
    task: str


MUTANTS = (
    Mutant("M01", "protocore_top", "Allow open-drain data to drive high",
           "protocore_top.v", "od_reg[p] ? 1'b0 : raw_v", "raw_v",
           "protocore_safety", "bmc"),
    Mutant("M02", "protocore_top", "Drop reset of pad output enables",
           "protocore_top.v", "      uio_oe_r  <= 8'd0;", "      // Pad enable holds on reset.",
           "protocore_safety", "bmc"),
    Mutant("M03", "host_spi", "Commit a write one SCK edge early",
           "host_spi.v", "bit_cnt == 5'd23", "bit_cnt == 5'd22",
           "spi", "spi_write"),
    Mutant("M04", "proto_engine", "Reverse the OSR shift direction",
           "proto_engine.v", "out_shr ? (osr >> n_out) : (osr << n_out)",
           "out_shr ? (osr << n_out) : (osr >> n_out)",
           "spi", "out_shift"),
    Mutant("M05", "proto_engine", "Apply WAIT side-set on stalled cycles",
           "proto_engine.v", "ss_apply = complete &",
           "ss_apply = (complete | (exec & (op == `OP_WAIT))) &",
           "engine_stall", "bmc"),
    Mutant("M06", "proto_engine", "Skip the X_DEC decrement when X is zero",
           "proto_engine.v", "jt   = (x_reg != 8'd0);\n              x_we = 1'b1;",
           "jt   = (x_reg != 8'd0);\n              x_we = jt;",
           "spi", "jmp_x_dec"),
    Mutant("M07", "pc_fifo", "Accept a push into a full FIFO",
           "proto_engine.v", "push & ((cnt != DCNT) | do_pop)", "push",
           "pc_fifo", "prove"),
    Mutant("M08", "bitstream_unit", "Replace CRC feedback XOR with OR",
           "bitstream_unit.v", "crc_out ^ crc_in", "crc_out | crc_in",
           "btu", "prove"),
    Mutant("M09", "bitstream_unit", "Consume TX data during a stuff bit",
           "bitstream_unit.v", "is_flush | ~tx_stuff", "1'b1",
           "btu", "prove"),
    Mutant("M10", "bitstream_unit", "Reverse NRZI toggle polarity",
           "bitstream_unit.v", "(nrzi_inv ? cbit : ~cbit)", "(nrzi_inv ? ~cbit : cbit)",
           "btu", "prove"),
    Mutant("M11", "protocore_top", "Select engine zero regardless of pad owner",
           "protocore_top.v", "vals[own] ^ od_reg[8+p]", "vals[0] ^ od_reg[8+p]",
           "spi", "pin_owner"),
    Mutant("M12", "protocore_top", "Subtract linked FIFO source offset",
           "protocore_top.v", "KID + tx_src_k", "KID - tx_src_k",
           "spi", "linked_fifo"),
    Mutant("M13", "pc_fifo", "Truncate the depth-eight FIFO count to three bits",
           "proto_engine.v", "reg [3:0]         cnt;", "reg [2:0]         cnt;",
           "pc_fifo", "prove"),
    Mutant("M14", "protocore_top", "Ignore PC bit 5 when fetching in pair mode",
           "protocore_top.v", "(wide_k & pc_all[6*k+5]) ?", "1'b0 ?",
           "protocore_safety", "bmc"),
    Mutant("M15", "sram_port", "Bypass the SRAM enable on macro requests",
           "sram_port.v", "go = en & req", "go = req",
           "mem_subsys", "port"),
    Mutant("M16", "dma_engine", "Swap the high and low SRAM byte masks",
           "dma_engine.v", "byte_a[0] ? 16'hFF00 : 16'h00FF",
           "byte_a[0] ? 16'h00FF : 16'hFF00",
           "mem_subsys", "prove"),
    Mutant("M17", "crc32_unit", "Feed reflected CRC bytes most significant bit first",
           "crc32_unit.v", "fb = t[0] ^ d[b];", "fb = t[0] ^ d[7-b];",
           "crc32", "prove"),
    Mutant("M18", "bitstream_unit", "Count runs of zeros in USB TX mode",
           "bitstream_unit.v", "tx_run  <= tx_run_data;",
           "tx_run  <= (ones_only && !dbit) ? tx_run_inc : tx_run_data;",
           "btu", "prove"),
    Mutant("M19", "proto_engine", "Accept another DPLL edge in the same window",
           "proto_engine.v", "(dp_in & ~win_hit)", "dp_in",
           "engine_stall", "bmc"),
    Mutant("M20", "protocore_top", "Leave push-pull pads enabled when their owner stops",
           "protocore_top.v", "run_eff[own] & (od_reg[p] ? ~raw_v : raw_oe)",
           "(od_reg[p] ? (run_eff[own] & ~raw_v) : raw_oe)",
           "protocore_safety", "bmc"),
    Mutant("M21", "manchester_rx", "Mark a frame with a bad checksum as valid",
           "manchester_rx.v", "valid = residue_ok && end_ok", "valid = end_ok",
           "spi", "mrx_valid"),
    Mutant("M22", "manchester_rx", "Accept a frame below the minimum length",
           "manchester_rx.v", "!overflow && count >= 64", "!overflow && count >= 14",
           "spi", "mrx_valid"),
    Mutant("M23", "manchester_rx", "Overwrite unread frames when the queue is full",
           "manchester_rx.v", "if (full || (pending && !slot)) missed",
           "if (pending && !slot) missed",
           "spi", "mrx_queue"),
    Mutant("M24", "manchester_rx", "Release one block whatever the frame length",
           "manchester_rx.v", "head <= head + {2'd0,front[7:6]} + 1'b1", "head <= head + 1'b1",
           "spi", "mrx_queue"),
    Mutant("M25", "manchester_rx", "Compare only the low EtherType byte",
           "manchester_rx.v", "(count == 12 && octet != ethertype[15:8])", "1'b0",
           "spi", "mrx_filter"),
    Mutant("M26", "manchester_rx", "Never correct the sampling phase",
           "manchester_rx.v", "timer <= early ? 2 : late ? 4 : 3;", "timer <= 3;",
           "spi", "mrx_drift"),
)


@dataclass
class Outcome:
    status: str
    property: str
    seconds: float
    log_tail: str = ""


def run(command, directory, timeout):
    env = os.environ.copy()
    env["PATH"] = f"{CAD_BIN}{os.pathsep}{env['PATH']}"
    env["PWD"] = str(directory)
    return subprocess.run(
        command, cwd=directory, env=env, timeout=timeout, check=False,
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
    )


def result(start, status, property_name, log=""):
    return Outcome(status, property_name, round(perf_counter() - start, 3), log[-3000:])


def run_formal(work, suite, task):
    start = perf_counter()
    workdir = work / f"{suite}_{task}"
    process = run(["sby", "-d", str(workdir), f"{suite}.sby", task], work / "formal", 40)
    status_file = workdir / "status"
    status = status_file.read_text().split()[0] if status_file.is_file() else "ERROR"
    if process.returncode == 0 and status == "PASS":
        return result(start, "PASS", f"{suite}/{task}")
    failure = re.search(r"Assert failed in [^:]+: (\S+)", process.stdout)
    if status == "FAIL" and failure:
        return result(start, "FAIL", failure[1], process.stdout)
    return result(start, "ERROR", f"{suite}/{task} ({status})", process.stdout)


def build_spi(work):
    image = work / "spi.vvp"
    process = run(
        ["iverilog", "-g2012", "-DFUNCTIONAL", "-DSIM", "-I", "src", "-s", "mutation_spi_tb", "-o", str(image),
         "mutation_spi_tb.sv", *(f"src/{name}" for name in RTL),
         *(str(path.relative_to(work)) for path in sorted((work / SRAM_MODELS).glob("*.v")))],
        work, 15,
    )
    if process.returncode:
        raise RuntimeError(f"Icarus compilation failed:\n{process.stdout}")
    return image


def run_spi(work, image, test):
    start = perf_counter()
    process = run(["vvp", str(image), f"+case={test}"], work, 15)
    if process.returncode == 0 and f"ORACLE PASS {test}" in process.stdout:
        return result(start, "PASS", test)
    failure = re.search(r"^ORACLE FAIL (\w+)", process.stdout, re.MULTILINE)
    if process.returncode and failure:
        return result(start, "FAIL", failure[1], process.stdout)
    return result(start, "ERROR", test, process.stdout)


def prepare(work, clean, with_cocotb):
    work.mkdir()
    shutil.copytree(clean / "src", work / "src")
    formal = work / "formal"
    formal.mkdir()
    for pattern in ("*.sby", "*_formal.sv"):
        for source in (ROOT / "formal").glob(pattern):
            shutil.copy2(source, formal)
    (work / "mutation_spi_tb.sv").write_text(SPI_BENCH)
    if with_cocotb:
        for folder in ("test", "tools", "firmware"):
            shutil.copytree(clean / folder, work / folder)
    else:
        shutil.copytree(clean / SRAM_MODELS, work / SRAM_MODELS)


def run_cocotb(work):
    start = perf_counter()
    tests = work / "test"
    command = ["make", "SIM=icarus"]
    if shutil.which("devcap"):
        command.insert(0, "devcap")
    process = run(command, tests, 120)
    xml_file = tests / "results.xml"
    cases = list(ElementTree.parse(xml_file).iter("testcase")) if xml_file.is_file() else []
    failing = [case.get("name") for case in cases if case.find("failure") is not None]
    if failing:
        return result(start, "FAIL", ", ".join(failing), process.stdout)
    if process.returncode == 0 and any(case.find("skipped") is None for case in cases):
        return result(start, "PASS", "cocotb")
    return result(start, "ERROR", "cocotb", process.stdout)


def verify_baseline(work, with_cocotb):
    for suite, task in sorted({(m.oracle, m.task) for m in MUTANTS if m.oracle != "spi"}):
        require_pass(run_formal(work, suite, task))
    image = build_spi(work)
    spi_checks = {m.task for m in MUTANTS if m.oracle == "spi"} | {"open_drain"}
    for test in sorted(spi_checks):
        require_pass(run_spi(work, image, test))
    if with_cocotb:
        require_pass(run_cocotb(work))


def require_pass(outcome):
    if outcome.status != "PASS":
        raise RuntimeError(f"Baseline {outcome.property}: {outcome.status}\n{outcome.log_tail}")


def test_mutant(mutant, work, with_cocotb):
    path = work / "src" / mutant.file
    original = path.read_text()
    occurrences = original.count(mutant.original)
    if occurrences != 1:
        raise RuntimeError(f"expected one mutation site in {mutant.file}, found {occurrences}")
    path.write_text(original.replace(mutant.original, mutant.replacement, 1))

    oracle = f"{mutant.oracle}/{mutant.task}"
    if mutant.oracle == "spi":
        outcome = run_spi(work, build_spi(work), mutant.task)
    else:
        outcome = run_formal(work, mutant.oracle, mutant.task)
    if with_cocotb and outcome.status == "PASS":
        oracle = "cocotb"
        outcome = run_cocotb(work)
    return oracle, outcome


def rtl_checksums(root):
    return {
        str(path.relative_to(root)): sha256(path.read_bytes()).hexdigest()
        for path in sorted((root / "src").glob("*.v"))
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--with-cocotb", action="store_true",
        help="also run test/test.py against the baseline and any surviving mutants",
    )
    options = parser.parse_args()
    rows = []
    before = rtl_checksums(ROOT)
    with tempfile.TemporaryDirectory(prefix="protocore-mutation-") as directory:
        scratch = Path(directory)
        clean = scratch / "clean"
        shutil.copytree(ROOT / "src", clean / "src")
        if rtl_checksums(clean) != before:
            parser.exit(2, "RTL changed while taking the baseline snapshot.\n")
        if options.with_cocotb:
            for folder in ("test", "tools", "firmware"):
                shutil.copytree(
                    ROOT / folder, clean / folder,
                    ignore=shutil.ignore_patterns("sim_build", "__pycache__", "results.xml", "*.fst"),
                )
        else:
            shutil.copytree(ROOT / SRAM_MODELS, clean / SRAM_MODELS)

        baseline = scratch / "baseline"
        prepare(baseline, clean, options.with_cocotb)
        try:
            verify_baseline(baseline, options.with_cocotb)
        except (RuntimeError, OSError, subprocess.TimeoutExpired, ElementTree.ParseError) as error:
            parser.exit(2, f"{error}\n")

        print("ID  | Module          | Bug injected                                  | Detected by | Status",
              flush=True)
        for mutant in MUTANTS:
            work = scratch / mutant.id
            prepare(work, clean, options.with_cocotb)
            start = perf_counter()
            try:
                oracle, outcome = test_mutant(mutant, work, options.with_cocotb)
            except (RuntimeError, OSError, subprocess.TimeoutExpired, ElementTree.ParseError) as error:
                oracle = f"{mutant.oracle}/{mutant.task}"
                outcome = result(start, "ERROR", str(error).splitlines()[0], str(error))

            status = {"FAIL": "KILLED", "PASS": "SURVIVED", "ERROR": "ERROR"}[outcome.status]
            detected_by = f"{oracle} ({outcome.property})" if status == "KILLED" else "-"
            print(f"{mutant.id} | {mutant.module:15} | {mutant.bug:45} | {detected_by} | {status}",
                  flush=True)
            if status == "ERROR":
                print(f"     {outcome.property}\n{outcome.log_tail}", flush=True)
            rows.append({
                "id": mutant.id, "module": mutant.module, "bug_injected": mutant.bug,
                "file": mutant.file, "oracle": oracle, "detected_by": detected_by,
                "status": status, "outcome": asdict(outcome),
            })

    after = rtl_checksums(ROOT)
    if after != before:
        parser.exit(2, "RTL SHA-256 checksums changed during the mutation audit.\n")

    killed = sum(row["status"] == "KILLED" for row in rows)
    total = len(rows)
    percentage = 100 * killed / total
    report = ROOT / "formal" / "mutation_report.json"
    report.write_text(json.dumps({
        "baseline": "PASS", "with_cocotb": options.with_cocotb, "killed": killed,
        "total": total, "kill_rate_percent": percentage,
        "rtl_sha256": {"before": before, "after": after}, "mutants": rows,
    }, indent=2) + "\n")
    print(f"Kill Rate ({killed}/{total} = {percentage:.0f}%)")
    print(f"SHA-256: all {len(before)} source files unchanged")
    print(f"Report: {report.relative_to(ROOT)}")
    return 0 if killed == total else 1


if __name__ == "__main__":
    raise SystemExit(main())
