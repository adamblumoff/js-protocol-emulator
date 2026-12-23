# ProtoCore v2 on the Sipeed Tang Primer 25K Dock, open-source Gowin flow
# (yosys + nextpnr-himbaechel + Apicula gowin_pack + openFPGALoader).
#
#   make build          bitstream: build/protocore_tang25k.fs
#   make flash          load into SRAM (lost at power-off)
#   make flash-persist  write to the on-board SPI flash
#   make report         utilisation and timing summary of the last build
#
# OSS_CAD_SUITE defaults to ~/.local/opt/oss-cad-suite; tools on PATH win.

OSS_CAD_SUITE ?= $(HOME)/.local/opt/oss-cad-suite
export PATH := $(PATH):$(OSS_CAD_SUITE)/bin

YOSYS          ?= yosys
NEXTPNR        ?= nextpnr-himbaechel
GOWIN_PACK     ?= gowin_pack
OPENFPGALOADER ?= openFPGALoader
PYTHON         ?= python3

DEVICE  := GW5A-LV25MG121NES
FAMILY  := GW5A-25A
BOARD   := tangprimer25k
TOP     := tang25k_top
FREQ    := 40

# Keep the two receiver placement recipes separate. See README.md for timing.
ABC9_W        ?= 800
PLACE_FLAGS   := --placer-heap-alpha 0.55 --placer-heap-beta 0.82 --tmg-ripup
TIMING_WEIGHT ?= 28
CRITEXP       ?= 3
MRX_DDR       ?= 0
ifeq ($(MRX_DDR),1)
MRX_DEFINE := -DPC_MRX_DDR -DPC_FPGA_IMEM
SEED          ?= 5
MRX_PNR_FLAGS = --report $(BUILD)/report.json --detailed-timing-report --sdf $(BUILD)/route.sdf
MRX_CHECK := check_ddr.py
else ifeq ($(MRX_DDR),0)
SEED          ?= 7
else
$(error MRX_DDR must be 0 or 1)
endif

SRC_DIR := ../../src
CORE    := project.v host_spi.v bitstream_unit.v proto_engine.v sram_port.v crc32_unit.v \
           dma_engine.v logic_analyzer.v manchester_rx.v mem_subsys.v protocore_top.v
SOURCES := $(addprefix $(SRC_DIR)/,$(CORE)) sram_fpga_shim.v tang25k_pll_40m.v tang25k_top.v

BUILD   := build
SYNTH   := $(BUILD)/synth.json
PNR     := $(BUILD)/pnr.json
FS      := $(BUILD)/protocore_tang25k.fs

.PHONY: build synth pnr flash flash-persist report clean FORCE
.DELETE_ON_ERROR:

build: $(FS)

synth: $(SYNTH)

pnr: $(PNR)

# Make does not track command-line changes. Update each stamp only when the
# corresponding recipe inputs change, including when switching back to defaults.
$(BUILD)/synth.cfg: settings = $(strip $(YOSYS) $(MRX_DEFINE) $(TOP) $(ABC9_W))
$(BUILD)/pnr.cfg: settings = $(strip $(NEXTPNR) $(DEVICE) $(FREQ) $(SEED) $(TIMING_WEIGHT) $(CRITEXP) $(PLACE_FLAGS) $(MRX_PNR_FLAGS))
$(BUILD)/pack.cfg: settings = $(GOWIN_PACK) $(FAMILY)
$(BUILD)/synth.cfg $(BUILD)/pnr.cfg $(BUILD)/pack.cfg: FORCE
	@mkdir -p $(BUILD)
	@printf '%s\n' '$(settings)' > $@.tmp
	@if cmp -s $@.tmp $@; then rm $@.tmp; else mv $@.tmp $@; fi

# src/sram_bb.v (the ASIC black box) is deliberately not read: sram_fpga_shim.v
# provides RM_IHPSG13_1P_256x16_c2_bm_bist.
$(SYNTH): $(SOURCES) $(SRC_DIR)/isa_defs.vh Makefile $(BUILD)/synth.cfg
	$(YOSYS) $(MRX_DEFINE) -l $(BUILD)/yosys.log -p "read_verilog -I$(SRC_DIR) $(SOURCES); \
	  synth_gowin -top $(TOP) -family gw5a -nolutram -setundef -run :map_luts; \
	  read_verilog -icells -lib -specify -DTIMING=1 +/abc9_model.v; \
	  abc9 -maxlut 8 -W $(ABC9_W); clean; \
	  synth_gowin -top $(TOP) -family gw5a -nolutram -setundef -json $@ -run map_cells:; \
	  tee -o $(BUILD)/yosys_stat.txt stat"

$(PNR): $(SYNTH) tang25k.cst $(BUILD)/pnr.cfg $(MRX_CHECK)
	$(NEXTPNR) -l $(BUILD)/nextpnr.log --top $(TOP) --json $< --write $@ \
	  --device $(DEVICE) --vopt cst=tang25k.cst --vopt sspi_as_gpio \
	  --freq $(FREQ) --seed $(SEED) --placer-heap-timingweight $(TIMING_WEIGHT) \
	  --placer-heap-critexp $(CRITEXP) $(PLACE_FLAGS) $(MRX_PNR_FLAGS)
ifeq ($(MRX_DDR),1)
	$(PYTHON) $(MRX_CHECK) $(BUILD)/route.sdf
endif

# E2 (clk_50m) is the SSPI WPN pin, D7/E8 are DONE/READY: release them as GPIO.
$(FS): $(PNR) $(BUILD)/pack.cfg
	$(GOWIN_PACK) --sspi_as_gpio --cpu_as_gpio --ready_as_gpio --done_as_gpio \
	  -d $(FAMILY) -o $@ $<

flash: $(FS)
	$(OPENFPGALOADER) -b $(BOARD) $(FS)

flash-persist: $(FS)
	$(OPENFPGALOADER) -b $(BOARD) -f $(FS)

report: $(FS)
	@grep -A30 "Device utilisation" $(BUILD)/nextpnr.log | grep -E "LUT4|DFF|BSRAM|PLL|IOB|ALU" || true
	@grep "Max frequency" $(BUILD)/nextpnr.log | tail -n 2
	@ls -l $(FS)

clean:
	rm -rf $(BUILD)
