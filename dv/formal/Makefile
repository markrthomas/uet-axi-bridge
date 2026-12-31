# =============================================================================
# dv/formal — formal proofs for uet-axi-bridge (open-source Yosys flow).
#
#   uet_csr          AXI4-Lite handshake + register-file semantics
#   uet_pds_tracker  PSN-scoreboard invariants (no skipped PSNs, exact SACK)
#   uet_axi_dma_wr   AXI4 write-master rules, 4 KB split, packet accounting
#   uet_rx_parser    framing, accept/status (65-bit bounds, IPv4 length check),
#                    descriptor decode, payload beats / TKEEP / bytes (whole frames)
#   uet_rx_parser_any  same parser, any frame: framing + truncated-frame abort
#   uet_rx_parser_len  same parser, length unconstrained: every descriptor's
#                    length <= MAX_PAYLOAD (the DMA's counter-width contract)
#   uet_axi_dma_wr_data  same DMA, -D FV_DMA_DATA: exact WSTRB + payload byte
#                    placement (one-hot payload, see uet_axi_dma_wr_props.svh)
#   uet_tx_framer    ACK / NACK frames: AXI4-Stream rules, NACK slot (taken /
#                    dropped / sent exactly once), no lost ACK, arbitration
#
# Each job runs three passes on the same SMT2 model:
#   bmc    bounded model check from reset           (DEPTH_BMC cycles)
#   prove  k-induction  -> unbounded proof           (DEPTH_IND)
#   cover  every cover() must be reachable           (DEPTH_COV)
#
# Engine: yosys + yosys-smtbmc (both ship in Ubuntu's `yosys` package) — the
# same engine SymbiYosys' smtbmc mode drives — and z3. `--unroll` matters:
# Ubuntu 24.04's z3 4.8.12 stalls on smtbmc's default uninterpreted-function
# encoding of these models; unrolled, each job takes seconds. The DMA jobs
# also need --noincr (see SMTOPTS_* below).
#
# rtl/ is read through yosys_compat.py (Yosys 0.33's SV frontend has no
# `import pkg::*`); the copies land in build/src, rtl/ is never touched.
# uet_pds_tracker is proved at WIN = FV_WIN (default 32); see
# fv_uet_pds_tracker.sv for why not the bridge's 256.
#
# Ubuntu: apt-get install yosys z3
# =============================================================================

YOSYS   ?= yosys
SMTBMC  ?= yosys-smtbmc
SOLVER  ?= z3
SMTOPTS ?= --unroll
PYTHON  ?= python3
# PSN window width proved for uet_pds_tracker (the bridge instantiates 256)
FV_WIN  ?= 32

REPO    := $(abspath ../..)
RTL     := $(REPO)/rtl
BUILD   := build

JOBS    := uet_csr uet_pds_tracker uet_axi_dma_wr uet_axi_dma_wr_data uet_rx_parser \
           uet_rx_parser_any uet_rx_parser_len uet_tx_framer

# A job proves module MOD_<job> (default: the job name) with harness
# fv_<MOD>.sv; DEFS_<job> adds read_verilog defines, CHPARAM_<job> a chparam.
MOD_uet_axi_dma_wr_data    := uet_axi_dma_wr
# DMA longest descriptor: the largest legal payload, 65475 B (16-bit IPv4 total
# length - 60), for control: the 11-bit beat counters are proved equal to the
# 32-bit reference counts across the whole contract range (length <=
# MAX_PAYLOAD); data job stays at 256 B (free payload values).
DEFS_uet_axi_dma_wr        := -D FV_DMA_MAXLEN=65475
DEFS_uet_axi_dma_wr_data   := -D FV_DMA_DATA -D FV_DMA_MAXLEN=256
mod = $(or $(MOD_$(1)),$(1))
# z3 in incremental mode drops to its slow general core on the DMA models;
# --noincr (restart per check, full bit-vector pipeline) takes the control job
# from ~3 min to ~20 s and is what lets the data job finish at all. The CSR /
# tracker jobs are a little faster incremental, so it is per job.
SMTOPTS_uet_axi_dma_wr      := --noincr
SMTOPTS_uet_axi_dma_wr_data := --noincr
SMTOPTS_uet_rx_parser       := --noincr
DEFS_uet_rx_parser          := -D FV_RX_WELLFORMED
# Same parser, any frame (no well-formed assumption): framing, accept/status and
# the truncated-frame abort; payload bytes are checked by uet_rx_parser.
MOD_uet_rx_parser_any       := uet_rx_parser
SMTOPTS_uet_rx_parser_any   := --noincr
# Same parser, only the in-RTL length-bound assert, no length assumption: any
# frame, any ses.length / IPv4 total length. The DMA's 11-bit beat counters
# rely on this bound (uet_axi_dma_wr contract).
MOD_uet_rx_parser_len       := uet_rx_parser
DEFS_uet_rx_parser_len      := -D FV_RX_LENONLY
SMTOPTS_uet_rx_parser_len   := --noincr

CHPARAM_uet_pds_tracker    := chparam -set FV_WIN $(FV_WIN) fv_uet_pds_tracker;

DEPTH_BMC_uet_csr          := 24
DEPTH_IND_uet_csr          := 6
DEPTH_COV_uet_csr          := 16
DEPTH_BMC_uet_pds_tracker  := 12
DEPTH_IND_uet_pds_tracker  := 3
DEPTH_COV_uet_pds_tracker  := 8
DEPTH_BMC_uet_axi_dma_wr   := 6
DEPTH_IND_uet_axi_dma_wr   := 4
DEPTH_COV_uet_axi_dma_wr   := 12
# base case >= its induction depth (2) is all k-induction needs; deeper BMC on
# the free-payload model is slow (z3 > 25 min at step 5 since W may lead AW)
DEPTH_BMC_uet_axi_dma_wr_data := 4
DEPTH_IND_uet_axi_dma_wr_data := 2
DEPTH_COV_uet_axi_dma_wr_data := 0
DEPTH_BMC_uet_rx_parser    := 8
DEPTH_IND_uet_rx_parser    := 3
DEPTH_COV_uet_rx_parser    := 8
DEPTH_BMC_uet_rx_parser_any := 8
DEPTH_IND_uet_rx_parser_any := 3
DEPTH_COV_uet_rx_parser_any := 8
DEPTH_BMC_uet_rx_parser_len := 8
DEPTH_IND_uet_rx_parser_len := 2
DEPTH_COV_uet_rx_parser_len := 6
DEPTH_BMC_uet_tx_framer    := 10
DEPTH_IND_uet_tx_framer    := 3
DEPTH_COV_uet_tx_framer    := 8

.PHONY: all bmc prove cover clean $(addprefix bmc-,$(JOBS)) \
        $(addprefix prove-,$(JOBS)) $(addprefix cover-,$(JOBS))

all: bmc prove cover
	@echo "[FORMAL] all jobs: bmc + prove + cover PASS ($(words $(JOBS)) jobs)"

bmc:   $(addprefix bmc-,$(JOBS))
prove: $(addprefix prove-,$(JOBS))
cover: $(addprefix cover-,$(JOBS))

# rtl/ -> Yosys-readable copies (imports stripped, package names qualified)
$(BUILD)/src.stamp: yosys_compat.py $(wildcard $(RTL)/*.sv)
	$(PYTHON) yosys_compat.py $(RTL)/uet_pkg.sv $(BUILD)/src \
	    $(RTL)/uet_csr.sv $(RTL)/uet_pds_tracker.sv $(RTL)/uet_axi_dma_wr.sv $(RTL)/uet_rx_parser.sv \
	    $(RTL)/uet_tx_framer.sv
	@touch $@

$(BUILD)/fv_%.smt2: $(BUILD)/src.stamp $(wildcard fv_*.sv *.svh)
	$(YOSYS) -q -l $(BUILD)/fv_$*.yosys.log -p "\
	    read_verilog -sv -formal -D FORMAL $(DEFS_$*) -I$(BUILD)/src -I$(CURDIR) \
	        $(BUILD)/src/$(call mod,$*).sv fv_$(call mod,$*).sv; \
	    $(CHPARAM_$*) prep -top fv_$(call mod,$*); async2sync; dffunmap; \
	    write_smt2 -wires $@"

$(addprefix bmc-,$(JOBS)): bmc-%: $(BUILD)/fv_%.smt2
	@echo "[FORMAL] $*: bmc depth $(DEPTH_BMC_$*)"
	@$(SMTBMC) -s $(SOLVER) $(SMTOPTS) $(SMTOPTS_$*) --presat -t $(DEPTH_BMC_$*) \
	    --dump-vcd $(BUILD)/$*_bmc.vcd $< > $(BUILD)/$*_bmc.log 2>&1 \
	  && echo "[FORMAL] $*: bmc PASS" \
	  || { tail -20 $(BUILD)/$*_bmc.log; echo "[FORMAL] $*: bmc FAIL (trace $(BUILD)/$*_bmc.vcd)"; exit 1; }

$(addprefix prove-,$(JOBS)): prove-%: $(BUILD)/fv_%.smt2
	@echo "[FORMAL] $*: k-induction depth $(DEPTH_IND_$*)"
	@$(SMTBMC) -s $(SOLVER) $(SMTOPTS) $(SMTOPTS_$*) -i -t $(DEPTH_IND_$*) \
	    --dump-vcd $(BUILD)/$*_ind.vcd $< > $(BUILD)/$*_ind.log 2>&1 \
	  && echo "[FORMAL] $*: prove PASS (unbounded)" \
	  || { tail -20 $(BUILD)/$*_ind.log; echo "[FORMAL] $*: induction FAIL (trace $(BUILD)/$*_ind.vcd)"; exit 1; }

$(addprefix cover-,$(JOBS)): cover-%: $(BUILD)/fv_%.smt2
	@if [ "$(DEPTH_COV_$*)" = "0" ]; then echo "[FORMAL] $*: cover n/a (covered by its control job)"; exit 0; fi; \
	echo "[FORMAL] $*: cover depth $(DEPTH_COV_$*)"; \
	$(SMTBMC) -s $(SOLVER) $(SMTOPTS) $(SMTOPTS_$*) -c -t $(DEPTH_COV_$*) \
	    --dump-vcd $(BUILD)/$*_cover%.vcd $< > $(BUILD)/$*_cover.log 2>&1 \
	  && echo "[FORMAL] $*: cover PASS (all reached)" \
	  || { tail -20 $(BUILD)/$*_cover.log; echo "[FORMAL] $*: cover FAIL"; exit 1; }

clean:
	rm -rf $(BUILD)
