# =============================================================================
# dv/formal — formal proofs for uet-axi-bridge (open-source Yosys flow).
#
#   uet_csr          AXI4-Lite handshake + register-file semantics
#   uet_pds_tracker  PSN-scoreboard invariants (no skipped PSNs, exact SACK)
#
# Each job runs three passes on the same SMT2 model:
#   bmc    bounded model check from reset           (DEPTH_BMC cycles)
#   prove  k-induction  -> unbounded proof           (DEPTH_IND)
#   cover  every cover() must be reachable           (DEPTH_COV)
#
# Engine: yosys + yosys-smtbmc (both ship in Ubuntu's `yosys` package) — the
# same engine SymbiYosys' smtbmc mode drives — and z3. `--unroll` matters:
# Ubuntu 24.04's z3 4.8.12 stalls on smtbmc's default uninterpreted-function
# encoding of these models; unrolled, each job takes seconds.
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

JOBS    := uet_csr uet_pds_tracker

CHPARAM_uet_pds_tracker    := chparam -set FV_WIN $(FV_WIN) fv_uet_pds_tracker;

DEPTH_BMC_uet_csr          := 24
DEPTH_IND_uet_csr          := 6
DEPTH_COV_uet_csr          := 16
DEPTH_BMC_uet_pds_tracker  := 12
DEPTH_IND_uet_pds_tracker  := 3
DEPTH_COV_uet_pds_tracker  := 8

.PHONY: all bmc prove cover clean $(addprefix bmc-,$(JOBS)) \
        $(addprefix prove-,$(JOBS)) $(addprefix cover-,$(JOBS))

all: bmc prove cover
	@echo "[FORMAL] all jobs: bmc + prove + cover PASS"

bmc:   $(addprefix bmc-,$(JOBS))
prove: $(addprefix prove-,$(JOBS))
cover: $(addprefix cover-,$(JOBS))

# rtl/ -> Yosys-readable copies (imports stripped, package names qualified)
$(BUILD)/src.stamp: yosys_compat.py $(wildcard $(RTL)/*.sv)
	$(PYTHON) yosys_compat.py $(RTL)/uet_pkg.sv $(BUILD)/src \
	    $(RTL)/uet_csr.sv $(RTL)/uet_pds_tracker.sv
	@touch $@

$(BUILD)/fv_%.smt2: fv_%.sv $(BUILD)/src.stamp
	$(YOSYS) -q -l $(BUILD)/fv_$*.yosys.log -p "\
	    read_verilog -sv -formal -D FORMAL -I$(BUILD)/src $(BUILD)/src/$*.sv fv_$*.sv; \
	    $(CHPARAM_$*) prep -top fv_$*; async2sync; dffunmap; \
	    write_smt2 -wires $@"

$(addprefix bmc-,$(JOBS)): bmc-%: $(BUILD)/fv_%.smt2
	@echo "[FORMAL] $*: bmc depth $(DEPTH_BMC_$*)"
	@$(SMTBMC) -s $(SOLVER) $(SMTOPTS) --presat -t $(DEPTH_BMC_$*) \
	    --dump-vcd $(BUILD)/$*_bmc.vcd $< > $(BUILD)/$*_bmc.log 2>&1 \
	  && echo "[FORMAL] $*: bmc PASS" \
	  || { tail -20 $(BUILD)/$*_bmc.log; echo "[FORMAL] $*: bmc FAIL (trace $(BUILD)/$*_bmc.vcd)"; exit 1; }

$(addprefix prove-,$(JOBS)): prove-%: $(BUILD)/fv_%.smt2
	@echo "[FORMAL] $*: k-induction depth $(DEPTH_IND_$*)"
	@$(SMTBMC) -s $(SOLVER) $(SMTOPTS) -i -t $(DEPTH_IND_$*) \
	    --dump-vcd $(BUILD)/$*_ind.vcd $< > $(BUILD)/$*_ind.log 2>&1 \
	  && echo "[FORMAL] $*: prove PASS (unbounded)" \
	  || { tail -20 $(BUILD)/$*_ind.log; echo "[FORMAL] $*: induction FAIL (trace $(BUILD)/$*_ind.vcd)"; exit 1; }

$(addprefix cover-,$(JOBS)): cover-%: $(BUILD)/fv_%.smt2
	@echo "[FORMAL] $*: cover depth $(DEPTH_COV_$*)"
	@$(SMTBMC) -s $(SOLVER) $(SMTOPTS) -c -t $(DEPTH_COV_$*) \
	    --dump-vcd $(BUILD)/$*_cover%.vcd $< > $(BUILD)/$*_cover.log 2>&1 \
	  && echo "[FORMAL] $*: cover PASS (all reached)" \
	  || { tail -20 $(BUILD)/$*_cover.log; echo "[FORMAL] $*: cover FAIL"; exit 1; }

clean:
	rm -rf $(BUILD)
