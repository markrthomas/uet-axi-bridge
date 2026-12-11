# =============================================================================
# dv/uvm/vcs — single-file UVM env (uet_uvm_tb.sv) for Synopsys VCS.
#
#   make run        compile with VCS + its built-in UVM, run every test in TESTS
#                   (uet_rand_test once per seed in SEEDS); each run must print
#                   "UVM PASS" with 0 UVM_ERROR / UVM_FATAL
#   make run COV=1  + code / assertion coverage (-cm), merged report with urg
#   make vlt-check  build and run the same file on Verilator >= 5.030 with
#                   Accellera uvm-core: a portability check where VCS is not
#                   installed (covergroups / SVA are what Verilator supports).
#                   Needs z3 or cvc5 on PATH: Verilator's randomize() solver.
#
# No `vcs` on PATH: `run` prints "n/a" and exits 0 (a skip, not a pass).
# =============================================================================
VCS       ?= vcs
UVM_OPTS  ?= -ntb_opts uvm-1.2
RTL       := ../../../rtl
RTL_SRCS  := $(RTL)/uet_pkg.sv $(RTL)/uet_csr.sv $(RTL)/uet_rx_parser.sv \
             $(RTL)/uet_axi_dma_wr.sv $(RTL)/uet_pds_tracker.sv $(RTL)/uet_tx_framer.sv \
             $(RTL)/uet_axi_bridge.sv
TB        := uet_uvm_tb.sv
TESTS     ?= uet_ral_test uet_smoke_test uet_err_test uet_abort_test uet_rand_test
SEEDS     ?= 1 2 3
NPKT      ?= 200
COV       ?= 0
CM        := $(if $(filter 1,$(COV)),-cm line+cond+fsm+tgl+assert -cm_dir cov.vdb,)

# shared pass/fail loop: $(1) = command prefix to run one test
define RUN_TESTS
	@mkdir -p logs; fail=0; n=0; \
	for t in $(TESTS); do \
	  seeds=1; case $$t in uet_rand_test|uet_abort_test) seeds="$(SEEDS)";; esac; \
	  for s in $$seeds; do \
	    n=$$((n+1)); log=logs/$${t}_$$s.log; \
	    $(1) +UVM_TESTNAME=$$t +NPKT=$(NPKT) $(2) > $$log 2>&1; \
	    if grep -q "^UVM PASS" $$log && ! grep -Eq "UVM_(ERROR|FATAL) *: *[1-9]" $$log; then \
	      echo "[$(3)] PASS $$t seed=$$s  ($$(grep -o '[0-9]* frames, [0-9]* accepted, [0-9]* committed, [0-9]* write beats, [0-9]* ACKs' $$log | head -1))"; \
	    else echo "[$(3)] FAIL $$t seed=$$s (see dv/uvm/vcs/$$log)"; \
	      grep -E "UVM_(ERROR|FATAL) |Error|SVA" $$log | head -5; fail=$$((fail+1)); fi; \
	  done; \
	done; \
	[ $$fail -eq 0 ] && echo "[$(3)] all $$n runs PASS" || { echo "[$(3)] $$fail of $$n runs FAILED"; exit 1; }
endef

.PHONY: run build vlt-check clean

ifneq ($(shell command -v $(VCS) 2>/dev/null),)
build: simv
simv: $(TB) $(RTL_SRCS)
	$(VCS) -full64 -sverilog $(UVM_OPTS) -timescale=1ns/1ps -assert svaext $(CM) \
	  +incdir+$(RTL) $(RTL_SRCS) $(TB) -top tb_top -o simv -l comp.log

run: simv
	$(call RUN_TESTS,./simv $(CM),+ntb_random_seed=$$s,UVM-VCS)
	@if [ "$(COV)" = 1 ]; then urg -dir cov.vdb -report cov_report && echo "coverage: dv/uvm/vcs/cov_report/dashboard.txt"; fi
else
build run:
	@echo "[UVM-VCS] n/a: no '$(VCS)' on PATH (Synopsys VCS needed); 'make vlt-check' runs this env on Verilator + uvm-core"
endif

# ---- portability check on Verilator + uvm-core (same file, no VCS) ----------
VERILATOR ?= verilator
UVM_HOME  ?= $(abspath ../verilator/uvm-core/src)
VLT_BIN   := obj_vlt/Vtb_top
VLT_FLAGS := --binary --timing -j $(shell nproc 2>/dev/null || echo 2) -Wno-fatal -Wno-lint \
             -Wno-style -Wno-SYMRSVDWORD -Wno-CONSTRAINTIGN -Wno-MISINDENT -Wno-ZERODLY \
             -Wno-COVERIGN +define+UVM_NO_DPI --assert +incdir+$(UVM_HOME) -I$(RTL) \
             --top-module tb_top --Mdir obj_vlt
VLT_NUM   := $(shell $(VERILATOR) --version 2>/dev/null | \
               sed -n 's/^Verilator \([0-9]*\)\.\([0-9]*\).*/\1 \2/p' | \
               awk '{printf "%d", $$1*1000+$$2}')
ifeq ($(shell [ -n "$(VLT_NUM)" ] && [ "$(VLT_NUM)" -ge 5030 ] && echo 1),1)
$(UVM_HOME)/uvm_pkg.sv:                       # clones uvm-core at the pinned ref
	$(MAKE) -C ../verilator $(UVM_HOME)/uvm_pkg.sv UVM_HOME=$(UVM_HOME) VERILATOR=$(VERILATOR)
$(VLT_BIN): $(UVM_HOME)/uvm_pkg.sv $(TB) $(RTL_SRCS)
	$(VERILATOR) $(VLT_FLAGS) $(UVM_HOME)/uvm_pkg.sv $(RTL_SRCS) $(TB) \
	  > vlt_build.log 2>&1 || (tail -40 vlt_build.log; exit 1)
vlt-check: $(VLT_BIN)
	$(call RUN_TESTS,./$(VLT_BIN),+verilator+seed+$$s,UVM-VCS-ON-VLT)
else
vlt-check:
	@echo "[UVM-VCS-ON-VLT] n/a: needs Verilator >= 5.030 for uvm-core (found: $$($(VERILATOR) --version 2>/dev/null || echo none))"
endif

clean:
	rm -rf simv simv.daidir csrc comp.log ucli.key vc_hdrs.h cov.vdb cov_report logs \
	       obj_vlt vlt_build.log
