# =============================================================================
# dv/uvm/verilator — UVM env for uet_axi_bridge on Verilator --timing, with
# Accellera uvm-core (IEEE 1800.2-2020 line, the commit eth-dj-to-pcie-pipe-
# bridge pins). Same flow as that repo's dv/uvm.
#
#   make run      build once, run every test in TESTS (uet_rand_test once per
#                 seed in SEEDS); each run must print "UVM PASS" with 0 UVM_ERROR
#   make build    just the binary
#
# Needs a UVM-capable Verilator (>= 5.030; 5.050 is what CI builds). Ubuntu's
# apt Verilator 5.020 cannot compile uvm-core: without one the target prints
# "n/a" and exits 0 (a skip, not a pass). Keep VERILATOR_ROOT unset.
# UVM_HOME: path to uvm-core/src; if unset, uvm-core is cloned at UVM_REF into
# ./uvm-core (git-ignored). Built with +define+UVM_NO_DPI.
# =============================================================================
VERILATOR ?= verilator
UVM_REPO  ?= https://github.com/accellera-official/uvm-core
UVM_REF   ?= 78c06547a2a0a29b3dc9dcafae62b75b2ff61544
UVM_HOME  ?= $(abspath uvm-core/src)
RTL       := ../../../rtl
RTL_SRCS  := $(RTL)/uet_pkg.sv $(RTL)/uet_csr.sv $(RTL)/uet_rx_parser.sv \
             $(RTL)/uet_axi_dma_wr.sv $(RTL)/uet_pds_tracker.sv $(RTL)/uet_tx_framer.sv \
             $(RTL)/uet_axi_bridge.sv
TB_SRCS   := uet_bus_if.sv uet_uvm_pkg.sv tb_top.sv
JOBS      ?= $(shell nproc 2>/dev/null || echo 2)
TESTS     ?= uet_smoke_test uet_err_test uet_abort_test uet_perf_test uet_rand_test
SEEDS     ?= 1 2 3
NPKT      ?= 200
BIN       := obj_dir/Vtb_top
VFLAGS    := --binary --timing -j $(JOBS) -Wno-fatal -Wno-lint -Wno-style \
             -Wno-SYMRSVDWORD -Wno-CONSTRAINTIGN -Wno-MISINDENT -Wno-ZERODLY \
             +define+UVM_NO_DPI --assert +incdir+$(UVM_HOME) -I$(RTL) --top-module tb_top

# "5.050 2025-..." -> 5050 ; UVM needs >= 5.030
VLT_NUM := $(shell $(VERILATOR) --version 2>/dev/null | \
             sed -n 's/^Verilator \([0-9]*\)\.\([0-9]*\).*/\1 \2/p' | \
             awk '{printf "%d", $$1*1000+$$2}')
VLT_OK  := $(shell [ -n "$(VLT_NUM)" ] && [ "$(VLT_NUM)" -ge 5030 ] && echo 1)

.PHONY: run build clean

ifeq ($(VLT_OK),1)
build: $(BIN)

$(UVM_HOME)/uvm_pkg.sv:
	git clone -q $(UVM_REPO) uvm-core && git -C uvm-core checkout -q $(UVM_REF)

$(BIN): $(UVM_HOME)/uvm_pkg.sv $(TB_SRCS) $(RTL_SRCS)
	$(VERILATOR) $(VFLAGS) $(UVM_HOME)/uvm_pkg.sv $(RTL_SRCS) $(TB_SRCS) \
	  > build.log 2>&1 || (tail -40 build.log; exit 1)

run: $(BIN)
	@mkdir -p logs; fail=0; n=0; \
	for t in $(TESTS); do \
	  seeds=1; case $$t in uet_rand_test|uet_abort_test) seeds="$(SEEDS)";; esac; \
	  for s in $$seeds; do \
	    n=$$((n+1)); log=logs/$${t}_$$s.log; \
	    ./$(BIN) +UVM_TESTNAME=$$t +verilator+seed+$$s +NPKT=$(NPKT) > $$log 2>&1; \
	    if grep -q "^UVM PASS" $$log && ! grep -Eq "UVM_(ERROR|FATAL) *: *[1-9]" $$log; then \
	      echo "[UVM-VLT] PASS $$t seed=$$s  ($$(grep -o '[0-9]* frames, [0-9]* accepted, [0-9]* committed' $$log | head -1))"; \
	    else echo "[UVM-VLT] FAIL $$t seed=$$s (see dv/uvm/verilator/$$log)"; \
	      grep -E "UVM_(ERROR|FATAL) " $$log | head -5; fail=$$((fail+1)); fi; \
	  done; \
	done; \
	[ $$fail -eq 0 ] && echo "[UVM-VLT] all $$n runs PASS" || { echo "[UVM-VLT] $$fail of $$n runs FAILED"; exit 1; }
else
build run:
	@echo "[UVM-VLT] n/a: needs Verilator >= 5.030 for uvm-core (found: $$($(VERILATOR) --version 2>/dev/null || echo none)); set VERILATOR=..."
endif

clean:
	rm -rf obj_dir logs build.log
