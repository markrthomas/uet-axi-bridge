# =============================================================================
# uet-axi-bridge — root DV gate. Standard targets per ~/proj/DV_STANDARDS.md.
#
# lint + sim (cocotb directed bench on Icarus) and stress (randomized cocotb
# bench vs. a Python golden model) are real and cover the full v1 datapath.
# coverage / formal print an "n/a" stub and exit 0 (the Verilator C++ coverage
# harness and SymbiYosys .sby files are not authored yet — see docs/PLAN.md).
# A stub is not a pass.
# =============================================================================

VERILATOR ?= verilator
SBY       ?= sby

RTL_DIR  := rtl
TOP      := uet_axi_bridge
RTL_SRCS := $(RTL_DIR)/uet_pkg.sv $(RTL_DIR)/uet_csr.sv \
            $(RTL_DIR)/uet_rx_parser.sv $(RTL_DIR)/uet_axi_dma_wr.sv \
            $(RTL_DIR)/uet_pds_tracker.sv $(RTL_DIR)/uet_tx_framer.sv \
            $(RTL_DIR)/uet_axi_bridge.sv

.PHONY: default help lint sim regress coverage formal stress ci cocotb clean

default: help

help:
	@echo "uet-axi-bridge — targets:"
	@echo "  lint       Verilator --lint-only -Wall on rtl/"
	@echo "  sim        cocotb directed bench on Icarus (CSR + RX parser)"
	@echo "  regress    lint + sim  — the fast CI gate"
	@echo "  coverage   Verilator --coverage C++ harness -> coverage.info (lcov)"
	@echo "  formal     SymbiYosys BMC + cover on key modules   (n/a stub in v1)"
	@echo "  stress     randomized cocotb bench vs. a Python golden model"
	@echo "  ci         regress + coverage + formal"
	@echo "  clean      remove build artifacts"

lint:
	$(VERILATOR) --lint-only -Wall -I$(RTL_DIR) --top-module $(TOP) $(RTL_SRCS)
	@echo "lint: OK"

sim: cocotb

cocotb:
	$(MAKE) -C dv/cocotb smoke

regress: lint sim
	@echo "regress: OK"

COV_FLOOR ?= 80

coverage:
	@if command -v $(VERILATOR) >/dev/null 2>&1; then \
	  $(MAKE) -C dv/verilator run && \
	  verilator_coverage --write-info coverage.info dv/verilator/coverage.dat >/dev/null && \
	  echo "[COVERAGE] coverage.info written (lcov)"; \
	  awk -F, '/^DA:/{t++; if($$2+0>0)h++} END{if(t)printf "[COVERAGE] line coverage: %d/%d = %.1f%% (aspirational floor %s%%)\n",h,t,100*h/t,"$(COV_FLOOR)"}' coverage.info; \
	else \
	  echo "[COVERAGE] n/a: $(VERILATOR) not found; install Verilator to run coverage"; \
	fi

formal:
	@if command -v $(SBY) >/dev/null 2>&1; then \
	  echo "[FORMAL] n/a: no .sby files yet (CSR handshake + PSN-scoreboard invariants planned, docs/PLAN.md)"; \
	else \
	  echo "[FORMAL] $(SBY) not found; install SymbiYosys to run formal (none authored yet)"; \
	fi

stress:
	$(MAKE) -C dv/cocotb smoke MODULE=test_uet_stress

ci: regress coverage formal
	@echo "ci: OK"

clean:
	$(MAKE) -C dv/cocotb clean
	$(MAKE) -C dv/verilator clean
	rm -rf obj_dir coverage.info coverage.dat
	find . -name '__pycache__' -type d -prune -exec rm -rf {} + 2>/dev/null || true
	@echo "clean: OK"
