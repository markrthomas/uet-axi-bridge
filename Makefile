# =============================================================================
# uet-axi-bridge — root DV gate. Standard targets per ~/proj/DV_STANDARDS.md.
#
# lint + sim (cocotb directed bench on Icarus), stress (randomized cocotb bench
# vs. a Python golden model), coverage (Verilator C++ harness -> lcov) and
# formal (yosys-smtbmc BMC + k-induction + cover on uet_csr, uet_pds_tracker
# and uet_axi_dma_wr, dv/formal/) are all real. coverage / formal print "n/a" and
# exit 0 only when their tools are missing — a stub is not a pass.
# =============================================================================

VERILATOR ?= verilator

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
	@echo "  formal     BMC + k-induction + cover: CSR, PSN scoreboard, DMA write engine"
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
	@if command -v yosys >/dev/null 2>&1 && command -v yosys-smtbmc >/dev/null 2>&1 \
	    && command -v z3 >/dev/null 2>&1; then \
	  $(MAKE) -C dv/formal; \
	else \
	  echo "[FORMAL] n/a: needs yosys, yosys-smtbmc and z3 (Ubuntu: apt-get install yosys z3)"; \
	fi

stress:
	$(MAKE) -C dv/cocotb smoke MODULE=test_uet_stress

ci: regress coverage formal
	@echo "ci: OK"

clean:
	$(MAKE) -C dv/cocotb clean
	$(MAKE) -C dv/verilator clean
	$(MAKE) -C dv/formal clean
	rm -rf obj_dir coverage.info coverage.dat
	find . -name '__pycache__' -type d -prune -exec rm -rf {} + 2>/dev/null || true
	@echo "clean: OK"
