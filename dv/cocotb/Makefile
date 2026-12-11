# cocotb runner for uet_axi_bridge (invoked by the repo-root Makefile).
# Directed bench on Icarus (cocotb 1.9.2). Select one test with TESTCASE=<name>;
# dump waves with WAVES=1 (see below and dv/waves/README.md).

TOPLEVEL_LANG = verilog
SIM          ?= icarus

RTL_DIR = $(abspath ../../rtl)
# Package first (include-guarded), then leaf modules, then the top.
VERILOG_SOURCES = \
    $(RTL_DIR)/uet_pkg.sv \
    $(RTL_DIR)/uet_csr.sv \
    $(RTL_DIR)/uet_rx_parser.sv \
    $(RTL_DIR)/uet_axi_dma_wr.sv \
    $(RTL_DIR)/uet_pds_tracker.sv \
    $(RTL_DIR)/uet_tx_framer.sv \
    $(RTL_DIR)/uet_axi_bridge.sv

TOPLEVEL = uet_axi_bridge
MODULE  ?= test_uet_bridge,test_uet_ack

# Pick a cocotb-capable Icarus (>= 12); honour an explicit ICARUS_BIN_DIR.
export ICARUS_BIN_DIR ?= $(shell \
	best=""; fallback=""; \
	for d in $$(command -v iverilog 2>/dev/null | xargs -r dirname) "$$HOME/.local/bin" /usr/local/bin /usr/bin; do \
	  iv="$$d/iverilog"; [ -x "$$iv" ] || continue; \
	  [ -z "$$fallback" ] && fallback="$$d"; \
	  maj=$$("$$iv" -V 2>/dev/null | sed -n '1s/.*version \([0-9][0-9]*\)\..*/\1/p'); \
	  if [ -n "$$maj" ] && [ "$$maj" -ge 12 ] 2>/dev/null; then best="$$d"; break; fi; \
	done; \
	echo "$${best:-$${fallback:-/usr/bin}}")

# Build the VPI against the same interpreter that imports the testbench.
SIM_CMD_PREFIX    := env -u VIRTUAL_ENV -u PYTHONHOME
export PYGPI_PYTHON_BIN := $(shell cocotb-config --python-bin)
export PYTHON_BIN       := $(shell cocotb-config --python-bin)

export PYTHONPATH := $(abspath .):$(PYTHONPATH)

# Icarus needs SystemVerilog turned on; -I resolves `include "uet_pkg.sv"`.
COMPILE_ARGS += -g2012 -I $(RTL_DIR)

# WAVES=1: VCD of the whole design via dv/waves/wave_dump.sv, one file per
# run (wave_build/<TESTCASE, or "all">.vcd; WAVE_FILE overrides). Built in its
# own wave_build/ so toggling WAVES never reuses a sim.vvp compiled without the
# dump module. cocotb's own WAVES handling (a single <toplevel>.fst that every
# test overwrites) is switched off in favour of this.
ifeq ($(WAVES),1)
override WAVES := 0
SIM_BUILD := wave_build
WAVE_FILE ?= $(SIM_BUILD)/$(if $(TESTCASE),$(TESTCASE),all).vcd
VERILOG_SOURCES += $(abspath ../waves/wave_dump.sv)
COMPILE_ARGS += -s uet_wave_dump
PLUSARGS += +dumpfile=$(abspath $(WAVE_FILE))
endif

ifdef TESTCASE
export TESTCASE
endif

# Randomized stress knobs (honoured by test_uet_stress.py).
ifdef SEED
export SEED
endif
ifdef STRESS_N
export STRESS_N
endif

.PHONY: smoke
smoke:
	rm -f results.xml
	$(MAKE) sim
	python3 check_results.py results.xml

include $(shell cocotb-config --makefiles)/Makefile.sim

clean::
	rm -rf sim_build wave_build __pycache__ results.xml
