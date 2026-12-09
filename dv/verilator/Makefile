# Verilator C++ coverage harness for uet_axi_bridge (invoked by the repo-root
# Makefile's `coverage` target). Builds + runs sim_main.cpp under --coverage and
# leaves coverage.dat in this directory; the root target turns it into
# coverage.info (lcov) at the repo root.

VERILATOR ?= verilator
RTL_DIR   := $(abspath ../../rtl)
TOP       := uet_axi_bridge
OBJ_DIR   := obj_dir

RTL_SRCS  := uet_pkg.sv uet_csr.sv uet_rx_parser.sv uet_axi_dma_wr.sv \
             uet_pds_tracker.sv uet_tx_framer.sv uet_axi_bridge.sv
VSRCS     := $(addprefix $(RTL_DIR)/,$(RTL_SRCS))

VFLAGS := --cc --exe --build --coverage -Wall -Wno-fatal \
          -I$(RTL_DIR) --top-module $(TOP)

.PHONY: all run build clean
all: run

build: $(OBJ_DIR)/V$(TOP)

$(OBJ_DIR)/V$(TOP): sim_main.cpp $(VSRCS)
	$(VERILATOR) $(VFLAGS) $(VSRCS) sim_main.cpp -o V$(TOP)

run: build
	rm -f coverage.dat
	./$(OBJ_DIR)/V$(TOP)

clean:
	rm -rf $(OBJ_DIR) coverage.dat
