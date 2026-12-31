# Verilator C++ coverage harness for uet_axi_bridge (invoked by the repo-root
# Makefile's `coverage` target). Builds + runs sim_main.cpp under --coverage and
# leaves coverage.dat in this directory; the root target turns it into
# coverage.info (lcov) at the repo root.
# `make trace` builds the same harness with --trace-fst instead (own obj dir,
# no coverage) and writes trace.fst here — the waves of everything it drives.
# `make perf` builds it optimized, without coverage or trace, once per
# DMA_OUTSTANDING value in PERF_OUTS (obj_dir_perf_<N>/), runs the throughput
# sweep (+perf) on each (perf_<N>.csv here) and checks every point against the
# timing model in perf_report.py.

VERILATOR ?= verilator
RTL_DIR   := $(abspath ../../rtl)
TOP       := uet_axi_bridge
OBJ_DIR   := obj_dir

RTL_SRCS  := uet_pkg.sv uet_csr.sv uet_rx_parser.sv uet_axi_dma_wr.sv \
             uet_pds_tracker.sv uet_tx_framer.sv uet_axi_bridge.sv
VSRCS     := $(addprefix $(RTL_DIR)/,$(RTL_SRCS))

VFLAGS := --cc --exe --build --coverage -Wall -Wno-fatal \
          -I$(RTL_DIR) --top-module $(TOP)

TRACE_DIR := obj_dir_trace
TFLAGS    := --cc --exe --build --trace-fst -Wall -Wno-fatal \
             -I$(RTL_DIR) --top-module $(TOP)

PERF_OUTS ?= 1 4 8
PFLAGS    := --cc --exe --build -O3 -Wall -Wno-fatal -CFLAGS -O2 \
             -I$(RTL_DIR) --top-module $(TOP)

.PHONY: all run build clean trace perf
all: run

build: $(OBJ_DIR)/V$(TOP)

$(OBJ_DIR)/V$(TOP): sim_main.cpp $(VSRCS)
	$(VERILATOR) $(VFLAGS) $(VSRCS) sim_main.cpp -o V$(TOP)

run: build
	rm -f coverage.dat
	./$(OBJ_DIR)/V$(TOP)

$(TRACE_DIR)/V$(TOP): sim_main.cpp $(VSRCS)
	$(VERILATOR) $(TFLAGS) --Mdir $(TRACE_DIR) $(VSRCS) sim_main.cpp -o V$(TOP)

trace: $(TRACE_DIR)/V$(TOP)
	rm -f trace.fst
	./$(TRACE_DIR)/V$(TOP)

obj_dir_perf_%/V$(TOP): sim_main.cpp $(VSRCS)
	$(VERILATOR) $(PFLAGS) -GDMA_OUTSTANDING=$* --Mdir obj_dir_perf_$* $(VSRCS) sim_main.cpp -o V$(TOP)

perf: $(foreach n,$(PERF_OUTS),obj_dir_perf_$(n)/V$(TOP))
	@for n in $(PERF_OUTS); do \
	  rm -f perf.csv; ./obj_dir_perf_$$n/V$(TOP) +perf +outstanding=$$n > /dev/null || exit 1; \
	  mv perf.csv perf_$$n.csv; echo "perf: DMA_OUTSTANDING=$$n -> dv/verilator/perf_$$n.csv"; \
	done
	python3 perf_report.py $(foreach n,$(PERF_OUTS),perf_$(n).csv)

clean:
	rm -rf $(OBJ_DIR) $(TRACE_DIR) obj_dir_perf_* coverage.dat trace.fst perf*.csv
