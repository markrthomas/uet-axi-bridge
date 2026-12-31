// =============================================================================
// dv/uvm/vcs/uet_uvm_tb.sv — single-file UVM environment for uet_axi_bridge,
// written for Synopsys VCS with its built-in UVM (-ntb_opts uvm-1.2; also
// IEEE 1800.2). Everything except the RTL is in this file:
//
//   uet_tb_if        all DUT ports, clocking blocks per agent, SVA on every
//                    DUT-driven handshake (VALID held, payload stable)
//   uet_tb_pkg       cfg, constrained-random items, agents (AXI4-Lite master,
//                    RX AXI4-Stream driver/monitor, reactive AXI4 write slave,
//                    TX ACK / NACK monitor), UVM register model + adapter, reference
//                    model / scoreboard, covergroups, sequences, tests
//   tb_top           clock, reset, DUT, config_db, run_test()
//
// Tests (+UVM_TESTNAME=):
//   uet_smoke_test   in-order good packets
//   uet_err_test     every drop / abort kind between good packets
//   uet_abort_test   truncated frames under W back-pressure (abort mid-burst),
//                    TX 10 % ready so NACKs queue and drop
//   uet_rand_test    constrained-random mix, out-of-order PSNs, random
//                    back-pressure on every channel (+NPKT=<n>)
//   uet_ral_test     uvm_reg_hw_reset_seq + uvm_reg_bit_bash_seq on the CSRs
//
// Checks: every strobed AXI write byte belongs to the packet being written,
// lies in its target range and carries its payload byte; every accepted,
// whole packet is written completely; dropped packets write nothing; the ACK
// sequence follows the PSN-window model (coalescing allowed, last ACK = final
// state); every NACK is one the model raised (R_Key, bounds, truncated, PSN
// ahead of the window), in per-reason order, gaps allowed, and NACK_CNT's sent
// + dropped equals the model's count; AXI burst rules (size, INCR, 4 KB, WLAST);
// final CSRs via the RAL.
//
// Run: make -C dv/uvm/vcs (needs `vcs` on PATH). Research/DV model.
// =============================================================================
`timescale 1ns/1ps
`include "uvm_macros.svh"

// =============================================================================
interface uet_tb_if (input logic clk);
  logic         rst_n;
  // AXI4-Lite CSR slave
  logic [11:0]  s_axil_awaddr;  logic s_axil_awvalid; logic s_axil_awready;
  logic [31:0]  s_axil_wdata;   logic [3:0] s_axil_wstrb;
  logic         s_axil_wvalid;  logic s_axil_wready;
  logic [1:0]   s_axil_bresp;   logic s_axil_bvalid;  logic s_axil_bready;
  logic [11:0]  s_axil_araddr;  logic s_axil_arvalid; logic s_axil_arready;
  logic [31:0]  s_axil_rdata;   logic [1:0] s_axil_rresp;
  logic         s_axil_rvalid;  logic s_axil_rready;
  // RX AXI4-Stream (MAC -> bridge)
  logic [511:0] rx_tdata;  logic [63:0] rx_tkeep;
  logic         rx_tvalid; logic rx_tready; logic rx_tlast;
  // TX AXI4-Stream (bridge -> MAC, ACKs)
  logic [511:0] tx_tdata;  logic [63:0] tx_tkeep;
  logic         tx_tvalid; logic tx_tready; logic tx_tlast;
  // AXI4 write master (bridge -> host memory)
  logic [63:0]  awaddr; logic [7:0] awlen; logic [2:0] awsize; logic [1:0] awburst;
  logic         awvalid; logic awready;
  logic [511:0] wdata;  logic [63:0] wstrb; logic wlast; logic wvalid; logic wready;
  logic [1:0]   bresp;  logic bvalid; logic bready;

  default clocking mon_cb @(posedge clk);
    default input #1step;
    input rst_n,
          s_axil_awaddr, s_axil_awvalid, s_axil_awready, s_axil_wdata, s_axil_wstrb,
          s_axil_wvalid, s_axil_wready, s_axil_bresp, s_axil_bvalid, s_axil_bready,
          s_axil_araddr, s_axil_arvalid, s_axil_arready, s_axil_rdata, s_axil_rresp,
          s_axil_rvalid, s_axil_rready,
          rx_tdata, rx_tkeep, rx_tvalid, rx_tready, rx_tlast,
          tx_tdata, tx_tkeep, tx_tvalid, tx_tready, tx_tlast,
          awaddr, awlen, awsize, awburst, awvalid, awready,
          wdata, wstrb, wlast, wvalid, wready, bresp, bvalid, bready;
  endclocking

  // Agents sample through the clocking blocks (inputs, #1step) and drive the
  // interface with plain nonblocking assignments made right after a clocking
  // event: a value driven at edge N is seen by the DUT at edge N+1, and an item
  // that arrives later in the same time step (sequencer handshake) still lands
  // on the next edge, identically on every simulator.
  clocking axil_cb @(posedge clk);
    default input #1step;
    input rst_n, s_axil_awready, s_axil_wready, s_axil_bresp, s_axil_bvalid,
          s_axil_arready, s_axil_rdata, s_axil_rresp, s_axil_rvalid;
  endclocking

  clocking rx_cb @(posedge clk);
    default input #1step;
    input rx_tready;
  endclocking

  clocking mem_cb @(posedge clk);
    default input #1step;
    input rst_n, awaddr, awlen, awsize, awburst, awvalid, awready, wdata, wstrb, wlast,
          wvalid, wready, bvalid, bready;
  endclocking

  // ---- SVA: DUT-driven handshakes hold VALID and payload until accepted ------
  property p_hold(v, r, logic [1023:0] pay);
    @(posedge clk) disable iff (!rst_n) v && !r |=> v && $stable(pay);
  endproperty
  a_axil_b : assert property (p_hold(s_axil_bvalid, s_axil_bready, {1022'(0), s_axil_bresp}))
             else $error("SVA: AXI4-Lite B not held");
  a_axil_r : assert property (p_hold(s_axil_rvalid, s_axil_rready, {990'(0), s_axil_rresp, s_axil_rdata}))
             else $error("SVA: AXI4-Lite R not held");
  a_aw     : assert property (p_hold(awvalid, awready, {949'(0), awburst, awsize, awlen, awaddr}))
             else $error("SVA: AW not held");
  a_w      : assert property (p_hold(wvalid, wready, {wlast, wstrb, wdata, 447'(0)}))
             else $error("SVA: W not held");
  a_tx     : assert property (p_hold(tx_tvalid, tx_tready, {tx_tlast, tx_tkeep, tx_tdata, 447'(0)}))
             else $error("SVA: TX stream not held");
  a_rx_rdy : assert property (@(posedge clk) disable iff (!rst_n) !$isunknown(rx_tready))
             else $error("SVA: rx_tready X");
endinterface

// =============================================================================
package uet_tb_pkg;
  import uvm_pkg::*;

  localparam int CSR_CTRL = 'h00, CSR_STATUS = 'h04, CSR_MR_BASE_LO = 'h08,
                 CSR_MR_BASE_HI = 'h0C, CSR_MR_LEN = 'h10, CSR_MR_RKEY = 'h14,
                 CSR_BASE_PSN = 'h18, CSR_RX_PKT_CNT = 'h1C, CSR_ID = 'h20,
                 CSR_EXP_PSN = 'h24, CSR_COMMIT_CNT = 'h28,
                 CSR_NACK_CNT = 'h2C;
  localparam bit [31:0] UET_ID = 32'h5545_5401;
  localparam int HDR = 74;
  localparam bit [47:0] PEER_MAC = 48'h02_00_00_00_00_01, OUR_MAC = 48'h02_00_00_00_00_02;
  localparam bit [31:0] PEER_IP  = 32'h0A00_0001,         OUR_IP  = 32'h0A00_0002;
  localparam bit [15:0] PEER_PORT = 16'hC001;

  typedef byte unsigned bytes_t[$];

  // ============================================================= configuration
  class uet_cfg extends uvm_object;
    rand bit [63:0]   mr_base;
    rand bit [31:0]   mr_len;
    rand bit [31:0]   rkey;
    rand bit [15:0]   base_psn;
    rand int unsigned rx_valid_pct, aw_ready_pct, w_ready_pct, tx_ready_pct, b_delay_max;
    constraint c_mr  { mr_base[5:0] == 0; mr_base[63:40] == 0; mr_base != 0;
                       mr_len inside {[32'h4000 : 32'h40000]}; mr_len[11:0] == 0; }
    constraint c_bp  { rx_valid_pct inside {[40:100]}; aw_ready_pct inside {[30:100]};
                       w_ready_pct  inside {[30:100]}; tx_ready_pct inside {[20:100]};
                       b_delay_max  inside {[0:12]}; }
    `uvm_object_utils_begin(uet_cfg)
      `uvm_field_int(mr_base, UVM_DEFAULT | UVM_HEX)
      `uvm_field_int(mr_len,  UVM_DEFAULT | UVM_HEX)
      `uvm_field_int(rkey,    UVM_DEFAULT | UVM_HEX)
      `uvm_field_int(base_psn, UVM_DEFAULT | UVM_DEC)
      `uvm_field_int(rx_valid_pct, UVM_DEFAULT | UVM_DEC)
      `uvm_field_int(aw_ready_pct, UVM_DEFAULT | UVM_DEC)
      `uvm_field_int(w_ready_pct,  UVM_DEFAULT | UVM_DEC)
      `uvm_field_int(tx_ready_pct, UVM_DEFAULT | UVM_DEC)
      `uvm_field_int(b_delay_max,  UVM_DEFAULT | UVM_DEC)
    `uvm_object_utils_end
    function new(string name = "uet_cfg"); super.new(name); endfunction
    function void no_backpressure();
      rx_valid_pct = 100; aw_ready_pct = 100; w_ready_pct = 100; tx_ready_pct = 100;
      b_delay_max = 0;
    endfunction
  endclass

  // ===================================================================== items
  typedef enum { PK_GOOD, PK_BAD_RKEY, PK_OOB, PK_WRAP, PK_IPLEN, PK_TRUNC, PK_LONG,
                 PK_RUNT, PK_NOTUET, PK_DUP, PK_AHEAD } pk_kind_e;

  class uet_pkt_item extends uvm_sequence_item;
    // knobs the sequence sets before randomize()
    bit [31:0]          mr_len;
    int unsigned        max_len = 600;
    int unsigned        w_good = 1, w_err = 0, w_trunc = 0, w_misc = 0;

    rand pk_kind_e      kind;
    rand int unsigned   len;
    rand bit [63:0]     offset;
    rand bit            near_4k;
    rand int            ip_delta;     // PK_IPLEN: ip_len = 60 + len + ip_delta
    rand int unsigned   cut;          // PK_TRUNC / PK_RUNT: frame bytes sent
    rand int unsigned   extra;        // PK_LONG: bytes beyond 74 + len
    bit [15:0]          psn;
    bit [31:0]          rkey;
    byte unsigned       payload[];

    constraint c_kind {
      kind dist { PK_GOOD := w_good,
                  [PK_BAD_RKEY : PK_IPLEN] :/ w_err,
                  PK_TRUNC := w_trunc,
                  [PK_LONG : PK_AHEAD] :/ w_misc };
    }
    constraint c_len   { len <= max_len; len < mr_len;
                         kind == PK_TRUNC -> len > 0; }
    constraint c_off   { solve kind before offset; solve len before offset;
                         kind == PK_OOB  -> offset + len > mr_len && offset <= mr_len;
                         kind == PK_WRAP -> offset > 64'hFFFF_FFFF_FFFF_FF00;
                         !(kind inside {PK_OOB, PK_WRAP}) -> offset <= mr_len && offset + len <= mr_len;
                         (near_4k && !(kind inside {PK_OOB, PK_WRAP})) ->
                           (offset % 4096) >= 4096 - (len < 512 ? len : 512); }
    constraint c_ip    { kind == PK_IPLEN -> ip_delta inside {[-9:-1], [1:9]};
                         kind != PK_IPLEN -> ip_delta == 0; }
    constraint c_cut   { kind == PK_TRUNC -> cut inside {[65 : HDR + len - 1]};
                         kind == PK_RUNT  -> cut inside {[1:64]};
                         !(kind inside {PK_TRUNC, PK_RUNT}) -> cut == 0; }
    constraint c_extra { kind == PK_LONG -> extra inside {[1:130]};
                         kind != PK_LONG -> extra == 0; }

    `uvm_object_utils_begin(uet_pkt_item)
      `uvm_field_enum(pk_kind_e, kind, UVM_DEFAULT)
      `uvm_field_int(psn,    UVM_DEFAULT | UVM_DEC)
      `uvm_field_int(len,    UVM_DEFAULT | UVM_DEC)
      `uvm_field_int(offset, UVM_DEFAULT | UVM_HEX)
      `uvm_field_int(cut,    UVM_DEFAULT | UVM_DEC)
    `uvm_object_utils_end
    function new(string name = "uet_pkt_item"); super.new(name); endfunction

    function void post_randomize();
      payload = new[len];
      foreach (payload[i]) payload[i] = $urandom;
    endfunction

    function void build(output bytes_t f);
      bit [15:0] il = 16'(60 + int'(len) + ip_delta);
      bit [15:0] dport = (kind == PK_NOTUET) ? 16'h12BA : 16'h12B9;  // 0x12B9 = 4793 UET
      bit [31:0] rk = (kind == PK_BAD_RKEY) ? rkey ^ 32'h1 : rkey;
      byte unsigned h[HDR] = '{default: 8'h00};
      for (int i = 0; i < 6; i++) begin
        h[i] = OUR_MAC[8*(5-i) +: 8]; h[6 + i] = PEER_MAC[8*(5-i) +: 8];
      end
      h[12] = 8'h08; h[14] = 8'h45; h[16] = il[15:8]; h[17] = il[7:0];
      h[22] = 8'd64; h[23] = 8'h11;
      for (int i = 0; i < 4; i++) begin
        h[26 + i] = PEER_IP[8*(3-i) +: 8]; h[30 + i] = OUR_IP[8*(3-i) +: 8];
      end
      {h[34], h[35]} = PEER_PORT; {h[36], h[37]} = dport;
      h[42] = 8'h12; {h[44], h[45]} = psn;
      h[50] = 8'h01; h[51] = 8'h03; h[53] = psn[7:0];
      {h[54], h[55], h[56], h[57]} = rk;
      {h[58], h[59], h[60], h[61], h[62], h[63], h[64], h[65]} = offset;
      {h[66], h[67], h[68], h[69]} = len;
      f = {};
      foreach (h[i]) f.push_back(h[i]);
      foreach (payload[i]) f.push_back(payload[i]);
      repeat (extra) f.push_back($urandom);
      if (cut > 0) while (f.size() > cut) void'(f.pop_back());
    endfunction
  endclass

  class axil_item extends uvm_sequence_item;
    rand bit        write;
    rand bit [11:0] addr;
    rand bit [31:0] data;
    bit      [1:0]  resp;
    `uvm_object_utils_begin(axil_item)
      `uvm_field_int(write, UVM_DEFAULT)
      `uvm_field_int(addr,  UVM_DEFAULT | UVM_HEX)
      `uvm_field_int(data,  UVM_DEFAULT | UVM_HEX)
    `uvm_object_utils_end
    function new(string name = "axil_item"); super.new(name); endfunction
  endclass

  class rx_frame extends uvm_object;
    `uvm_object_utils(rx_frame)
    bytes_t      b;
    int unsigned epoch;                 // 0: runt (never reached beat 1)
    function new(string name = "rx_frame"); super.new(name); endfunction
  endclass

  class wr_beat extends uvm_object;
    `uvm_object_utils(wr_beat)
    bit [63:0]  addr;                   // 64 B-aligned
    bit [511:0] data;
    bit [63:0]  strb;
    bit [7:0]   awlen;
    bit         first;                  // first beat of its burst
    function new(string name = "wr_beat"); super.new(name); endfunction
  endclass

  class ack_frame extends uvm_object;
    `uvm_object_utils(ack_frame)
    bit [511:0] d;
    function new(string name = "ack_frame"); super.new(name); endfunction
  endclass

  class epoch_evt extends uvm_object;
    `uvm_object_utils(epoch_evt)
    function new(string name = "epoch_evt"); super.new(name); endfunction
  endclass

  // ============================================================== register model
  class uet_reg extends uvm_reg;
    `uvm_object_utils(uet_reg)
    uvm_reg_field f;
    function new(string name = "uet_reg"); super.new(name, 32, UVM_NO_COVERAGE); endfunction
    function void setup(string access, uvm_reg_data_t rst, bit volatile = 0);
      f = uvm_reg_field::type_id::create("f");
      f.configure(this, 32, 0, access, volatile, rst, 1, 1, 1);
    endfunction
  endclass

  class uet_ctrl_reg extends uvm_reg;
    `uvm_object_utils(uet_ctrl_reg)
    rand uvm_reg_field enable, soft_reset, nack_dis;
    function new(string name = "uet_ctrl_reg"); super.new(name, 32, UVM_NO_COVERAGE); endfunction
    function void build();
      enable     = uvm_reg_field::type_id::create("enable");
      soft_reset = uvm_reg_field::type_id::create("soft_reset");
      enable.configure(this, 1, 0, "RW", 0, 0, 1, 1, 0);
      soft_reset.configure(this, 1, 1, "WO", 1, 0, 1, 1, 0);   // self-clearing pulse
      nack_dis   = uvm_reg_field::type_id::create("nack_dis");
      nack_dis.configure(this, 1, 2, "RW", 0, 0, 1, 1, 0);
    endfunction
  endclass

  class uet_status_reg extends uvm_reg;
    `uvm_object_utils(uet_status_reg)
    uvm_reg_field active, rkey_err, bounds_err, trunc_err;
    function new(string name = "uet_status_reg"); super.new(name, 32, UVM_NO_COVERAGE); endfunction
    function void build();
      active     = uvm_reg_field::type_id::create("active");
      rkey_err   = uvm_reg_field::type_id::create("rkey_err");
      bounds_err = uvm_reg_field::type_id::create("bounds_err");
      trunc_err  = uvm_reg_field::type_id::create("trunc_err");
      active.configure    (this, 1, 0, "RO",   1, 0, 1, 0, 0);
      rkey_err.configure  (this, 1, 1, "W1C",  1, 0, 1, 0, 0);
      bounds_err.configure(this, 1, 2, "W1C",  1, 0, 1, 0, 0);
      trunc_err.configure (this, 1, 3, "W1C",  1, 0, 1, 0, 0);
    endfunction
  endclass

  class uet_reg_block extends uvm_reg_block;
    `uvm_object_utils(uet_reg_block)
    uet_ctrl_reg   ctrl;
    uet_status_reg status;
    uet_reg        mr_base_lo, mr_base_hi, mr_len, mr_rkey, base_psn, rx_pkt_cnt, id,
                   exp_psn, commit_cnt, nack_cnt;
    function new(string name = "uet_reg_block"); super.new(name, UVM_NO_COVERAGE); endfunction
    function uet_reg mk(string n, string acc, uvm_reg_data_t rst, int unsigned off, bit vol = 0);
      uet_reg r = uet_reg::type_id::create(n);
      r.configure(this);
      r.setup(acc, rst, vol);
      default_map.add_reg(r, off, acc == "RO" ? "RO" : "RW");
      return r;
    endfunction
    virtual function void build();
      default_map = create_map("map", 0, 4, UVM_LITTLE_ENDIAN);
      ctrl = uet_ctrl_reg::type_id::create("ctrl");
      ctrl.configure(this); ctrl.build();
      default_map.add_reg(ctrl, CSR_CTRL, "RW");
      status = uet_status_reg::type_id::create("status");
      status.configure(this); status.build();
      default_map.add_reg(status, CSR_STATUS, "RW");
      mr_base_lo = mk("mr_base_lo", "RW", 0, CSR_MR_BASE_LO);
      mr_base_hi = mk("mr_base_hi", "RW", 0, CSR_MR_BASE_HI);
      mr_len     = mk("mr_len",     "RW", 0, CSR_MR_LEN);
      mr_rkey    = mk("mr_rkey",    "RW", 0, CSR_MR_RKEY);
      base_psn   = mk("base_psn",   "RW", 0, CSR_BASE_PSN);
      rx_pkt_cnt = mk("rx_pkt_cnt", "RO", 0, CSR_RX_PKT_CNT, 1);
      id         = mk("id",         "RO", UET_ID, CSR_ID);
      exp_psn    = mk("exp_psn",    "RO", 0, CSR_EXP_PSN, 1);
      commit_cnt = mk("commit_cnt", "RO", 0, CSR_COMMIT_CNT, 1);
      nack_cnt   = mk("nack_cnt",   "RO", 0, CSR_NACK_CNT, 1);     // [15:0] sent, [31:16] dropped
      // CTRL pulses SOFT_RESET / gates the bridge, STATUS is W1C + live:
      // keep both out of the generic bit-bash
      uvm_resource_db#(bit)::set({"REG::", ctrl.get_full_name()},   "NO_REG_BIT_BASH_TEST", 1, this);
      uvm_resource_db#(bit)::set({"REG::", status.get_full_name()}, "NO_REG_BIT_BASH_TEST", 1, this);
      lock_model();
    endfunction
  endclass

  class axil_reg_adapter extends uvm_reg_adapter;
    `uvm_object_utils(axil_reg_adapter)
    function new(string name = "axil_reg_adapter");
      super.new(name);
      provides_responses = 0;
    endfunction
    virtual function uvm_sequence_item reg2bus(const ref uvm_reg_bus_op rw);
      axil_item it = axil_item::type_id::create("it");
      it.write = (rw.kind == UVM_WRITE);
      it.addr  = rw.addr[11:0];
      it.data  = rw.data[31:0];
      return it;
    endfunction
    virtual function void bus2reg(uvm_sequence_item bus_item, ref uvm_reg_bus_op rw);
      axil_item it;
      if (!$cast(it, bus_item)) `uvm_fatal("ADAPT", "not an axil_item")
      rw.kind   = it.write ? UVM_WRITE : UVM_READ;
      rw.addr   = it.addr;
      rw.data   = it.data;
      rw.status = (it.resp == 2'b00) ? UVM_IS_OK : UVM_NOT_OK;
    endfunction
  endclass

  // ============================================================ AXI4-Lite agent
  class axil_driver extends uvm_driver #(axil_item);
    `uvm_component_utils(axil_driver)
    virtual uet_tb_if vif;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void build_phase(uvm_phase phase);
      if (!uvm_config_db#(virtual uet_tb_if)::get(this, "", "vif", vif)) `uvm_fatal("AXIL", "no vif")
    endfunction
    task run_phase(uvm_phase phase);
      vif.s_axil_awvalid <= 0; vif.s_axil_wvalid <= 0;
      vif.s_axil_bready  <= 0; vif.s_axil_arvalid <= 0;
      vif.s_axil_rready  <= 0;
      forever begin
        seq_item_port.get_next_item(req);
        do @(vif.axil_cb); while (!vif.axil_cb.rst_n);
        if (req.write) begin
          vif.s_axil_awaddr <= req.addr; vif.s_axil_awvalid <= 1;
          vif.s_axil_wdata  <= req.data; vif.s_axil_wstrb  <= 4'hF;
          vif.s_axil_wvalid <= 1;
          do @(vif.axil_cb); while (!vif.axil_cb.s_axil_awready);
          vif.s_axil_awvalid <= 0; vif.s_axil_wvalid <= 0;
          vif.s_axil_bready  <= 1;
          do @(vif.axil_cb); while (!vif.axil_cb.s_axil_bvalid);
          req.resp = vif.axil_cb.s_axil_bresp;
          vif.s_axil_bready <= 0;
        end else begin
          vif.s_axil_araddr <= req.addr; vif.s_axil_arvalid <= 1;
          do @(vif.axil_cb); while (!vif.axil_cb.s_axil_arready);
          vif.s_axil_arvalid <= 0; vif.s_axil_rready <= 1;
          do @(vif.axil_cb); while (!vif.axil_cb.s_axil_rvalid);
          req.data = vif.axil_cb.s_axil_rdata;
          req.resp = vif.axil_cb.s_axil_rresp;
          vif.s_axil_rready <= 0;
        end
        if (req.resp != 2'b00) `uvm_error("AXIL", $sformatf("addr 0x%0h: resp %0d", req.addr, req.resp))
        seq_item_port.item_done();
      end
    endtask
  endclass

  class axil_agent extends uvm_agent;
    `uvm_component_utils(axil_agent)
    uvm_sequencer #(axil_item) sqr;
    axil_driver drv;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void build_phase(uvm_phase phase);
      sqr = uvm_sequencer#(axil_item)::type_id::create("sqr", this);
      drv = axil_driver::type_id::create("drv", this);
    endfunction
    function void connect_phase(uvm_phase phase);
      drv.seq_item_port.connect(sqr.seq_item_export);
    endfunction
  endclass

  // ============================================================== RX stream agent
  class rx_driver extends uvm_driver #(uet_pkt_item);
    `uvm_component_utils(rx_driver)
    virtual uet_tb_if vif;
    uet_cfg cfg;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void build_phase(uvm_phase phase);
      if (!uvm_config_db#(virtual uet_tb_if)::get(this, "", "vif", vif)) `uvm_fatal("RXD", "no vif")
      if (!uvm_config_db#(uet_cfg)::get(this, "", "cfg", cfg)) `uvm_fatal("RXD", "no cfg")
    endfunction
    task run_phase(uvm_phase phase);
      bytes_t f;
      vif.rx_tvalid <= 0; vif.rx_tlast <= 0;
      forever begin
        seq_item_port.get_next_item(req);
        req.build(f);
        `uvm_info("RXD", $sformatf("%s psn %0d len %0d off 0x%0h -> %0d B", req.kind.name(), req.psn,
                  req.len, req.offset, f.size()), UVM_HIGH)
        for (int off = 0; off < f.size(); off += 64) begin
          bit [511:0] d = '0;
          bit [63:0]  k = '0;
          int n = (f.size() - off > 64) ? 64 : f.size() - off;
          for (int i = 0; i < n; i++) begin d[8*i +: 8] = f[off + i]; k[i] = 1'b1; end
          while ($urandom_range(100, 1) > cfg.rx_valid_pct) begin
            vif.rx_tvalid <= 0;
            @(vif.rx_cb);
          end
          vif.rx_tvalid <= 1; vif.rx_tdata <= d; vif.rx_tkeep <= k;
          vif.rx_tlast  <= (off + n >= f.size());
          do @(vif.rx_cb); while (!vif.rx_cb.rx_tready);
        end
        vif.rx_tvalid <= 0; vif.rx_tlast <= 0;
        seq_item_port.item_done();
      end
    endtask
  endclass

  class rx_monitor extends uvm_monitor;
    `uvm_component_utils(rx_monitor)
    virtual uet_tb_if vif;
    uvm_analysis_port #(rx_frame)  frame_ap;
    uvm_analysis_port #(epoch_evt) epoch_ap;
    function new(string name, uvm_component parent);
      super.new(name, parent);
      frame_ap = new("frame_ap", this); epoch_ap = new("epoch_ap", this);
    endfunction
    function void build_phase(uvm_phase phase);
      if (!uvm_config_db#(virtual uet_tb_if)::get(this, "", "vif", vif)) `uvm_fatal("RXM", "no vif")
    endfunction
    task run_phase(uvm_phase phase);
      rx_frame fr = rx_frame::type_id::create("fr");
      int unsigned beat = 0, epochs = 0;
      forever begin
        @(vif.mon_cb);
        if (vif.mon_cb.rst_n && vif.mon_cb.rx_tvalid && vif.mon_cb.rx_tready) begin
          for (int i = 0; i < 64; i++)
            if (vif.mon_cb.rx_tkeep[i]) fr.b.push_back(vif.mon_cb.rx_tdata[8*i +: 8]);
          if (beat == 1) begin
            epochs++; fr.epoch = epochs;
            epoch_ap.write(epoch_evt::type_id::create("ev"));
          end
          beat++;
          if (vif.mon_cb.rx_tlast) begin
            frame_ap.write(fr);
            fr = rx_frame::type_id::create("fr");
            beat = 0;
          end
        end
      end
    endtask
  endclass

  class rx_agent extends uvm_agent;
    `uvm_component_utils(rx_agent)
    uvm_sequencer #(uet_pkt_item) sqr;
    rx_driver  drv;
    rx_monitor mon;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void build_phase(uvm_phase phase);
      sqr = uvm_sequencer#(uet_pkt_item)::type_id::create("sqr", this);
      drv = rx_driver::type_id::create("drv", this);
      mon = rx_monitor::type_id::create("mon", this);
    endfunction
    function void connect_phase(uvm_phase phase);
      drv.seq_item_port.connect(sqr.seq_item_export);
    endfunction
  endclass

  // ============================================================ AXI4 memory slave
  class mem_agent extends uvm_agent;
    `uvm_component_utils(mem_agent)
    virtual uet_tb_if vif;
    uet_cfg cfg;
    uvm_analysis_port #(wr_beat) beat_ap;
    function new(string name, uvm_component parent);
      super.new(name, parent);
      beat_ap = new("beat_ap", this);
    endfunction
    function void build_phase(uvm_phase phase);
      if (!uvm_config_db#(virtual uet_tb_if)::get(this, "", "vif", vif)) `uvm_fatal("MEM", "no vif")
      if (!uvm_config_db#(uet_cfg)::get(this, "", "cfg", cfg)) `uvm_fatal("MEM", "no cfg")
    endfunction
    task run_phase(uvm_phase phase);
      bit [63:0]   q_addr[$];
      bit [7:0]    q_len[$];
      int unsigned b_owed = 0, b_wait = 0, wbeat = 0;
      bit [511:0]  wq_data[$];   // W beats ahead of their AW
      bit [63:0]   wq_strb[$];
      bit          wq_last[$];
      vif.awready <= 0; vif.wready <= 0;
      vif.bvalid  <= 0; vif.bresp  <= 2'b00;
      forever begin
        @(vif.mem_cb);
        if (!vif.mem_cb.rst_n) begin
          vif.awready <= 0; vif.wready <= 0; vif.bvalid <= 0;
          q_addr.delete(); q_len.delete(); b_owed = 0; wbeat = 0;
          wq_data.delete(); wq_strb.delete(); wq_last.delete();
          continue;
        end
        if (vif.mem_cb.awvalid && vif.mem_cb.awready) begin
          bit [63:0] a0 = {vif.mem_cb.awaddr[63:6], 6'd0};
          if (vif.mem_cb.awsize != 3'd6)   `uvm_error("MEM", "AWSIZE != 64 B")
          if (vif.mem_cb.awburst != 2'b01) `uvm_error("MEM", "AWBURST not INCR")
          if (a0[11:0] + 64 * (int'(vif.mem_cb.awlen) + 1) > 4096)
            `uvm_error("MEM", $sformatf("burst crosses 4 KB: 0x%0h len %0d", vif.mem_cb.awaddr, vif.mem_cb.awlen))
          q_addr.push_back(a0); q_len.push_back(vif.mem_cb.awlen);
        end
        // W may come before its AW (AXI4): buffer it, place it once the AW is in
        if (vif.mem_cb.wvalid && vif.mem_cb.wready) begin
          wq_data.push_back(vif.mem_cb.wdata); wq_strb.push_back(vif.mem_cb.wstrb);
          wq_last.push_back(vif.mem_cb.wlast);
        end
        while (q_addr.size() != 0 && wq_data.size() != 0) begin
          wr_beat wb = wr_beat::type_id::create("wb");
          bit wl = wq_last.pop_front();
          wb.addr = q_addr[0] + 64 * wbeat; wb.data = wq_data.pop_front();
          wb.strb = wq_strb.pop_front(); wb.awlen = q_len[0]; wb.first = (wbeat == 0);
          beat_ap.write(wb);
          if (wl != (wbeat == int'(q_len[0])))
            `uvm_error("MEM", $sformatf("WLAST %0b on beat %0d of AWLEN %0d", wl, wbeat, q_len[0]))
          if (wbeat == int'(q_len[0])) begin
            void'(q_addr.pop_front()); void'(q_len.pop_front());
            wbeat = 0; b_owed++;
          end else wbeat++;
        end
        if (wq_data.size() > 64) `uvm_error("MEM", "more than a burst of write data ahead of its AW")
        if (vif.mem_cb.bvalid && vif.mem_cb.bready) begin
          vif.bvalid <= 0;
          b_owed--;
          b_wait = $urandom_range(cfg.b_delay_max, 0);
        end else if (!vif.mem_cb.bvalid && b_owed > 0) begin
          if (b_wait == 0) vif.bvalid <= 1; else b_wait--;
        end
        vif.awready <= ($urandom_range(100, 1) <= cfg.aw_ready_pct);
        vif.wready  <= ($urandom_range(100, 1) <= cfg.w_ready_pct);
      end
    endtask
  endclass

  // ============================================================== TX ACK monitor
  class tx_agent extends uvm_agent;
    `uvm_component_utils(tx_agent)
    virtual uet_tb_if vif;
    uet_cfg cfg;
    uvm_analysis_port #(ack_frame) ack_ap;
    function new(string name, uvm_component parent);
      super.new(name, parent);
      ack_ap = new("ack_ap", this);
    endfunction
    function void build_phase(uvm_phase phase);
      if (!uvm_config_db#(virtual uet_tb_if)::get(this, "", "vif", vif)) `uvm_fatal("TX", "no vif")
      if (!uvm_config_db#(uet_cfg)::get(this, "", "cfg", cfg)) `uvm_fatal("TX", "no cfg")
    endfunction
    task run_phase(uvm_phase phase);
      vif.tx_tready <= 0;
      forever begin
        @(vif.mon_cb);
        if (vif.mon_cb.rst_n && vif.mon_cb.tx_tvalid && vif.mon_cb.tx_tready) begin
          ack_frame a = ack_frame::type_id::create("a");
          if (!vif.mon_cb.tx_tlast || vif.mon_cb.tx_tkeep != '1)
            `uvm_error("TX", "ACK is not one full TLAST beat")
          a.d = vif.mon_cb.tx_tdata;
          ack_ap.write(a);
        end
        vif.tx_tready <= vif.mon_cb.rst_n && ($urandom_range(100, 1) <= cfg.tx_ready_pct);
      end
    endtask
  endclass

  // ================================================== reference model + scoreboard
  `uvm_analysis_imp_decl(_rx)
  `uvm_analysis_imp_decl(_ep)
  `uvm_analysis_imp_decl(_wr)
  `uvm_analysis_imp_decl(_ack)

  typedef enum { D_RUNT, D_FORMAT, D_RKEY, D_BOUNDS, D_ACCEPT, D_ACCEPT_LONG, D_ACCEPT_LEN0,
                 D_ABORT } decision_e;

  class pkt_rec;
    int unsigned epoch;
    bit [63:0]   addr;
    int unsigned len;
    bytes_t      pl;
    bit          trunc;
    int unsigned written;
    bit          seen[int unsigned];
  endclass

  class uet_sb extends uvm_component;
    `uvm_component_utils(uet_sb)
    uvm_analysis_imp_rx  #(rx_frame,  uet_sb) rx_imp;
    uvm_analysis_imp_ep  #(epoch_evt, uet_sb) ep_imp;
    uvm_analysis_imp_wr  #(wr_beat,   uet_sb) wr_imp;
    uvm_analysis_imp_ack #(ack_frame, uet_sb) ack_imp;
    uet_cfg cfg;

    bit [15:0]   base;
    bit          bm[256];
    int unsigned n_acc, n_commit, n_frames;
    bit          err_rkey, err_bounds, err_trunc;
    bit [143:0]  states[$];
    pkt_rec      by_epoch[int unsigned];
    int unsigned cur_epoch;
    wr_beat      beats[$];
    int unsigned beat_epoch[$];
    ack_frame    acks[$];
    // NACKs: expected PSNs per reason (1 R_Key, 2 bounds, 3 truncated, 4 ahead
    // of the window), in the order the model raises them; the ones seen
    ack_frame    nacks[$];
    bit [15:0]   exp_nk[5][$];
    int unsigned n_nk_exp;           // since the last soft reset

    // ---- functional coverage ---------------------------------------------------
    decision_e   cv_dec;
    int unsigned cv_len;
    bit [5:0]    cv_lane;
    bit          cv_x4k;
    int unsigned cv_adv;
    bit          cv_oow;
    covergroup cg_pkt;
      cp_dec  : coverpoint cv_dec;
      cp_len  : coverpoint cv_len iff (cv_dec inside {D_ACCEPT, D_ACCEPT_LONG, D_ABORT}) {
                  bins one = {1}; bins sub_beat = {[2:63]}; bins beat = {64};
                  bins mid = {[65:511]}; bins big = {[512:$]}; }
      cp_lane : coverpoint cv_lane iff (cv_dec == D_ACCEPT) {
                  bins aligned = {0}; bins low = {[1:31]}; bins high = {[32:63]}; }
      cp_x4k  : coverpoint cv_x4k  iff (cv_dec == D_ACCEPT);
      x_len_lane : cross cp_len, cp_lane;
    endgroup
    covergroup cg_psn;
      cp_adv : coverpoint cv_adv { bins none = {0}; bins one = {1}; bins gap_fill = {[2:$]}; }
      cp_oow : coverpoint cv_oow;
    endgroup
    covergroup cg_nack with function sample(int code);
      cp_code : coverpoint code { bins rkey = {1}; bins bounds = {2}; bins trunc = {3}; bins oow = {4}; }
    endgroup
    covergroup cg_axi with function sample(bit [7:0] awlen, bit zero_strb);
      cp_awlen : coverpoint awlen { bins single = {0}; bins short_b = {[1:15]};
                                    bins long_b = {[16:62]}; bins max = {63}; }
      cp_zero  : coverpoint zero_strb;
    endgroup

    function new(string name, uvm_component parent);
      super.new(name, parent);
      rx_imp = new("rx_imp", this); ep_imp = new("ep_imp", this);
      wr_imp = new("wr_imp", this); ack_imp = new("ack_imp", this);
      cg_pkt = new(); cg_psn = new(); cg_axi = new(); cg_nack = new();
    endfunction
    function void build_phase(uvm_phase phase);
      if (!uvm_config_db#(uet_cfg)::get(this, "", "cfg", cfg)) `uvm_fatal("SB", "no cfg")
    endfunction

    function void soft_reset();
      base = cfg.base_psn;
      foreach (bm[i]) bm[i] = 0;
      n_acc = 0; n_commit = 0; err_rkey = 0; err_bounds = 0; err_trunc = 0;
      n_nk_exp = 0;
    endfunction

    function void nack_exp(int code, bit [15:0] psn);
      exp_nk[code].push_back(psn);
      n_nk_exp++;
      cg_nack.sample(code);
    endfunction

    function void write_ep(epoch_evt e); cur_epoch++; endfunction
    function void write_wr(wr_beat b);
      beats.push_back(b); beat_epoch.push_back(cur_epoch);
      if (b.first) cg_axi.sample(b.awlen, b.strb == '0);
    endfunction
    // TX: pds.ctl[7:4] = 3 ACK, 4 NACK
    function void write_ack(ack_frame a);
      if (a.d[8*42 + 4 +: 4] == 4'h4) nacks.push_back(a); else acks.push_back(a);
    endfunction

    function bit [127:0] sack();
      bit [127:0] s;
      for (int i = 0; i < 128; i++) s[i] = bm[i];
      return s;
    endfunction

    function void commit(bit [15:0] psn);
      bit [15:0] idx = psn - base;
      int adv = 0;
      cv_oow = !(idx < 256);
      if (!cv_oow) bm[idx] = 1;
      else if (!idx[15]) nack_exp(4, psn);          // ahead of the window: NACK
      while (adv < 256 && bm[adv]) adv++;
      for (int i = 0; i < 256; i++) bm[i] = (i + adv < 256) ? bm[i + adv] : 1'b0;
      base += 16'(adv);
      cv_adv = adv;
      cg_psn.sample();
      states.push_back({base, sack()});
      n_commit++;
    endfunction

    function void decide(decision_e d, int unsigned len = 0, bit [63:0] off = 0);
      cv_dec = d; cv_len = len; cv_lane = off[5:0];
      cv_x4k = (off[11:0] + len) > 4096;
      cg_pkt.sample();
    endfunction

    function void write_rx(rx_frame fr);
      byte unsigned h[128];
      int unsigned  n = fr.b.size();
      bit [15:0] iplen, psn; bit [31:0] rkey, len; bit [63:0] off;
      bit fmt;
      n_frames++;
      if (n <= 64) begin decide(D_RUNT); return; end
      foreach (h[i]) h[i] = (i < n) ? fr.b[i] : 8'h00;
      iplen = {h[16], h[17]}; psn = {h[44], h[45]};
      rkey  = {h[54], h[55], h[56], h[57]};
      off   = {h[58], h[59], h[60], h[61], h[62], h[63], h[64], h[65]};
      len   = {h[66], h[67], h[68], h[69]};
      fmt = ({h[12], h[13]} == 16'h0800) && (h[23] == 8'h11) && ({h[36], h[37]} == 16'h12B9) &&
            (h[42] == 8'h12) && (h[50] == 8'h01) && ({17'd0, iplen} == {1'b0, len} + 33'd60);
      if (!fmt)                 begin decide(D_FORMAT); return; end
      if (rkey != cfg.rkey)     begin decide(D_RKEY); err_rkey = 1; nack_exp(1, psn); return; end
      if ({1'b0, off} + {33'd0, len} > {33'd0, cfg.mr_len})
                                begin decide(D_BOUNDS); err_bounds = 1; nack_exp(2, psn); return; end
      begin
        pkt_rec p = new();
        p.epoch = fr.epoch; p.addr = cfg.mr_base + off; p.len = len;
        for (int i = HDR; i < n && i < HDR + int'(len); i++) p.pl.push_back(fr.b[i]);
        p.trunc = (len != 0) && (n < HDR + len);
        by_epoch[fr.epoch] = p;
        n_acc++;
        if (p.trunc) begin err_trunc = 1; decide(D_ABORT, len, off); nack_exp(3, psn); end
        else begin
          commit(psn);
          decide(len == 0 ? D_ACCEPT_LEN0 : (n > HDR + len ? D_ACCEPT_LONG : D_ACCEPT), len, off);
        end
      end
    endfunction

    function void check_writes();
      foreach (beats[k]) begin
        wr_beat b = beats[k];
        for (int i = 0; i < 64; i++) if (b.strb[i]) begin
          bit [63:0] a = b.addr + i;
          pkt_rec p;
          if (!by_epoch.exists(beat_epoch[k])) begin
            `uvm_error("SB", $sformatf("write 0x%0h during frame %0d, which was not accepted", a, beat_epoch[k]))
            return;
          end
          p = by_epoch[beat_epoch[k]];
          if (a < p.addr || a >= p.addr + p.len) begin
            `uvm_error("SB", $sformatf("write 0x%0h outside its packet [0x%0h, +%0d)", a, p.addr, p.len))
            continue;
          end
          if (p.seen.exists(a - p.addr)) `uvm_error("SB", $sformatf("byte 0x%0h written twice", a))
          p.seen[a - p.addr] = 1;
          p.written++;
          if ((a - p.addr) < p.pl.size() && b.data[8*i +: 8] != p.pl[a - p.addr])
            `uvm_error("SB", $sformatf("byte 0x%0h = 0x%02h, expected 0x%02h", a, b.data[8*i +: 8], p.pl[a - p.addr]))
        end
      end
      foreach (by_epoch[e])
        if (!by_epoch[e].trunc && by_epoch[e].written != by_epoch[e].len)
          `uvm_error("SB", $sformatf("packet at 0x%0h: %0d of %0d bytes written", by_epoch[e].addr,
                                     by_epoch[e].written, by_epoch[e].len))
    endfunction

    function void check_acks();
      int ptr = 0;
      foreach (acks[k]) begin
        bit [511:0] d = acks[k].d;
        bit [143:0] st;
        bit found = 0;
        st[143:128] = {d[8*44 +: 8], d[8*45 +: 8]};
        for (int b = 0; b < 16; b++) st[8*b +: 8] = d[8*(48 + b) +: 8];
        if (d[8*42 +: 8] != 8'h30) `uvm_error("SB", "ACK PDS type/next-header != 0x30")
        if ({d[7:0], d[15:8], d[23:16], d[31:24], d[39:32], d[47:40]} != PEER_MAC)
          `uvm_error("SB", "ACK not addressed to the peer MAC")
        if ({d[8*30 +: 8], d[8*31 +: 8], d[8*32 +: 8], d[8*33 +: 8]} != PEER_IP)
          `uvm_error("SB", "ACK not addressed to the peer IP")
        if ({d[8*36 +: 8], d[8*37 +: 8]} != PEER_PORT) `uvm_error("SB", "ACK not to the peer port")
        for (int s = ptr; s < states.size(); s++)
          if (states[s] == st) begin ptr = s + 1; found = 1; break; end
        if (!found) begin
          `uvm_error("SB", $sformatf("ACK %0d (cum %0d) matches no later model state", k, st[143:128]))
          return;
        end
      end
      if (states.size() == 0 && acks.size() != 0) `uvm_error("SB", "ACK without a commit")
      if (states.size() != 0 && ptr != states.size())
        `uvm_error("SB", $sformatf("last ACK is not the final state (cum %0d)", states[$][143:128]))
    endfunction

    // every NACK seen: type NACK, a known reason, to the peer; per reason, its
    // PSNs are the model's in order with some missing at most (dropped when the
    // framer's one NACK slot is taken; final_csrs counts those)
    function void check_nacks();
      int ptr[5] = '{default: 0};
      foreach (nacks[k]) begin
        bit [511:0] d = nacks[k].d;
        int code = d[8*43 +: 8];
        bit [15:0] psn = {d[8*46 +: 8], d[8*47 +: 8]};
        bit found = 0;
        if (d[8*42 +: 8] != 8'h40) `uvm_error("SB", "NACK PDS type/next-header != 0x40")
        if ({d[8*0 +: 8], d[8*1 +: 8], d[8*2 +: 8], d[8*3 +: 8], d[8*4 +: 8], d[8*5 +: 8]} != PEER_MAC ||
            {d[8*30 +: 8], d[8*31 +: 8], d[8*32 +: 8], d[8*33 +: 8]} != PEER_IP ||
            {d[8*36 +: 8], d[8*37 +: 8]} != PEER_PORT)
          `uvm_error("SB", "NACK not addressed to the peer")
        if (code < 1 || code > 4) begin
          `uvm_error("SB", $sformatf("NACK reason %0d", code))
          continue;
        end
        for (int i = ptr[code]; i < exp_nk[code].size(); i++)
          if (exp_nk[code][i] == psn) begin ptr[code] = i + 1; found = 1; break; end
        if (!found)
          `uvm_error("SB", $sformatf("NACK %0d (reason %0d, PSN %0d) matches no later model NACK", k, code, psn))
      end
    endfunction

    function void check_phase(uvm_phase phase);
      check_writes();
      check_acks();
      check_nacks();
    endfunction

    function void report_phase(uvm_phase phase);
`ifdef VERILATOR
      string cov = "covergroups n/a (Verilator)";
`else
      string cov = $sformatf("coverage pkt %0.1f%% psn %0.1f%% axi %0.1f%% nack %0.1f%%",
                             cg_pkt.get_coverage(), cg_psn.get_coverage(), cg_axi.get_coverage(),
                             cg_nack.get_coverage());
`endif
      `uvm_info("SB", $sformatf("%0d frames, %0d accepted, %0d committed, %0d write beats, %0d ACKs, %0d NACKs (%0d expected), cum %0d; %s",
                n_frames, n_acc, n_commit, beats.size(), acks.size(), nacks.size(), n_nk_exp, base, cov), UVM_LOW)
    endfunction
  endclass

  // ======================================================================= env
  class uet_env extends uvm_env;
    `uvm_component_utils(uet_env)
    uet_cfg          cfg;
    axil_agent       axil;
    rx_agent         rx;
    mem_agent        mem;
    tx_agent         tx;
    uet_sb           sb;
    uet_reg_block    regmodel;
    axil_reg_adapter adapter;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void build_phase(uvm_phase phase);
      if (!uvm_config_db#(uet_cfg)::get(this, "", "cfg", cfg)) `uvm_fatal("ENV", "no cfg")
      axil = axil_agent::type_id::create("axil", this);
      rx   = rx_agent::type_id::create("rx", this);
      mem  = mem_agent::type_id::create("mem", this);
      tx   = tx_agent::type_id::create("tx", this);
      sb   = uet_sb::type_id::create("sb", this);
      regmodel = uet_reg_block::type_id::create("regmodel");
      regmodel.build();
      adapter  = axil_reg_adapter::type_id::create("adapter");
    endfunction
    function void connect_phase(uvm_phase phase);
      rx.mon.frame_ap.connect(sb.rx_imp);
      rx.mon.epoch_ap.connect(sb.ep_imp);
      mem.beat_ap.connect(sb.wr_imp);
      tx.ack_ap.connect(sb.ack_imp);
      regmodel.default_map.set_sequencer(axil.sqr, adapter);
      regmodel.default_map.set_auto_predict(1);
    endfunction
  endclass

  // ================================================================= sequences
  // N packets: good PSNs handed out in order, shuffled in groups (out-of-order
  // inside the window); error kinds give their PSN back; a truncated packet is
  // followed by its whole retransmission with the same PSN.
  class pkt_mix_seq extends uvm_sequence #(uet_pkt_item);
    `uvm_object_utils(pkt_mix_seq)
    uet_cfg      cfg;
    int unsigned n = 20, max_len = 600, ooo_group = 1;
    int unsigned w_good = 1, w_err = 0, w_trunc = 0, w_misc = 0;
    bit [15:0]   next_psn;
    bit [15:0]   pending[$];
    int unsigned sent;                  // frames handed to the driver
    function new(string name = "pkt_mix_seq"); super.new(name); endfunction

    function bit [15:0] good_psn();
      if (pending.size() == 0) begin
        for (int i = 0; i < ooo_group; i++) pending.push_back(next_psn + 16'(i));
        next_psn += 16'(ooo_group);
        pending.shuffle();
      end
      return pending.pop_front();
    endfunction

    task body();
      repeat (n) begin
        uet_pkt_item it = uet_pkt_item::type_id::create("it");
        bit [15:0] held = good_psn();
        it.mr_len = cfg.mr_len; it.max_len = max_len;
        it.w_good = w_good; it.w_err = w_err; it.w_trunc = w_trunc; it.w_misc = w_misc;
        start_item(it);
        if (!it.randomize()) `uvm_fatal("SEQ", "packet randomize failed")
        it.rkey = cfg.rkey;
        it.psn  = (it.kind == PK_DUP)   ? next_psn - 16'($urandom_range(300, 1)) :   // below the window
                  (it.kind == PK_AHEAD) ? next_psn + 16'($urandom_range(4000, 256)) : // ahead: NACK
                                          held;
        finish_item(it);
        sent++;
        if (it.kind inside {PK_BAD_RKEY, PK_OOB, PK_WRAP, PK_IPLEN, PK_NOTUET, PK_RUNT, PK_DUP, PK_AHEAD})
          pending.push_front(held);
        if (it.kind == PK_TRUNC) begin
          uet_pkt_item rt;
          $cast(rt, it.clone());
          rt.kind = PK_GOOD; rt.cut = 0; rt.payload = it.payload;
          rt.rkey = it.rkey; rt.ip_delta = 0; rt.extra = 0;   // clone() copies fields only
          start_item(rt);
          finish_item(rt);
          sent++;
        end
      end
    endtask
  endclass

  // ===================================================================== tests
  class uet_base_test extends uvm_test;
    `uvm_component_utils(uet_base_test)
    uet_cfg cfg;
    uet_env env;
    virtual uet_tb_if vif;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction

    function void build_phase(uvm_phase phase);
      cfg = uet_cfg::type_id::create("cfg");
      if (!cfg.randomize()) `uvm_fatal("TEST", "cfg randomize failed")
      configure();
      `uvm_info("TEST", {"\n", cfg.sprint()}, UVM_MEDIUM)
      uvm_config_db#(uet_cfg)::set(this, "*", "cfg", cfg);
      env = uet_env::type_id::create("env", this);
      if (!uvm_config_db#(virtual uet_tb_if)::get(this, "", "vif", vif)) `uvm_fatal("TEST", "no vif")
    endfunction
    virtual function void configure(); cfg.no_backpressure(); endfunction
    virtual function void mix(pkt_mix_seq s); endfunction

    task csr_setup();
      uvm_status_e st;
      uvm_reg_data_t d;
      env.regmodel.id.read(st, d);
      if (d != UET_ID) `uvm_error("TEST", $sformatf("ID 0x%0h", d))
      env.regmodel.mr_base_lo.write(st, cfg.mr_base[31:0]);
      env.regmodel.mr_base_hi.write(st, cfg.mr_base[63:32]);
      env.regmodel.mr_len.write(st, cfg.mr_len);
      env.regmodel.mr_rkey.write(st, cfg.rkey);
      env.regmodel.base_psn.write(st, cfg.base_psn);
      env.regmodel.ctrl.write(st, 32'h3);           // ENABLE | SOFT_RESET
      env.sb.soft_reset();
    endtask

    task drain();
      int idle = 0;
      while (idle < 64) begin
        @(vif.mon_cb);
        if (vif.mon_cb.rx_tvalid || vif.mon_cb.tx_tvalid || vif.mon_cb.awvalid ||
            vif.mon_cb.wvalid || vif.mon_cb.bvalid) idle = 0;
        else idle++;
      end
    endtask

    task final_csrs();
      uvm_status_e st;
      uvm_reg_data_t rx, cc, ep, sts, nk;
      env.regmodel.rx_pkt_cnt.read(st, rx);
      env.regmodel.commit_cnt.read(st, cc);
      env.regmodel.exp_psn.read(st, ep);
      env.regmodel.status.read(st, sts);
      env.regmodel.nack_cnt.read(st, nk);
      if (rx != env.sb.n_acc)     `uvm_error("TEST", $sformatf("RX_PKT_CNT %0d != %0d", rx, env.sb.n_acc))
      if (cc != env.sb.n_commit)  `uvm_error("TEST", $sformatf("COMMIT_CNT %0d != %0d", cc, env.sb.n_commit))
      if (ep != env.sb.base)      `uvm_error("TEST", $sformatf("EXP_PSN %0d != %0d", ep, env.sb.base))
      if (sts[3:0] != {env.sb.err_trunc, env.sb.err_bounds, env.sb.err_rkey, 1'b0})
        `uvm_error("TEST", $sformatf("STATUS 0x%0h != model", sts[3:0]))
      // NACK_CNT: sent = NACK frames seen, sent + dropped = the model's NACKs
      if (nk[15:0] != env.sb.nacks.size() || nk[15:0] + nk[31:16] != env.sb.n_nk_exp)
        `uvm_error("TEST", $sformatf("NACK_CNT sent %0d dropped %0d: %0d NACKs seen, %0d expected",
                                     nk[15:0], nk[31:16], env.sb.nacks.size(), env.sb.n_nk_exp))
    endtask

    task run_phase(uvm_phase phase);
      pkt_mix_seq s = pkt_mix_seq::type_id::create("s");
      phase.raise_objection(this);
      wait (vif.rst_n === 1'b1);
      repeat (4) @(vif.mon_cb);
      csr_setup();
      s.cfg = cfg; s.next_psn = cfg.base_psn;
      mix(s);
      s.start(env.rx.sqr);
      drain();
      if (env.sb.n_frames != s.sent)
        `uvm_error("TEST", $sformatf("monitor saw %0d frames, sequence sent %0d", env.sb.n_frames, s.sent))
      if (env.sb.n_commit == 0) `uvm_error("TEST", "no packet committed")
      final_csrs();
      phase.drop_objection(this);
    endtask

    function void report_phase(uvm_phase phase);
      uvm_report_server rs = uvm_report_server::get_server();
      if (rs.get_severity_count(UVM_ERROR) + rs.get_severity_count(UVM_FATAL) == 0)
        $display("UVM PASS: %s", get_type_name());
      else
        $display("UVM FAIL: %s", get_type_name());
    endfunction
  endclass

  class uet_smoke_test extends uet_base_test;
    `uvm_component_utils(uet_smoke_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    virtual function void mix(pkt_mix_seq s);
      s.n = 24; s.max_len = 300; s.w_good = 1;
    endfunction
  endclass

  class uet_err_test extends uet_base_test;
    `uvm_component_utils(uet_err_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    virtual function void configure();
      cfg.no_backpressure();
      cfg.aw_ready_pct = 70; cfg.w_ready_pct = 70; cfg.tx_ready_pct = 60; cfg.b_delay_max = 4;
    endfunction
    virtual function void mix(pkt_mix_seq s);
      s.n = 80; s.max_len = 400; s.ooo_group = 4; s.w_good = 4; s.w_err = 4; s.w_trunc = 2; s.w_misc = 4;
    endfunction
  endclass

  // truncated frames under W back-pressure with the next frame already on RX:
  // aborts land while the DMA holds a zero-fill beat (W must stay stable)
  class uet_abort_test extends uet_base_test;
    `uvm_component_utils(uet_abort_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    virtual function void configure();
      cfg.no_backpressure();
      cfg.rx_valid_pct = 40;   // the next frame arrives while the zero-fill beat is held
      cfg.aw_ready_pct = 50; cfg.w_ready_pct = 25; cfg.tx_ready_pct = 10; cfg.b_delay_max = 6;   // TX slow: NACKs drop
    endfunction
    virtual function void mix(pkt_mix_seq s);
      s.n = 120; s.max_len = 1200; s.ooo_group = 3; s.w_good = 2; s.w_trunc = 4;
    endfunction
  endclass

  class uet_rand_test extends uet_base_test;
    `uvm_component_utils(uet_rand_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    virtual function void configure(); endfunction    // keep randomized back-pressure
    virtual function void mix(pkt_mix_seq s);
      int unsigned n;
      if (!$value$plusargs("NPKT=%d", n)) n = 200;
      s.n = n; s.max_len = 1200; s.ooo_group = $urandom_range(8, 2);
      s.w_good = 12; s.w_err = 4; s.w_trunc = 2; s.w_misc = 4;
    endfunction
  endclass

  // CSR map against the register model: reset values, then bit-bash the RW
  // registers (CTRL and STATUS excluded: they gate the bridge / clear on write)
  class uet_ral_test extends uet_base_test;
    `uvm_component_utils(uet_ral_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    task run_phase(uvm_phase phase);
      uvm_reg_hw_reset_seq rst_seq = uvm_reg_hw_reset_seq::type_id::create("rst_seq");
      uvm_reg_bit_bash_seq bb_seq  = uvm_reg_bit_bash_seq::type_id::create("bb_seq");
      phase.raise_objection(this);
      wait (vif.rst_n === 1'b1);
      repeat (4) @(vif.mon_cb);
      rst_seq.model = env.regmodel;
      rst_seq.start(null);
      bb_seq.model = env.regmodel;
      bb_seq.start(null);
      phase.drop_objection(this);
    endtask
  endclass
endpackage

// =============================================================================
module tb_top;
  import uvm_pkg::*;
  import uet_tb_pkg::*;

  logic clk = 1'b0;
  always #2 clk = ~clk;                       // 250 MHz

  uet_tb_if bus (clk);

  uet_axi_bridge dut (
    .clk(clk), .rst_n(bus.rst_n),
    .s_axis_rx_tdata(bus.rx_tdata), .s_axis_rx_tkeep(bus.rx_tkeep),
    .s_axis_rx_tvalid(bus.rx_tvalid), .s_axis_rx_tready(bus.rx_tready),
    .s_axis_rx_tlast(bus.rx_tlast),
    .m_axis_tx_tdata(bus.tx_tdata), .m_axis_tx_tkeep(bus.tx_tkeep),
    .m_axis_tx_tvalid(bus.tx_tvalid), .m_axis_tx_tready(bus.tx_tready),
    .m_axis_tx_tlast(bus.tx_tlast),
    .m_axi_awaddr(bus.awaddr), .m_axi_awlen(bus.awlen), .m_axi_awsize(bus.awsize),
    .m_axi_awburst(bus.awburst), .m_axi_awvalid(bus.awvalid), .m_axi_awready(bus.awready),
    .m_axi_wdata(bus.wdata), .m_axi_wstrb(bus.wstrb), .m_axi_wlast(bus.wlast),
    .m_axi_wvalid(bus.wvalid), .m_axi_wready(bus.wready),
    .m_axi_bresp(bus.bresp), .m_axi_bvalid(bus.bvalid), .m_axi_bready(bus.bready),
    .s_axil_awaddr(bus.s_axil_awaddr), .s_axil_awvalid(bus.s_axil_awvalid),
    .s_axil_awready(bus.s_axil_awready), .s_axil_wdata(bus.s_axil_wdata),
    .s_axil_wstrb(bus.s_axil_wstrb), .s_axil_wvalid(bus.s_axil_wvalid),
    .s_axil_wready(bus.s_axil_wready), .s_axil_bresp(bus.s_axil_bresp),
    .s_axil_bvalid(bus.s_axil_bvalid), .s_axil_bready(bus.s_axil_bready),
    .s_axil_araddr(bus.s_axil_araddr), .s_axil_arvalid(bus.s_axil_arvalid),
    .s_axil_arready(bus.s_axil_arready), .s_axil_rdata(bus.s_axil_rdata),
    .s_axil_rresp(bus.s_axil_rresp), .s_axil_rvalid(bus.s_axil_rvalid),
    .s_axil_rready(bus.s_axil_rready));

  initial begin
    bus.rst_n = 1'b0;
    repeat (8) @(posedge clk);
    bus.rst_n <= 1'b1;
  end

  initial begin
    uvm_config_db#(virtual uet_tb_if)::set(null, "*", "vif", bus);
    run_test();
  end

  initial begin
    #20ms;
    $display("UVM FAIL: global timeout");
    $finish;
  end
endmodule
