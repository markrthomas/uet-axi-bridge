// =============================================================================
// dv/uvm/verilator/uet_uvm_pkg.sv — UVM environment for uet_axi_bridge,
// written for Accellera uvm-core on Verilator --timing (the subset Verilator
// supports: no clocking blocks, no covergroups; randomization via $urandom so a
// run needs no SMT solver; coverage is counted and reported instead).
//
//   axil_agent   AXI4-Lite master (CSR reads / writes)
//   rx_agent     AXI4-Stream frame driver (random gaps) + monitor
//   mem_agent    reactive AXI4 write slave: random AW/W/B back-pressure,
//                burst legality checks (size, INCR, 4 KB, WLAST), beat monitor
//   tx_agent     ACK / NACK monitor with random TREADY
//   uet_sb       reference model + scoreboard: parser checks (format incl.
//                IPv4 length, R_Key, 65-bit bounds, truncation), the 256-entry
//                PSN window, every strobed write byte (owner packet, range,
//                value), completeness, ACK sequence (coalescing allowed),
//                NACKs (per-reason order, gaps for drops; NACK_CNT exact),
//                final CSRs
//   tests        uet_smoke_test, uet_err_test, uet_rand_test
//
// Research/DV model.
// =============================================================================
`include "uvm_macros.svh"

package uet_uvm_pkg;
  import uvm_pkg::*;

  // ---- constants (mirror rtl/uet_pkg.sv) ---------------------------------------
  localparam int CSR_CTRL = 'h00, CSR_STATUS = 'h04, CSR_MR_BASE_LO = 'h08,
                 CSR_MR_BASE_HI = 'h0C, CSR_MR_LEN = 'h10, CSR_MR_RKEY = 'h14,
                 CSR_BASE_PSN = 'h18, CSR_RX_PKT_CNT = 'h1C, CSR_ID = 'h20,
                 CSR_EXP_PSN = 'h24, CSR_COMMIT_CNT = 'h28,
                 CSR_NACK_CNT = 'h2C;
  localparam int unsigned UET_ID = 32'h5545_5401;
  localparam int HDR = 74;                         // prologue bytes
  localparam bit [47:0] PEER_MAC = 48'h02_00_00_00_00_01, OUR_MAC = 48'h02_00_00_00_00_02;
  localparam bit [31:0] PEER_IP  = 32'h0A00_0001,         OUR_IP  = 32'h0A00_0002;
  localparam bit [15:0] PEER_PORT = 16'hC001;

  typedef byte unsigned bytes_t[$];

  function automatic int unsigned urand(int unsigned lo, int unsigned hi);
    return $urandom_range(hi, lo);
  endfunction

  // ============================================================== configuration
  class uet_cfg extends uvm_object;
    `uvm_object_utils(uet_cfg)
    bit [63:0] mr_base  = 64'h0000_0001_0000_0000;
    bit [31:0] mr_len   = 32'h0001_0000;           // 64 KiB region
    bit [31:0] rkey     = 32'hCAFE_D00D;
    bit [15:0] base_psn = 16'd0;
    // back-pressure: percent of cycles each ready / valid is offered
    int unsigned rx_valid_pct = 100, aw_ready_pct = 100, w_ready_pct = 100;
    int unsigned tx_ready_pct = 100, b_delay_max  = 0;
    // >= 0: every B response comes exactly this many cycles after its burst's
    // last W beat (throughput test); < 0: random 0..b_delay_max
    int          b_delay_fixed = -1;
    function new(string name = "uet_cfg"); super.new(name); endfunction
    function void randomize_bp();
      rx_valid_pct = urand(40, 100); aw_ready_pct = urand(30, 100);
      w_ready_pct  = urand(30, 100); tx_ready_pct = urand(20, 100);
      b_delay_max  = urand(0, 48);   // long enough to keep every DMA slot busy
    endfunction
  endclass

  // ====================================================================== items
  typedef enum { PK_GOOD, PK_BAD_RKEY, PK_OOB, PK_WRAP, PK_IPLEN, PK_TRUNC, PK_LONG,
                 PK_RUNT, PK_NOTUET, PK_DUP, PK_AHEAD } pk_kind_e;

  // One RX frame to send. The bytes come from build(); the scoreboard decodes
  // what the monitor saw on the wire, not these fields.
  class uet_pkt_item extends uvm_sequence_item;
    `uvm_object_utils(uet_pkt_item)
    pk_kind_e        kind = PK_GOOD;
    bit [15:0]       psn;
    bit [31:0]       rkey;
    bit [63:0]       offset;
    int unsigned     len;
    byte unsigned    payload[];
    int              ip_len = -1;      // -1: 60 + len (consistent)
    int unsigned     cut;              // > 0: send only this many frame bytes
    int unsigned     extra;            // trailing bytes beyond 74 + len
    bit [15:0]       dport = 16'h12B9;   // 4793: IANA "uet" UDP port (UEC)
    function new(string name = "uet_pkt_item"); super.new(name); endfunction

    function void build(output bytes_t f);
      bit [15:0] il = (ip_len < 0) ? 16'(60 + len) : 16'(ip_len);
      byte unsigned h[HDR];
      foreach (h[i]) h[i] = 8'h00;
      for (int i = 0; i < 6; i++) begin
        h[i]     = OUR_MAC[8*(5-i) +: 8];
        h[6 + i] = PEER_MAC[8*(5-i) +: 8];
      end
      h[12] = 8'h08; h[13] = 8'h00;
      h[14] = 8'h45; h[16] = il[15:8]; h[17] = il[7:0]; h[22] = 8'd64; h[23] = 8'h11;
      for (int i = 0; i < 4; i++) begin
        h[26 + i] = PEER_IP[8*(3-i) +: 8];
        h[30 + i] = OUR_IP[8*(3-i) +: 8];
      end
      h[34] = PEER_PORT[15:8]; h[35] = PEER_PORT[7:0];
      h[36] = dport[15:8];     h[37] = dport[7:0];
      h[42] = 8'h12; h[44] = psn[15:8]; h[45] = psn[7:0];
      h[50] = 8'h01; h[51] = 8'h03; h[52] = 8'h00; h[53] = psn[7:0];
      for (int i = 0; i < 4; i++) h[54 + i] = rkey[8*(3-i) +: 8];
      for (int i = 0; i < 8; i++) h[58 + i] = offset[8*(7-i) +: 8];
      for (int i = 0; i < 4; i++) h[66 + i] = len[8*(3-i) +: 8];
      f = {};
      foreach (h[i]) f.push_back(h[i]);
      foreach (payload[i]) f.push_back(payload[i]);
      repeat (extra) f.push_back(8'(urand(0, 255)));
      if (cut > 0) while (f.size() > cut) void'(f.pop_back());
    endfunction

    function string convert2string();
      return $sformatf("%s psn=%0d len=%0d off=0x%0h cut=%0d extra=%0d",
                       kind.name(), psn, len, offset, cut, extra);
    endfunction
  endclass

  class axil_item extends uvm_sequence_item;
    `uvm_object_utils(axil_item)
    bit        write;
    bit [11:0] addr;
    bit [31:0] data;
    function new(string name = "axil_item"); super.new(name); endfunction
  endclass

  // what the monitors publish
  class rx_frame extends uvm_object;
    `uvm_object_utils(rx_frame)
    bytes_t      b;
    int unsigned epoch;               // 0: runt (never reached beat 1)
    function new(string name = "rx_frame"); super.new(name); endfunction
  endclass

  class wr_beat extends uvm_object;
    `uvm_object_utils(wr_beat)
    bit [63:0]  addr;                 // 64 B-aligned address of the beat
    bit [511:0] data;
    bit [63:0]  strb;
    function new(string name = "wr_beat"); super.new(name); endfunction
  endclass

  class ack_frame extends uvm_object;
    `uvm_object_utils(ack_frame)
    bit [511:0] d;
    longint unsigned cyc;               // clock cycle of the TX handshake
    function new(string name = "ack_frame"); super.new(name); endfunction
  endclass

  class epoch_evt extends uvm_object;     // a frame reached its beat 1
    `uvm_object_utils(epoch_evt)
    function new(string name = "epoch_evt"); super.new(name); endfunction
  endclass

  // ============================================================== AXI4-Lite agent
  class axil_driver extends uvm_driver #(axil_item);
    `uvm_component_utils(axil_driver)
    virtual uet_bus_if vif;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void build_phase(uvm_phase phase);
      if (!uvm_config_db#(virtual uet_bus_if)::get(this, "", "vif", vif))
        `uvm_fatal("AXIL", "no vif")
    endfunction
    task run_phase(uvm_phase phase);
      vif.s_axil_awvalid <= 0; vif.s_axil_wvalid <= 0; vif.s_axil_bready <= 0;
      vif.s_axil_arvalid <= 0; vif.s_axil_rready <= 0;
      vif.s_axil_awaddr <= 0; vif.s_axil_wdata <= 0; vif.s_axil_wstrb <= 0; vif.s_axil_araddr <= 0;
      forever begin
        seq_item_port.get_next_item(req);
        @(posedge vif.clk);
        while (!vif.rst_n) @(posedge vif.clk);
        if (req.write) begin
          vif.s_axil_awaddr <= req.addr; vif.s_axil_awvalid <= 1;
          vif.s_axil_wdata  <= req.data; vif.s_axil_wstrb  <= 4'hF; vif.s_axil_wvalid <= 1;
          do @(posedge vif.clk); while (!(vif.s_axil_awvalid && vif.s_axil_awready));
          vif.s_axil_awvalid <= 0; vif.s_axil_wvalid <= 0; vif.s_axil_bready <= 1;
          do @(posedge vif.clk); while (!vif.s_axil_bvalid);
          if (vif.s_axil_bresp != 2'b00) `uvm_error("AXIL", "write BRESP not OKAY")
          vif.s_axil_bready <= 0;
        end else begin
          vif.s_axil_araddr <= req.addr; vif.s_axil_arvalid <= 1;
          do @(posedge vif.clk); while (!(vif.s_axil_arvalid && vif.s_axil_arready));
          vif.s_axil_arvalid <= 0; vif.s_axil_rready <= 1;
          do @(posedge vif.clk); while (!vif.s_axil_rvalid);
          req.data = vif.s_axil_rdata;
          if (vif.s_axil_rresp != 2'b00) `uvm_error("AXIL", "read RRESP not OKAY")
          vif.s_axil_rready <= 0;
        end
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
    virtual uet_bus_if vif;
    uet_cfg cfg;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void build_phase(uvm_phase phase);
      if (!uvm_config_db#(virtual uet_bus_if)::get(this, "", "vif", vif)) `uvm_fatal("RXD", "no vif")
      if (!uvm_config_db#(uet_cfg)::get(this, "", "cfg", cfg)) `uvm_fatal("RXD", "no cfg")
    endfunction
    task run_phase(uvm_phase phase);
      bytes_t f;
      vif.rx_tvalid <= 0; vif.rx_tlast <= 0; vif.rx_tdata <= '0; vif.rx_tkeep <= '0;
      forever begin
        seq_item_port.get_next_item(req);
        req.build(f);
        for (int off = 0; off < f.size(); off += 64) begin
          bit [511:0] d = '0;
          bit [63:0]  k = '0;
          int n = (f.size() - off > 64) ? 64 : f.size() - off;
          for (int i = 0; i < n; i++) begin d[8*i +: 8] = f[off + i]; k[i] = 1'b1; end
          while (urand(1, 100) > cfg.rx_valid_pct) begin   // idle gap
            vif.rx_tvalid <= 0;
            @(posedge vif.clk);
          end
          vif.rx_tvalid <= 1; vif.rx_tdata <= d; vif.rx_tkeep <= k;
          vif.rx_tlast  <= (off + n >= f.size());
          do @(posedge vif.clk); while (!(vif.rx_tvalid && vif.rx_tready));
        end
        vif.rx_tvalid <= 0; vif.rx_tlast <= 0;
        seq_item_port.item_done();
      end
    endtask
  endclass

  class rx_monitor extends uvm_monitor;
    `uvm_component_utils(rx_monitor)
    virtual uet_bus_if vif;
    uvm_analysis_port #(rx_frame)  frame_ap;
    uvm_analysis_port #(epoch_evt) epoch_ap;
    function new(string name, uvm_component parent);
      super.new(name, parent);
      frame_ap = new("frame_ap", this);
      epoch_ap = new("epoch_ap", this);
    endfunction
    function void build_phase(uvm_phase phase);
      if (!uvm_config_db#(virtual uet_bus_if)::get(this, "", "vif", vif)) `uvm_fatal("RXM", "no vif")
    endfunction
    task run_phase(uvm_phase phase);
      rx_frame fr = rx_frame::type_id::create("fr");
      int unsigned beat = 0, epochs = 0;
      forever begin
        @(posedge vif.clk);
        if (vif.rst_n && vif.rx_tvalid && vif.rx_tready) begin
          for (int i = 0; i < 64; i++) if (vif.rx_tkeep[i]) fr.b.push_back(vif.rx_tdata[8*i +: 8]);
          if (beat == 1) begin
            epoch_evt ev = epoch_evt::type_id::create("ev");
            epochs++;
            fr.epoch = epochs;
            epoch_ap.write(ev);
          end
          beat++;
          if (vif.rx_tlast) begin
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
  // Reactive: no sequencer. Randomizes AWREADY / WREADY / B latency, checks the
  // burst rules a slave can see, and publishes every W beat with its address.
  class mem_agent extends uvm_agent;
    `uvm_component_utils(mem_agent)
    virtual uet_bus_if vif;
    uet_cfg cfg;
    uvm_analysis_port #(wr_beat) beat_ap;
    int max_inflight;                  // most bursts seen in flight at once
    int n_w_early;                     // W beats accepted before their AW
    int unsigned n_bursts, n_split4k, n_beats, n_zero_strb;
    function new(string name, uvm_component parent);
      super.new(name, parent);
      beat_ap = new("beat_ap", this);
    endfunction
    function void build_phase(uvm_phase phase);
      if (!uvm_config_db#(virtual uet_bus_if)::get(this, "", "vif", vif)) `uvm_fatal("MEM", "no vif")
      if (!uvm_config_db#(uet_cfg)::get(this, "", "cfg", cfg)) `uvm_fatal("MEM", "no cfg")
    endfunction
    task run_phase(uvm_phase phase);
      bit [63:0] q_addr[$];
      bit [7:0]  q_len[$];
      int unsigned b_owed = 0, b_wait = 0, wbeat = 0;
      longint unsigned mcyc = 0;       // clock cycle just sampled
      longint unsigned bdue[$];        // fixed latency: cycle each owed B is due
      bit [511:0] wq_data[$];          // W beats not yet placed (data ahead of its AW)
      bit [63:0]  wq_strb[$];
      bit         wq_last[$];
      bit [63:0] last_end = '1;
      // AXI: a VALID channel that was not accepted holds VALID and its payload
      bit        aw_stall = 0, w_stall = 0;
      bit [81:0] aw_prev;
      bit [576:0] w_prev;
      vif.awready <= 0; vif.wready <= 0; vif.bvalid <= 0; vif.bresp <= 2'b00;
      forever begin
        @(posedge vif.clk);
        mcyc++;
        if (!vif.rst_n) begin
          vif.awready <= 0; vif.wready <= 0; vif.bvalid <= 0;
          q_addr.delete(); q_len.delete(); b_owed = 0; wbeat = 0; bdue.delete();
          wq_data.delete(); wq_strb.delete(); wq_last.delete();
          aw_stall = 0; w_stall = 0;
          continue;
        end
        if (aw_stall && !(vif.awvalid && {vif.awaddr, vif.awlen, vif.awsize, vif.awburst} == aw_prev))
          `uvm_error("MEM", "AW changed while AWVALID was high and AWREADY low")
        if (w_stall && !(vif.wvalid && {vif.wlast, vif.wstrb, vif.wdata} == w_prev))
          `uvm_error("MEM", "W changed while WVALID was high and WREADY low")
        aw_stall = vif.awvalid && !vif.awready;
        aw_prev  = {vif.awaddr, vif.awlen, vif.awsize, vif.awburst};
        w_stall  = vif.wvalid && !vif.wready;
        w_prev   = {vif.wlast, vif.wstrb, vif.wdata};
        // ---- AW
        if (vif.awvalid && vif.awready) begin
          bit [63:0] a0 = {vif.awaddr[63:6], 6'd0};
          if (vif.awsize != 3'd6)    `uvm_error("MEM", $sformatf("AWSIZE %0d != 6", vif.awsize))
          if (vif.awburst != 2'b01)  `uvm_error("MEM", "AWBURST not INCR")
          if ((a0[11:0] + (64 * (int'(vif.awlen) + 1))) > 4096)
            `uvm_error("MEM", $sformatf("burst crosses 4 KB: 0x%0h len %0d", vif.awaddr, vif.awlen))
          if (a0 == last_end) n_split4k++;
          last_end = a0 + 64 * (int'(vif.awlen) + 1);
          q_addr.push_back(a0); q_len.push_back(vif.awlen);
          n_bursts++;
        end
        // ---- W: buffered until its AW is there (AXI4 lets write data come
        // first), then placed into the oldest queued burst
        if (vif.wvalid && vif.wready) begin
          wq_data.push_back(vif.wdata); wq_strb.push_back(vif.wstrb); wq_last.push_back(vif.wlast);
          if (q_addr.size() == 0) n_w_early++;
        end
        while (q_addr.size() != 0 && wq_data.size() != 0) begin
          wr_beat wb = wr_beat::type_id::create("wb");
          bit wl = wq_last.pop_front();
          wb.addr = q_addr[0] + 64 * wbeat; wb.data = wq_data.pop_front(); wb.strb = wq_strb.pop_front();
          beat_ap.write(wb);
          n_beats++;
          if (wb.strb == '0) n_zero_strb++;
          if (wl != (wbeat == int'(q_len[0])))
            `uvm_error("MEM", $sformatf("WLAST %0b on beat %0d of AWLEN %0d", wl, wbeat, q_len[0]))
          if (wbeat == int'(q_len[0])) begin
            void'(q_addr.pop_front()); void'(q_len.pop_front());
            wbeat = 0;
            b_owed++;
            // a burst's B: after its AW and its last W are both in
            if (cfg.b_delay_fixed >= 0) bdue.push_back(mcyc + 1 + longint'(cfg.b_delay_fixed));
          end else wbeat++;
        end
        if (wq_data.size() > 64) `uvm_error("MEM", "more than a burst of write data ahead of its AW")
        // bursts in flight: AW accepted, B not yet returned
        if (int'(q_addr.size() + b_owed) > max_inflight) max_inflight = q_addr.size() + b_owed;
        // ---- B (in order: one AXI ID)
        if (cfg.b_delay_fixed >= 0) begin
          // each B exactly b_delay_fixed cycles after its burst's last W beat,
          // back to back when due (throughput test)
          if (vif.bvalid && vif.bready) begin b_owed--; void'(bdue.pop_front()); end
          vif.bvalid <= (bdue.size() != 0 && bdue[0] <= mcyc + 1);
        end else if (vif.bvalid && vif.bready) begin
          vif.bvalid <= 0;
          b_owed--;
          b_wait = urand(0, cfg.b_delay_max);
        end else if (!vif.bvalid && b_owed > 0) begin
          if (b_wait == 0) vif.bvalid <= 1; else b_wait--;
        end
        vif.awready <= (urand(1, 100) <= cfg.aw_ready_pct);
        vif.wready  <= (urand(1, 100) <= cfg.w_ready_pct);
      end
    endtask
  endclass

  // ============================================================== TX ACK monitor
  class tx_agent extends uvm_agent;
    `uvm_component_utils(tx_agent)
    virtual uet_bus_if vif;
    uet_cfg cfg;
    uvm_analysis_port #(ack_frame) ack_ap;
    function new(string name, uvm_component parent);
      super.new(name, parent);
      ack_ap = new("ack_ap", this);
    endfunction
    function void build_phase(uvm_phase phase);
      if (!uvm_config_db#(virtual uet_bus_if)::get(this, "", "vif", vif)) `uvm_fatal("TX", "no vif")
      if (!uvm_config_db#(uet_cfg)::get(this, "", "cfg", cfg)) `uvm_fatal("TX", "no cfg")
    endfunction
    task run_phase(uvm_phase phase);
      longint unsigned cyc = 0;
      vif.tx_tready <= 0;
      forever begin
        @(posedge vif.clk);
        cyc++;
        if (vif.rst_n && vif.tx_tvalid && vif.tx_tready) begin
          ack_frame a = ack_frame::type_id::create("a");
          a.cyc = cyc;
          if (!vif.tx_tlast || vif.tx_tkeep != '1) `uvm_error("TX", "ACK is not one full TLAST beat")
          a.d = vif.tx_tdata;
          ack_ap.write(a);
        end
        vif.tx_tready <= vif.rst_n && (urand(1, 100) <= cfg.tx_ready_pct);
      end
    endtask
  endclass

  // ==================================================== reference model + scoreboard
  `uvm_analysis_imp_decl(_rx)
  `uvm_analysis_imp_decl(_ep)
  `uvm_analysis_imp_decl(_wr)
  `uvm_analysis_imp_decl(_ack)

  // an accepted packet, as the model sees it
  class pkt_rec;
    int unsigned epoch;
    bit [63:0]   addr;
    int unsigned len;
    bytes_t      pl;                  // payload bytes the frame carried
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

    // model state
    bit [15:0]   base;
    bit          bm[256];
    int unsigned n_acc, n_commit, n_frames;
    bit          err_rkey, err_bounds, err_trunc;
    bit [143:0]  states[$];          // {cum[15:0], sack[127:0]} after each commit
    pkt_rec      by_epoch[int unsigned];
    int unsigned cur_epoch;
    wr_beat      beats[$];
    int unsigned beat_epoch[$];
    ack_frame    acks[$];
    // NACKs: expected PSNs per reason code (1 R_Key, 2 bounds, 3 truncated,
    // 4 ahead of the window), in the order the model raises them; the ones seen
    ack_frame    nacks[$];
    bit [15:0]   exp_nk[5][$];
    int unsigned n_nk_exp;           // since the last soft reset
    // coverage counters
    int unsigned cov[string];

    function new(string name, uvm_component parent);
      super.new(name, parent);
      rx_imp = new("rx_imp", this); ep_imp = new("ep_imp", this);
      wr_imp = new("wr_imp", this); ack_imp = new("ack_imp", this);
    endfunction
    function void build_phase(uvm_phase phase);
      if (!uvm_config_db#(uet_cfg)::get(this, "", "cfg", cfg)) `uvm_fatal("SB", "no cfg")
    endfunction

    // soft reset: the test calls this when it pulses CTRL.SOFT_RESET
    function void soft_reset();
      base = cfg.base_psn;
      foreach (bm[i]) bm[i] = 0;
      n_acc = 0; n_commit = 0; err_rkey = 0; err_bounds = 0; err_trunc = 0;
      n_nk_exp = 0;
    endfunction

    function void nack_exp(int code, bit [15:0] psn);
      exp_nk[code].push_back(psn);
      n_nk_exp++;
      bump($sformatf("nack_code%0d", code));
    endfunction

    function void bump(string k); cov[k] = cov.exists(k) ? cov[k] + 1 : 1; endfunction

    function void write_ep(epoch_evt e); cur_epoch++; endfunction
    function void write_wr(wr_beat b);   beats.push_back(b); beat_epoch.push_back(cur_epoch); endfunction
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
      if (idx < 256) bm[idx] = 1;
      else if (!idx[15]) nack_exp(4, psn);          // ahead of the window: NACK
      else bump("psn_behind_window");               // duplicate: re-ACK only
      while (adv < 256 && bm[adv]) adv++;
      if (adv > 1) bump("psn_gap_released");
      for (int i = 0; i < 256; i++) bm[i] = (i + adv < 256) ? bm[i + adv] : 1'b0;
      base += 16'(adv);
      states.push_back({base, sack()});
      n_commit++;
    endfunction

    // the parser's decisions, from the bytes on the wire
    function void write_rx(rx_frame fr);
      byte unsigned h[128];
      int unsigned  n = fr.b.size();
      bit [15:0] et, iplen, dport, psn; bit [7:0] proto, ctl, opc;
      bit [31:0] rkey, len; bit [63:0] off;
      bit fmt, rk, bd;
      n_frames++;
      if (n <= 64) begin bump("runt"); return; end     // TLAST on beat 0: ignored
      foreach (h[i]) h[i] = (i < n) ? fr.b[i] : 8'h00;  // driver zero-fills
      et    = {h[12], h[13]};  iplen = {h[16], h[17]};  proto = h[23];
      dport = {h[36], h[37]};  ctl   = h[42];           psn   = {h[44], h[45]};
      opc   = h[50];
      rkey  = {h[54], h[55], h[56], h[57]};
      off   = {h[58], h[59], h[60], h[61], h[62], h[63], h[64], h[65]};
      len   = {h[66], h[67], h[68], h[69]};
      fmt = (et == 16'h0800) && (proto == 8'h11) && (dport == 16'h12B9) && (ctl == 8'h12) &&
            (opc == 8'h01) && ({17'd0, iplen} == {1'b0, len} + 33'd60);
      rk  = (rkey == cfg.rkey);
      bd  = ({1'b0, off} + {33'd0, len}) <= {33'd0, cfg.mr_len};
      if (!fmt)      begin bump("drop_format"); return; end
      if (!rk)       begin bump("drop_rkey"); err_rkey = 1; nack_exp(1, psn); return; end
      if (!bd)       begin bump("drop_bounds"); err_bounds = 1; nack_exp(2, psn); return; end
      begin
        pkt_rec p = new();
        p.epoch = fr.epoch; p.addr = cfg.mr_base + off; p.len = len;
        for (int i = HDR; i < n && i < HDR + int'(len); i++) p.pl.push_back(fr.b[i]);
        p.trunc = (len != 0) && (n < HDR + len);
        by_epoch[fr.epoch] = p;
        n_acc++;
        if (p.trunc) begin bump("abort_truncated"); err_trunc = 1; nack_exp(3, psn); end
        else begin
          commit(psn);
          bump(len == 0 ? "accept_len0" : (n > HDR + len ? "accept_long_frame" : "accept"));
          if (off[5:0] != 0) bump("unaligned_offset");
        end
      end
    endfunction

    // ---- end-of-test checks ---------------------------------------------------
    function void check_writes();
      foreach (beats[k]) begin
        wr_beat b = beats[k];
        pkt_rec p;
        for (int i = 0; i < 64; i++) if (b.strb[i]) begin
          bit [63:0] a = b.addr + i;
          if (!by_epoch.exists(beat_epoch[k])) begin
            `uvm_error("SB", $sformatf("write 0x%0h during frame %0d, which was not accepted",
                                       a, beat_epoch[k]))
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
            `uvm_error("SB", $sformatf("byte 0x%0h = 0x%02h, expected 0x%02h", a,
                                       b.data[8*i +: 8], p.pl[a - p.addr]))
        end
      end
      foreach (by_epoch[e]) begin
        pkt_rec p = by_epoch[e];
        if (!p.trunc && p.written != p.len)
          `uvm_error("SB", $sformatf("packet at 0x%0h: %0d of %0d bytes written", p.addr,
                                     p.written, p.len))
      end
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
        if ({d[8*0 +: 8], d[8*1 +: 8], d[8*2 +: 8], d[8*3 +: 8], d[8*4 +: 8], d[8*5 +: 8]} != PEER_MAC)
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
      if (states.size() != 0 && (acks.size() == 0 || ptr != states.size()))
        `uvm_error("SB", $sformatf("last ACK is not the final state (cum %0d)", states[$][143:128]))
      if (acks.size() < states.size()) bump("acks_coalesced");
    endfunction

    // every NACK seen: type NACK, a known reason, to the peer; per reason, its
    // PSNs are the model's in order with some missing at most (a NACK that
    // finds the framer's slot taken is dropped; check_csrs counts those)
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
      if (nacks.size() < n_nk_exp) bump("nacks_dropped");
    endfunction

    function void check_csrs(bit [31:0] rx_cnt, bit [31:0] commit_cnt, bit [31:0] exp_psn,
                             bit [31:0] status, bit [31:0] nack_cnt);
      bit [3:0] exp_st = {err_trunc, err_bounds, err_rkey, 1'b0};
      if (rx_cnt != n_acc)         `uvm_error("SB", $sformatf("RX_PKT_CNT %0d != %0d", rx_cnt, n_acc))
      if (commit_cnt != n_commit)  `uvm_error("SB", $sformatf("COMMIT_CNT %0d != %0d", commit_cnt, n_commit))
      if (exp_psn != {16'd0, base}) `uvm_error("SB", $sformatf("EXP_PSN %0d != %0d", exp_psn, base))
      if (status[3:0] != exp_st)   `uvm_error("SB", $sformatf("STATUS 0x%0h != 0x%0h", status[3:0], exp_st))
      // NACK_CNT: sent = NACK frames seen, sent + dropped = the model's NACKs
      if (nack_cnt[15:0] != nacks.size() || nack_cnt[15:0] + nack_cnt[31:16] != n_nk_exp)
        `uvm_error("SB", $sformatf("NACK_CNT sent %0d dropped %0d: %0d NACKs seen, %0d expected",
                                   nack_cnt[15:0], nack_cnt[31:16], nacks.size(), n_nk_exp))
    endfunction

    function void check_phase(uvm_phase phase);
      check_writes();
      check_acks();
      check_nacks();
    endfunction

    function void report_phase(uvm_phase phase);
      string s = "";
      foreach (cov[k]) s = {s, $sformatf("\n  %-22s %0d", k, cov[k])};
      `uvm_info("SB", $sformatf("%0d frames, %0d accepted, %0d committed, %0d write beats, %0d ACKs, %0d NACKs, cum %0d%s",
                n_frames, n_acc, n_commit, beats.size(), acks.size(), nacks.size(), base, s), UVM_LOW)
    endfunction
  endclass

  // ======================================================================= env
  class uet_env extends uvm_env;
    `uvm_component_utils(uet_env)
    uet_cfg    cfg;
    axil_agent axil;
    rx_agent   rx;
    mem_agent  mem;
    tx_agent   tx;
    uet_sb     sb;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void build_phase(uvm_phase phase);
      if (!uvm_config_db#(uet_cfg)::get(this, "", "cfg", cfg)) `uvm_fatal("ENV", "no cfg")
      axil = axil_agent::type_id::create("axil", this);
      rx   = rx_agent::type_id::create("rx", this);
      mem  = mem_agent::type_id::create("mem", this);
      tx   = tx_agent::type_id::create("tx", this);
      sb   = uet_sb::type_id::create("sb", this);
    endfunction
    function void connect_phase(uvm_phase phase);
      rx.mon.frame_ap.connect(sb.rx_imp);
      rx.mon.epoch_ap.connect(sb.ep_imp);
      mem.beat_ap.connect(sb.wr_imp);
      tx.ack_ap.connect(sb.ack_imp);
    endfunction
    function void extract_phase(uvm_phase phase);
      sb.cov["axi_max_bursts_in_flight"] = mem.max_inflight;
      sb.cov["axi_w_before_aw_beats"] = mem.n_w_early;
      sb.cov["axi_bursts"]       = mem.n_bursts;
      sb.cov["axi_4k_or_64beat_splits"] = mem.n_split4k;
      sb.cov["axi_zero_strb_beats"] = mem.n_zero_strb;
    endfunction
  endclass

  // ================================================================= sequences
  // CSR access helper: one item per access, run on the AXI4-Lite sequencer
  class axil_seq extends uvm_object;
    `uvm_object_utils(axil_seq)
    uvm_sequencer #(axil_item) sqr;
    function new(string name = "axil_seq"); super.new(name); endfunction
    task wr(bit [11:0] a, bit [31:0] d);
      axil_item it = axil_item::type_id::create("it");
      it.write = 1; it.addr = a; it.data = d;
      sqr.execute_item(it);
    endtask
    task rd(bit [11:0] a, output bit [31:0] d);
      axil_item it = axil_item::type_id::create("it");
      it.write = 0; it.addr = a;
      sqr.execute_item(it);
      d = it.data;
    endtask
  endclass

  // N packets of the given mix. Good PSNs are handed out in order and shuffled
  // in groups (out-of-order delivery inside the window); a truncated packet is
  // followed by its whole retransmission with the same PSN.
  class pkt_mix_seq extends uvm_sequence #(uet_pkt_item);
    `uvm_object_utils(pkt_mix_seq)
    uet_cfg      cfg;
    int unsigned n = 20;
    int unsigned w[pk_kind_e];         // weights
    int unsigned max_len = 600;
    int unsigned ooo_group = 1;        // 1 = in order
    // throughput mode: every packet fixed_len bytes, written back to back into
    // a contiguous buffer starting at offset lane (stride rounded up to 64 B)
    int unsigned fixed_len = 0;
    int unsigned lane = 0;
    longint unsigned next_off;
    bit [15:0]   next_psn;
    bit [15:0]   pending[$];
    int unsigned sent;                  // frames handed to the driver
    bit [15:0]   held;                 // PSN taken from the pool for this item
    function new(string name = "pkt_mix_seq"); super.new(name); endfunction

    function pk_kind_e pick();
      int unsigned tot = 0, r;
      foreach (w[k]) tot += w[k];
      r = urand(1, tot);
      foreach (w[k]) begin if (r <= w[k]) return k; r -= w[k]; end
      return PK_GOOD;
    endfunction

    function bit [15:0] good_psn();
      if (pending.size() == 0) begin
        for (int i = 0; i < ooo_group; i++) pending.push_back(next_psn + 16'(i));
        next_psn += 16'(ooo_group);
        pending.shuffle();
      end
      return pending.pop_front();
    endfunction

    task send(uet_pkt_item it);
      start_item(it);
      finish_item(it);
      sent++;
    endtask

    function void fill(uet_pkt_item it, int unsigned len);
      it.len = len;
      it.payload = new[len];
      foreach (it.payload[i]) it.payload[i] = 8'(urand(0, 255));
      it.rkey = cfg.rkey;
      if (fixed_len != 0) begin
        it.offset = 64'(lane) + 64'(next_off);
        next_off += (longint'(len) + 63) / 64 * 64;
        return;
      end
      // offsets: often right below a 4 KB boundary, often unaligned
      if (len < cfg.mr_len) begin
        if (urand(0, 1)) begin
          int unsigned b = 4096 * urand(1, cfg.mr_len / 4096 - 1);
          int unsigned o = b - urand(0, (len < 512 ? len : 512));
          it.offset = (o + len <= cfg.mr_len) ? o : 0;
        end else it.offset = urand(0, cfg.mr_len - len);
      end
    endfunction

    task body();
      repeat (n) begin
        uet_pkt_item it = uet_pkt_item::type_id::create("it");
        it.kind = pick();
        fill(it, fixed_len != 0 ? fixed_len : urand(0, max_len));
        it.psn = good_psn();
        held   = it.psn;
        case (it.kind)
          PK_BAD_RKEY: it.rkey = cfg.rkey ^ 32'h1;
          PK_OOB:      it.offset = 64'(cfg.mr_len) - 64'(it.len) + 64'(urand(1, 64));
          PK_WRAP:     it.offset = 64'hFFFF_FFFF_FFFF_FFFF - 64'(urand(0, 255));
          PK_IPLEN: begin
            int d = int'(urand(1, 9));
            if (urand(0, 1)) d = -d;
            it.ip_len = 60 + int'(it.len) + d;
          end
          PK_NOTUET:   it.dport = 16'h12BA;   // != UET port -> format reject
          PK_LONG:     it.extra = urand(1, 130);
          PK_RUNT:     it.cut = urand(1, 64);
          PK_DUP:      it.psn = next_psn - 16'(urand(1, 300));   // old: below the window
          // ahead of the window (base <= next_psn): written, NACKed, not recorded
          PK_AHEAD:    it.psn = next_psn + 16'(urand(256, 4000));
          PK_TRUNC: begin
            if (it.len == 0) fill(it, urand(1, max_len));
            it.cut = urand(65, HDR + it.len - 1);      // also inside the header
          end
          default: ;
        endcase
        // error kinds do not use up a PSN: put it back
        if (it.kind inside {PK_BAD_RKEY, PK_OOB, PK_WRAP, PK_IPLEN, PK_NOTUET, PK_RUNT})
          pending.push_front(it.psn);
        if (it.kind inside {PK_DUP, PK_AHEAD}) pending.push_front(held);   // the pool PSN was not used
        send(it);
        if (it.kind == PK_TRUNC) begin                 // retransmit it whole
          uet_pkt_item rt = uet_pkt_item::type_id::create("rt");
          rt.kind = PK_GOOD; rt.psn = it.psn; rt.rkey = it.rkey; rt.offset = it.offset;
          rt.len = it.len; rt.payload = it.payload;
          send(rt);
        end
      end
    endtask
  endclass

  // ===================================================================== tests
  class uet_base_test extends uvm_test;
    `uvm_component_utils(uet_base_test)
    uet_cfg cfg;
    uet_env env;
    virtual uet_bus_if vif;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction

    function void build_phase(uvm_phase phase);
      cfg = uet_cfg::type_id::create("cfg");
      cfg.base_psn = 16'(urand(0, 65535));
      configure();
      uvm_config_db#(uet_cfg)::set(this, "*", "cfg", cfg);
      env = uet_env::type_id::create("env", this);
      if (!uvm_config_db#(virtual uet_bus_if)::get(this, "", "vif", vif)) `uvm_fatal("TEST", "no vif")
    endfunction
    virtual function void configure(); endfunction
    virtual function void mix(pkt_mix_seq s); endfunction

    task csr_setup(axil_seq a);
      bit [31:0] d;
      a.rd(CSR_ID, d);
      if (d != UET_ID) `uvm_error("TEST", $sformatf("ID 0x%0h", d))
      a.wr(CSR_MR_BASE_LO, cfg.mr_base[31:0]);
      a.wr(CSR_MR_BASE_HI, cfg.mr_base[63:32]);
      a.wr(CSR_MR_LEN, cfg.mr_len);
      a.wr(CSR_MR_RKEY, cfg.rkey);
      a.wr(CSR_BASE_PSN, {16'd0, cfg.base_psn});
      a.wr(CSR_CTRL, 32'h3);                       // ENABLE | SOFT_RESET
      env.sb.soft_reset();
    endtask

    task drain(axil_seq a);
      bit [31:0] st;
      int idle = 0;
      // quiet for longer than the longest B delay: a burst waiting for its B
      // response leaves every bus idle for that long
      int quiet = 64 + int'(cfg.b_delay_max) + (cfg.b_delay_fixed > 0 ? cfg.b_delay_fixed : 0);
      // idle = not ACTIVE for a while, and nothing on RX / TX
      while (idle < quiet) begin
        @(posedge vif.clk);
        if (vif.rx_tvalid || vif.tx_tvalid || vif.awvalid || vif.wvalid || vif.bvalid) idle = 0;
        else idle++;
      end
      a.rd(CSR_STATUS, st);
      if (st[0]) `uvm_error("TEST", "STATUS.ACTIVE still set after drain")
    endtask

    task run_phase(uvm_phase phase);
      axil_seq    a = axil_seq::type_id::create("a");
      pkt_mix_seq s = pkt_mix_seq::type_id::create("s");
      bit [31:0]  rxc, cc, ep, st, nk;
      phase.raise_objection(this);
      wait (vif.rst_n === 1'b1);
      repeat (4) @(posedge vif.clk);
      a.sqr = env.axil.sqr;
      csr_setup(a);
      s.cfg = cfg; s.next_psn = cfg.base_psn;
      mix(s);
      s.start(env.rx.sqr);
      drain(a);
      if (env.sb.n_frames != s.sent)
        `uvm_error("TEST", $sformatf("monitor saw %0d frames, sequence sent %0d", env.sb.n_frames, s.sent))
      if (env.sb.n_commit == 0) `uvm_error("TEST", "no packet committed")
      a.rd(CSR_RX_PKT_CNT, rxc); a.rd(CSR_COMMIT_CNT, cc);
      a.rd(CSR_EXP_PSN, ep);     a.rd(CSR_STATUS, st);
      a.rd(CSR_NACK_CNT, nk);
      env.sb.check_csrs(rxc, cc, ep, st, nk);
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

  // in-order good packets, no back-pressure
  class uet_smoke_test extends uet_base_test;
    `uvm_component_utils(uet_smoke_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    virtual function void mix(pkt_mix_seq s);
      s.n = 24; s.w[PK_GOOD] = 1; s.max_len = 300;
    endfunction
  endclass

  // every error and abort kind between good packets, mild back-pressure
  class uet_err_test extends uet_base_test;
    `uvm_component_utils(uet_err_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    virtual function void configure();
      cfg.aw_ready_pct = 70; cfg.w_ready_pct = 70; cfg.tx_ready_pct = 60; cfg.b_delay_max = 4;
    endfunction
    virtual function void mix(pkt_mix_seq s);
      s.n = 80; s.max_len = 400; s.ooo_group = 4;   // always exercise gap release
      s.w[PK_GOOD] = 4; s.w[PK_BAD_RKEY] = 1; s.w[PK_OOB] = 1; s.w[PK_WRAP] = 1;
      s.w[PK_IPLEN] = 1; s.w[PK_TRUNC] = 2; s.w[PK_LONG] = 1; s.w[PK_RUNT] = 1;
      s.w[PK_NOTUET] = 1; s.w[PK_DUP] = 1; s.w[PK_AHEAD] = 1;
    endfunction
  endclass

  // Throughput: back-to-back in-order packets of +PERF_LEN bytes (default 4096)
  // at lane +PERF_LANE (0) into a contiguous buffer, no back-pressure, every B
  // exactly +PERF_BLAT cycles (16) after its burst's last W. Measures payload
  // bytes per clock between the first and last ACK and checks it against the
  // DMA timing model of dv/verilator/perf_report.py (same recurrence, written
  // out here over the same burst sequence), for the DMA_OUTSTANDING tb_top
  // built: fails more than 2 % off.
  class uet_perf_test extends uet_base_test;
    `uvm_component_utils(uet_perf_test)
    int unsigned plen = 4096, lane = 0, npkt = 40;
    int          blat = 16;
    int          nout = 1;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    virtual function void configure();
      void'($value$plusargs("PERF_LEN=%d", plen));
      void'($value$plusargs("PERF_LANE=%d", lane));
      void'($value$plusargs("PERF_BLAT=%d", blat));
      if (!uvm_config_db#(int)::get(this, "", "dma_outstanding", nout))
        `uvm_fatal("PERF", "tb_top did not publish dma_outstanding")
      cfg.mr_len = 32'h0100_0000;              // 16 MiB
      cfg.b_delay_fixed = blat;
    endfunction
    virtual function void mix(pkt_mix_seq s);
      s.n = npkt; s.fixed_len = plen; s.lane = lane; s.next_off = 0;
      s.w[PK_GOOD] = 1;
    endfunction

    // timing recurrence (see perf_report.py): the frame's header beat waits
    // for the DMA (idle two clocks after its previous packet's last W);
    // payload beat w is written no earlier than with RX beat w + 2; a burst
    // starts with its first W beat once a slot is free (B of burst k-N); B =
    // burst done + 1 + latency (the final one at least done + 2: S_FIN), in
    // order, one per clock; the next frame starts the clock after this one's
    // last payload beat
    function real model_bpc();
      longint stride = (longint'(plen) + 63) / 64 * 64;
      longint np = (longint'(plen) + 63) / 64;
      longint bq[$];
      longint f = 0, idle = 0, first_done = 0, last_done = 0;
      for (int i = 0; i < int'(npkt); i++) begin
        longint off = longint'(lane) + longint'(i) * stride;
        longint start = off - off % 64;
        longint tot = (off + longint'(plen) + 63) / 64 - off / 64;
        longint g = 0, w = 0, h1, t, frame_end = 0;
        h1 = (f + 1 > idle) ? f + 1 : idle;
        t = h1;
        while (g < tot) begin
          longint a = start + 64 * g, b, st, bt;
          int k = bq.size();
          bit fin;
          b = (4096 - a % 4096) / 64;
          if (tot - g < b) b = tot - g;
          if (b > 64) b = 64;
          g += b; fin = (g >= tot);
          st = t + 1;
          if (k >= nout && bq[k - nout] + 1 > st) st = bq[k - nout] + 1;
          for (longint j = 0; j < b; j++) begin
            longint tw = (j == 0) ? st : t + 1;
            if (w < np && h1 + 1 + w > tw) tw = h1 + 1 + w;
            t = tw;
            if (w == np - 1) frame_end = t;
            w++;
          end
          bt = t + 1 + longint'(blat);
          if (fin && t + 2 > bt) bt = t + 2;
          if (k > 0 && bq[k - 1] + 1 > bt) bt = bq[k - 1] + 1;
          bq.push_back(bt);
          if (fin) begin
            if (i == 0) first_done = bt;
            if (i == int'(npkt) - 1) last_done = bt;
          end
        end
        idle = t + 2;
        f = frame_end + 1;
      end
      return real'(npkt - 1) * real'(plen) / real'(last_done - first_done);
    endfunction

    function void check_phase(uvm_phase phase);
      longint unsigned dc;
      real meas, model;
      super.check_phase(phase);
      if (env.sb.acks.size() != npkt) begin
        `uvm_error("PERF", $sformatf("%0d ACKs, expected one per packet (%0d)", env.sb.acks.size(), npkt))
        return;
      end
      dc    = env.sb.acks[npkt - 1].cyc - env.sb.acks[0].cyc;
      meas  = real'(npkt - 1) * real'(plen) / real'(dc);
      model = model_bpc();
      `uvm_info("PERF", $sformatf("len %0d lane %0d B-latency %0d, %0d outstanding: measured %0.2f B/clk, model %0.2f B/clk (%0d packets)",
                plen, lane, blat, nout, meas, model, npkt), UVM_LOW)
      if (meas < model * 0.98 || meas > model * 1.02)
        `uvm_error("PERF", "throughput is more than 2% off the DMA timing model")
    endfunction
  endclass

  // truncated frames under W back-pressure with the next frame already on RX:
  // aborts land while the DMA holds a zero-fill beat (W must stay stable).
  // TX is ready 10 % of the time, so truncation NACKs queue behind ACKs and
  // find the framer's one NACK slot taken (dropped, counted in NACK_CNT)
  class uet_abort_test extends uet_base_test;
    `uvm_component_utils(uet_abort_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    virtual function void configure();
      cfg.rx_valid_pct = 40;   // the next frame arrives while the zero-fill beat is held
      cfg.aw_ready_pct = 50; cfg.w_ready_pct = 25; cfg.tx_ready_pct = 10; cfg.b_delay_max = 6;
    endfunction
    virtual function void mix(pkt_mix_seq s);
      s.n = 120; s.max_len = 1200; s.ooo_group = 3;
      s.w[PK_GOOD] = 2; s.w[PK_TRUNC] = 4;
    endfunction
  endclass

  // long random mix: out-of-order PSNs, random back-pressure everywhere
  class uet_rand_test extends uet_base_test;
    `uvm_component_utils(uet_rand_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    virtual function void configure();
      cfg.randomize_bp();
    endfunction
    virtual function void mix(pkt_mix_seq s);
      int unsigned n;
      if (!$value$plusargs("NPKT=%d", n)) n = 200;
      s.n = n; s.max_len = 1200; s.ooo_group = urand(2, 8);
      s.w[PK_GOOD] = 12; s.w[PK_BAD_RKEY] = 1; s.w[PK_OOB] = 1; s.w[PK_WRAP] = 1;
      s.w[PK_IPLEN] = 1; s.w[PK_TRUNC] = 2; s.w[PK_LONG] = 1; s.w[PK_RUNT] = 1;
      s.w[PK_NOTUET] = 1; s.w[PK_DUP] = 1; s.w[PK_AHEAD] = 1;
      `uvm_info("TEST", $sformatf("rand: %0d pkts, ooo_group %0d, rx %0d%% aw %0d%% w %0d%% tx %0d%% bdly<=%0d",
                n, s.ooo_group, cfg.rx_valid_pct, cfg.aw_ready_pct, cfg.w_ready_pct,
                cfg.tx_ready_pct, cfg.b_delay_max), UVM_LOW)
    endfunction
  endclass
endpackage
