// =============================================================================
// uet_csr.sv — AXI4-Lite slave register block for the UET->AXI bridge.
//
// Single-outstanding, Xilinx-style minimal AXI4-Lite slave. See
// docs/register_map.md for the register map. Research/DV model, not compliant.
// =============================================================================
`include "uet_pkg.sv"

module uet_csr
  import uet_pkg::*;
(
    input  logic         clk,
    input  logic         rst_n,

    // ---- AXI4-Lite slave ----------------------------------------------------
    input  logic [11:0]  s_axil_awaddr,
    input  logic         s_axil_awvalid,
    output logic         s_axil_awready,
    input  logic [31:0]  s_axil_wdata,
    input  logic [3:0]   s_axil_wstrb,
    input  logic         s_axil_wvalid,
    output logic         s_axil_wready,
    output logic [1:0]   s_axil_bresp,
    output logic         s_axil_bvalid,
    input  logic         s_axil_bready,
    input  logic [11:0]  s_axil_araddr,
    input  logic         s_axil_arvalid,
    output logic         s_axil_arready,
    output logic [31:0]  s_axil_rdata,
    output logic [1:0]   s_axil_rresp,
    output logic         s_axil_rvalid,
    input  logic         s_axil_rready,

    // ---- configuration out --------------------------------------------------
    output logic         cfg_enable,
    output logic         cfg_nack_dis,     // CTRL.NACK_DIS: send no NACKs
    output logic         cfg_soft_reset,   // 1-cycle pulse
    output logic [63:0]  cfg_mr_base,
    output logic [31:0]  cfg_mr_len,
    output logic [31:0]  cfg_mr_rkey,
    output logic [15:0]  cfg_base_psn,

    // ---- status in ----------------------------------------------------------
    input  logic         sts_busy,         // >=1 transaction in flight
    input  logic         sts_rx_pkt_inc,   // pulse: accepted packet
    input  logic         sts_rkey_err,     // pulse: rkey mismatch drop
    input  logic         sts_bounds_err,   // pulse: bounds violation drop
    input  logic         sts_trunc_err,    // pulse: accepted frame ended short
    input  logic         sts_commit_inc,   // pulse: packet fully written (commit)
    input  logic         sts_nack_sent,    // pulse: a NACK frame left on TX
    input  logic [1:0]   sts_nack_drop,    // NACKs dropped this cycle (0..2)
    input  logic [15:0]  sts_exp_psn       // live next-expected PSN (scoreboard)
);

  // ---- registers ------------------------------------------------------------
  logic        ctrl_enable, ctrl_nack_dis;
  logic [15:0] nack_sent_cnt, nack_drop_cnt;
  logic [31:0] mr_base_lo, mr_base_hi;
  logic [31:0] mr_len, mr_rkey, base_psn;
  logic [31:0] rx_pkt_cnt, commit_cnt;
  logic        err_rkey, err_bounds, err_trunc;

  assign cfg_enable   = ctrl_enable;
  assign cfg_nack_dis = ctrl_nack_dis;
  assign cfg_mr_base  = {mr_base_hi, mr_base_lo};
  assign cfg_mr_len   = mr_len;
  assign cfg_mr_rkey  = mr_rkey;
  assign cfg_base_psn = base_psn[15:0];

  // ---- write channel --------------------------------------------------------
  logic aw_en;
  logic wr_fire;
  assign wr_fire = s_axil_awready & s_axil_awvalid & s_axil_wready & s_axil_wvalid;

  // byte-strobed write helper (Verilog-2005 function form so the open-source
  // Yosys frontend used by `make formal` can read it, too)
  function automatic [31:0] wr_bytes(input [31:0] cur,
                                     input [31:0] wd,
                                     input [3:0]  be);
    for (int b = 0; b < 4; b++)
      wr_bytes[8*b +: 8] = be[b] ? wd[8*b +: 8] : cur[8*b +: 8];
  endfunction

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      s_axil_awready <= 1'b0;
      s_axil_wready  <= 1'b0;
      aw_en          <= 1'b1;
    end else begin
      if (!s_axil_awready && s_axil_awvalid && s_axil_wvalid && aw_en) begin
        s_axil_awready <= 1'b1;
        s_axil_wready  <= 1'b1;
        aw_en          <= 1'b0;
      end else begin
        s_axil_awready <= 1'b0;
        s_axil_wready  <= 1'b0;
      end
      if (s_axil_bvalid && s_axil_bready)
        aw_en <= 1'b1;
    end
  end

  // B response
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      s_axil_bvalid <= 1'b0;
      s_axil_bresp  <= 2'b00;
    end else begin
      if (wr_fire && !s_axil_bvalid) begin
        s_axil_bvalid <= 1'b1;
        s_axil_bresp  <= 2'b00;             // always OKAY
      end else if (s_axil_bvalid && s_axil_bready) begin
        s_axil_bvalid <= 1'b0;
      end
    end
  end

  // register update (write + status side effects)
  logic soft_reset_q;
  assign cfg_soft_reset = soft_reset_q;

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      ctrl_enable  <= 1'b0;
      ctrl_nack_dis <= 1'b0;
      nack_sent_cnt <= 16'd0;
      nack_drop_cnt <= 16'd0;
      mr_base_lo   <= 32'd0;
      mr_base_hi   <= 32'd0;
      mr_len       <= 32'd0;
      mr_rkey      <= 32'd0;
      base_psn     <= 32'd0;
      rx_pkt_cnt   <= 32'd0;
      commit_cnt   <= 32'd0;
      err_rkey     <= 1'b0;
      err_bounds   <= 1'b0;
      err_trunc    <= 1'b0;
      soft_reset_q <= 1'b0;
    end else begin
      soft_reset_q <= 1'b0;

      // CSR writes
      if (wr_fire) begin
        unique case (s_axil_awaddr)
          CSR_CTRL: begin
            if (s_axil_wstrb[0]) begin
              ctrl_enable   <= s_axil_wdata[CTRL_ENABLE];
              soft_reset_q  <= s_axil_wdata[CTRL_SOFT_RST];
              ctrl_nack_dis <= s_axil_wdata[CTRL_NACK_DIS];
            end
          end
          CSR_STATUS: begin
            // write-1-to-clear sticky error bits
            if (s_axil_wstrb[0]) begin
              if (s_axil_wdata[1]) err_rkey   <= 1'b0;
              if (s_axil_wdata[2]) err_bounds <= 1'b0;
              if (s_axil_wdata[3]) err_trunc  <= 1'b0;
            end
          end
          CSR_MR_BASE_LO: mr_base_lo <= wr_bytes(mr_base_lo, s_axil_wdata, s_axil_wstrb);
          CSR_MR_BASE_HI: mr_base_hi <= wr_bytes(mr_base_hi, s_axil_wdata, s_axil_wstrb);
          CSR_MR_LEN:     mr_len     <= wr_bytes(mr_len,     s_axil_wdata, s_axil_wstrb);
          CSR_MR_RKEY:    mr_rkey    <= wr_bytes(mr_rkey,    s_axil_wdata, s_axil_wstrb);
          CSR_BASE_PSN:   base_psn   <= wr_bytes(base_psn,   s_axil_wdata, s_axil_wstrb);
          default: /* RO / unmapped: ignore */ ;
        endcase
      end

      // soft reset clears scoreboard-visible state
      if (soft_reset_q) begin
        rx_pkt_cnt <= 32'd0;
        commit_cnt <= 32'd0;
        err_rkey   <= 1'b0;
        err_bounds <= 1'b0;
        err_trunc  <= 1'b0;
        nack_sent_cnt <= 16'd0;
        nack_drop_cnt <= 16'd0;
      end else begin
        if (sts_nack_sent)  nack_sent_cnt <= nack_sent_cnt + 16'd1;   // wraps
        nack_drop_cnt <= nack_drop_cnt + {14'd0, sts_nack_drop};
        if (sts_rx_pkt_inc) rx_pkt_cnt <= rx_pkt_cnt + 32'd1;
        if (sts_commit_inc) commit_cnt <= commit_cnt + 32'd1;
        if (sts_rkey_err)   err_rkey   <= 1'b1;
        if (sts_bounds_err) err_bounds <= 1'b1;
        if (sts_trunc_err)  err_trunc  <= 1'b1;
      end
    end
  end

  // ---- read channel ---------------------------------------------------------
  logic [11:0] araddr_q;
  logic [31:0] status_word;
  assign status_word = {28'd0, err_trunc, err_bounds, err_rkey, (ctrl_enable & sts_busy)};

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      s_axil_arready <= 1'b0;
      araddr_q       <= 12'd0;
    end else begin
      if (!s_axil_arready && s_axil_arvalid && !s_axil_rvalid) begin
        s_axil_arready <= 1'b1;
        araddr_q       <= s_axil_araddr;
      end else begin
        s_axil_arready <= 1'b0;
      end
    end
  end

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      s_axil_rvalid <= 1'b0;
      s_axil_rresp  <= 2'b00;
      s_axil_rdata  <= 32'd0;
    end else begin
      if (s_axil_arready && s_axil_arvalid && !s_axil_rvalid) begin
        s_axil_rvalid <= 1'b1;
        s_axil_rresp  <= 2'b00;
        unique case (araddr_q)
          CSR_CTRL:       s_axil_rdata <= {29'd0, ctrl_nack_dis, 1'b0, ctrl_enable};
          CSR_STATUS:     s_axil_rdata <= status_word;
          CSR_MR_BASE_LO: s_axil_rdata <= mr_base_lo;
          CSR_MR_BASE_HI: s_axil_rdata <= mr_base_hi;
          CSR_MR_LEN:     s_axil_rdata <= mr_len;
          CSR_MR_RKEY:    s_axil_rdata <= mr_rkey;
          CSR_BASE_PSN:   s_axil_rdata <= base_psn;
          CSR_RX_PKT_CNT: s_axil_rdata <= rx_pkt_cnt;
          CSR_ID:         s_axil_rdata <= UET_ID_VALUE;
          CSR_EXP_PSN:    s_axil_rdata <= {16'd0, sts_exp_psn};
          CSR_COMMIT_CNT: s_axil_rdata <= commit_cnt;
          CSR_NACK_CNT:   s_axil_rdata <= {nack_drop_cnt, nack_sent_cnt};
          default:        s_axil_rdata <= 32'd0;
        endcase
      end else if (s_axil_rvalid && s_axil_rready) begin
        s_axil_rvalid <= 1'b0;
      end
    end
  end

`ifdef FORMAL
  // Internal-state invariants that make the interface proof in
  // dv/formal/fv_uet_csr.sv k-inductive (the harness can't see internals).
  // aw_en is low exactly while a write is being accepted or answered.
  reg f_past_valid = 1'b0;
  always @(posedge clk) f_past_valid <= 1'b1;
  always @(*) if (f_past_valid && rst_n) begin
    assert (aw_en == !(s_axil_awready || s_axil_bvalid));
    assert (!(s_axil_arready && s_axil_rvalid));
  end

  // Counter semantics, against a model kept from the status ports alone: each
  // pulse counts once, soft reset wins over a same-cycle pulse, and a read
  // returns the count at the cycle the read was accepted.
  reg [31:0] f_rx, f_commit;
  reg [15:0] f_nsent, f_ndrop;          // NACK_CNT halves: wrap at 2^16
  always @(posedge clk)
    if (!rst_n || cfg_soft_reset) begin
      f_rx <= 32'd0; f_commit <= 32'd0; f_nsent <= 16'd0; f_ndrop <= 16'd0;
    end else begin
      f_rx     <= f_rx     + {31'd0, sts_rx_pkt_inc};
      f_commit <= f_commit + {31'd0, sts_commit_inc};
      f_nsent  <= f_nsent  + {15'd0, sts_nack_sent};
      f_ndrop  <= f_ndrop  + {14'd0, sts_nack_drop};
    end
  reg        f_rd_cnt;
  reg [31:0] f_rd_val;
  always @(posedge clk) begin
    f_rd_cnt <= s_axil_arready && s_axil_arvalid && !s_axil_rvalid &&
                (araddr_q == CSR_RX_PKT_CNT || araddr_q == CSR_COMMIT_CNT ||
                 araddr_q == CSR_NACK_CNT);
    f_rd_val <= (araddr_q == CSR_RX_PKT_CNT) ? f_rx :
                (araddr_q == CSR_COMMIT_CNT) ? f_commit : {f_ndrop, f_nsent};
  end
  always @(*) if (f_past_valid && rst_n) begin
    assert (rx_pkt_cnt == f_rx && commit_cnt == f_commit);
    assert (nack_sent_cnt == f_nsent && nack_drop_cnt == f_ndrop);
    if (f_rd_cnt) assert (s_axil_rvalid && s_axil_rdata == f_rd_val);
  end
`endif

endmodule
