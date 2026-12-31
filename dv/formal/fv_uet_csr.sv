// =============================================================================
// fv_uet_csr.sv — formal harness for uet_csr (AXI4-Lite slave + register file).
//
// All DUT inputs are free (top-level ports). The harness constrains them to a
// legal AXI4-Lite manager and checks the slave side:
//
//   * reset values, handshake stability (B / R held until accepted, payload
//     stable), OKAY responses, AWREADY == WREADY;
//   * exact transaction accounting: one B per accepted write, one R per
//     accepted read, never more than one of each outstanding;
//   * bounded wait: a presented write / read is accepted within 1 idle cycle
//     whenever the slave is not holding an un-accepted response;
//   * register semantics: byte-strobed writes land exactly, registers hold
//     otherwise, CTRL.soft_reset is a 1-cycle pulse, reads return the value
//     the register held when the read was accepted (ID, live EXP_PSN,
//     unmapped -> 0); RX_PKT_CNT / COMMIT_CNT count each pulse once, clear
//     on soft reset and read back exactly; NACK_CNT's two 16-bit halves count
//     NACKs sent (one per pulse) and dropped (0..2 a cycle), wrap, clear on
//     soft reset and read back exactly (counters checked inside uet_csr.sv,
//     which can see them); CTRL.NACK_DIS is a plain RW bit.
//
// Run by dv/formal/Makefile (BMC + k-induction + cover). Research/DV model.
// =============================================================================
`default_nettype none
`include "uet_pkg.sv"

module fv_uet_csr (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [11:0] awaddr,
    input  wire        awvalid,
    input  wire [31:0] wdata,
    input  wire [3:0]  wstrb,
    input  wire        wvalid,
    input  wire        bready,
    input  wire [11:0] araddr,
    input  wire        arvalid,
    input  wire        rready,
    input  wire        sts_busy,
    input  wire        sts_rx_pkt_inc,
    input  wire        sts_rkey_err,
    input  wire        sts_bounds_err,
    input  wire        sts_trunc_err,
    input  wire        sts_commit_inc,
    input  wire        sts_nack_sent,
    input  wire [1:0]  sts_nack_drop,
    input  wire [15:0] sts_exp_psn
);
  wire        awready, wready, bvalid, arready, rvalid;
  wire [1:0]  bresp, rresp;
  wire [31:0] rdata;
  wire        cfg_enable, cfg_soft_reset, cfg_nack_dis;
  wire [63:0] cfg_mr_base;
  wire [31:0] cfg_mr_len, cfg_mr_rkey;
  wire [15:0] cfg_base_psn;

  uet_csr dut (
      .clk(clk), .rst_n(rst_n),
      .s_axil_awaddr(awaddr), .s_axil_awvalid(awvalid), .s_axil_awready(awready),
      .s_axil_wdata(wdata), .s_axil_wstrb(wstrb), .s_axil_wvalid(wvalid),
      .s_axil_wready(wready), .s_axil_bresp(bresp), .s_axil_bvalid(bvalid),
      .s_axil_bready(bready), .s_axil_araddr(araddr), .s_axil_arvalid(arvalid),
      .s_axil_arready(arready), .s_axil_rdata(rdata), .s_axil_rresp(rresp),
      .s_axil_rvalid(rvalid), .s_axil_rready(rready),
      .cfg_enable(cfg_enable), .cfg_soft_reset(cfg_soft_reset), .cfg_nack_dis(cfg_nack_dis),
      .cfg_mr_base(cfg_mr_base), .cfg_mr_len(cfg_mr_len),
      .cfg_mr_rkey(cfg_mr_rkey), .cfg_base_psn(cfg_base_psn),
      .sts_busy(sts_busy), .sts_rx_pkt_inc(sts_rx_pkt_inc),
      .sts_rkey_err(sts_rkey_err), .sts_bounds_err(sts_bounds_err),
      .sts_trunc_err(sts_trunc_err),
      .sts_commit_inc(sts_commit_inc), .sts_nack_sent(sts_nack_sent),
      .sts_nack_drop(sts_nack_drop), .sts_exp_psn(sts_exp_psn));

  // ---- start in reset -------------------------------------------------------
  reg f_past_valid = 1'b0;
  always @(posedge clk) f_past_valid <= 1'b1;
  always @(*) if (!f_past_valid) assume (!rst_n);

  // ---- AXI4-Lite manager assumptions ----------------------------------------
  always @(*) if (!rst_n) assume (!awvalid && !wvalid && !arvalid);

  // Previous-cycle copies kept in explicit registers so these assumptions can be
  // combinational: Yosys checks a clocked immediate property one step late, and
  // a late assumption would let the solver violate it in the final BMC step.
  reg        p_rst_n, p_aw_stall, p_w_stall, p_ar_stall;
  reg [11:0] p_awaddr, p_araddr;
  reg [31:0] p_wdata;
  reg [3:0]  p_wstrb;
  always @(posedge clk) begin
    p_rst_n    <= rst_n;
    p_aw_stall <= awvalid && !awready;
    p_w_stall  <= wvalid  && !wready;
    p_ar_stall <= arvalid && !arready;
    p_awaddr   <= awaddr;  p_araddr <= araddr;
    p_wdata    <= wdata;   p_wstrb  <= wstrb;
  end

  always @(*) if (f_past_valid && rst_n && p_rst_n) begin
    if (p_aw_stall) assume (awvalid && awaddr == p_awaddr);
    if (p_w_stall)  assume (wvalid && wdata == p_wdata && wstrb == p_wstrb);
    if (p_ar_stall) assume (arvalid && araddr == p_araddr);
  end

  // ---- handshakes / bookkeeping ---------------------------------------------
  wire aw_hs = awvalid && awready;
  wire w_hs  = wvalid  && wready;
  wire b_hs  = bvalid  && bready;
  wire ar_hs = arvalid && arready;
  wire r_hs  = rvalid  && rready;
  wire wr_fire = aw_hs && w_hs;

  reg [1:0] f_wr_out, f_rd_out;     // accepted-but-unanswered transactions
  reg [1:0] f_aw_wait, f_ar_wait;   // idle cycles a presented request waited
  reg [11:0] f_araddr;              // address of the read in flight
  always @(posedge clk) begin
    if (!rst_n) begin
      f_wr_out <= 2'd0; f_rd_out <= 2'd0; f_aw_wait <= 2'd0; f_ar_wait <= 2'd0;
    end else begin
      f_wr_out  <= f_wr_out + {1'b0, aw_hs} - {1'b0, b_hs};
      f_rd_out  <= f_rd_out + {1'b0, ar_hs} - {1'b0, r_hs};
      f_aw_wait <= (awvalid && wvalid && !awready && !bvalid) ? f_aw_wait + 2'd1 : 2'd0;
      f_ar_wait <= (arvalid && !arready && !rvalid)           ? f_ar_wait + 2'd1 : 2'd0;
    end
    if (ar_hs) f_araddr <= araddr;
  end

  function automatic [31:0] f_merge(input [31:0] cur, input [31:0] wd, input [3:0] be);
    for (int b = 0; b < 4; b++)
      f_merge[8*b +: 8] = be[b] ? wd[8*b +: 8] : cur[8*b +: 8];
  endfunction

  // ---- slave assertions -----------------------------------------------------
  always @(*) if (f_past_valid && rst_n) begin
    assert (awready == wready);
    assert (!awready || (awvalid && wvalid));   // never accepts a phantom request
    assert (!arready || arvalid);
    assert (f_wr_out <= 2'd1 && f_rd_out <= 2'd1);
    assert (bvalid == (f_wr_out == 2'd1));      // B iff exactly one write owed
    assert (rvalid == (f_rd_out == 2'd1));      // R iff exactly one read owed
    assert (!(aw_hs && bvalid) && !(ar_hs && rvalid));
    if (bvalid) assert (bresp == 2'b00);
    if (rvalid) assert (rresp == 2'b00);
    assert (f_aw_wait <= 2'd1 && f_ar_wait <= 2'd1);
  end

  always @(posedge clk) if (f_past_valid) begin
    // reset values
    if (!$past(rst_n)) begin
      assert (!awready && !wready && !bvalid && !arready && !rvalid);
      assert (!cfg_enable && !cfg_soft_reset && !cfg_nack_dis);
      assert (cfg_mr_base == 64'd0 && cfg_mr_len == 32'd0 &&
              cfg_mr_rkey == 32'd0 && cfg_base_psn == 16'd0);
    end else begin
      // responses held, unchanged, until accepted
      if ($past(bvalid && !bready)) assert (bvalid && bresp == $past(bresp));
      if ($past(rvalid && !rready))
        assert (rvalid && rdata == $past(rdata) && rresp == $past(rresp));

      // register file: exact byte-strobed update, otherwise hold
      if ($past(wr_fire) && $past(awaddr) == uet_pkg::CSR_MR_LEN)
        assert (cfg_mr_len == f_merge($past(cfg_mr_len), $past(wdata), $past(wstrb)));
      else assert (cfg_mr_len == $past(cfg_mr_len));

      if ($past(wr_fire) && $past(awaddr) == uet_pkg::CSR_MR_RKEY)
        assert (cfg_mr_rkey == f_merge($past(cfg_mr_rkey), $past(wdata), $past(wstrb)));
      else assert (cfg_mr_rkey == $past(cfg_mr_rkey));

      if ($past(wr_fire) && $past(awaddr) == uet_pkg::CSR_MR_BASE_LO)
        assert (cfg_mr_base[31:0] ==
                f_merge($past(cfg_mr_base[31:0]), $past(wdata), $past(wstrb)));
      else assert (cfg_mr_base[31:0] == $past(cfg_mr_base[31:0]));

      if ($past(wr_fire) && $past(awaddr) == uet_pkg::CSR_MR_BASE_HI)
        assert (cfg_mr_base[63:32] ==
                f_merge($past(cfg_mr_base[63:32]), $past(wdata), $past(wstrb)));
      else assert (cfg_mr_base[63:32] == $past(cfg_mr_base[63:32]));

      if ($past(wr_fire) && $past(awaddr) == uet_pkg::CSR_BASE_PSN) begin
        assert (cfg_base_psn[7:0]  == ($past(wstrb[0]) ? $past(wdata[7:0])
                                                       : $past(cfg_base_psn[7:0])));
        assert (cfg_base_psn[15:8] == ($past(wstrb[1]) ? $past(wdata[15:8])
                                                       : $past(cfg_base_psn[15:8])));
      end else assert (cfg_base_psn == $past(cfg_base_psn));

      // CTRL: enable bit + self-clearing soft-reset pulse
      if ($past(wr_fire) && $past(awaddr) == uet_pkg::CSR_CTRL && $past(wstrb[0])) begin
        assert (cfg_enable == $past(wdata[0]));
        assert (cfg_soft_reset == $past(wdata[1]));
        assert (cfg_nack_dis == $past(wdata[2]));
      end else begin
        assert (cfg_enable == $past(cfg_enable));
        assert (cfg_nack_dis == $past(cfg_nack_dis));
        assert (!cfg_soft_reset);
      end

      // read data = register value at the cycle the read was accepted
      if (rvalid && !$past(rvalid)) begin
        case (f_araddr)
          uet_pkg::CSR_CTRL:       begin assert (rdata == {29'd0, $past(cfg_nack_dis), 1'b0, $past(cfg_enable)}); end
          uet_pkg::CSR_MR_BASE_LO: begin assert (rdata == $past(cfg_mr_base[31:0])); end
          uet_pkg::CSR_MR_BASE_HI: begin assert (rdata == $past(cfg_mr_base[63:32])); end
          uet_pkg::CSR_MR_LEN:     begin assert (rdata == $past(cfg_mr_len)); end
          uet_pkg::CSR_MR_RKEY:    begin assert (rdata == $past(cfg_mr_rkey)); end
          uet_pkg::CSR_BASE_PSN:   begin assert (rdata[15:0] == $past(cfg_base_psn)); end
          uet_pkg::CSR_ID:         begin assert (rdata == uet_pkg::UET_ID_VALUE); end
          uet_pkg::CSR_EXP_PSN:    begin assert (rdata == {16'd0, $past(sts_exp_psn)}); end
          // counters: checked in uet_csr.sv (`ifdef FORMAL), which sees them
          uet_pkg::CSR_STATUS, uet_pkg::CSR_RX_PKT_CNT, uet_pkg::CSR_COMMIT_CNT,
          uet_pkg::CSR_NACK_CNT: ;
          default:                 begin assert (rdata == 32'd0); end
        endcase
      end
    end
  end

  // ---- reachability ---------------------------------------------------------
  reg [2:0] f_nwr;
  always @(posedge clk)
    if (!rst_n) f_nwr <= 3'd0; else if (b_hs && f_nwr != 3'd7) f_nwr <= f_nwr + 3'd1;

  always @(posedge clk) if (f_past_valid && rst_n) begin
    cover (b_hs);                                              // a write completes
    cover (r_hs && f_araddr == uet_pkg::CSR_ID);               // ID read back
    cover (cfg_soft_reset);                                    // soft-reset pulse
    cover (r_hs && f_araddr == uet_pkg::CSR_COMMIT_CNT && rdata == 32'd2); // 2 commits read
    cover (f_nwr == 3'd2 && r_hs);                             // 2 writes then a read
    cover ($past(bvalid && !bready) && b_hs);                  // B back-pressured
    cover (r_hs && f_araddr == uet_pkg::CSR_NACK_CNT && rdata == {16'd2, 16'd1}); // NACKs read
    cover (cfg_nack_dis);                                      // NACK_DIS set
  end
endmodule
`default_nettype wire
