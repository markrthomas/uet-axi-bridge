// =============================================================================
// uet_pkg.sv — constants, header offsets and types for the UET->AXI4-MM bridge.
//
// Disclaimer: design-verification / research model, NOT a compliant Ultra
// Ethernet Transport implementation. See docs/register_map.md for the field
// layout this package encodes and the v1 simplifications.
//
// Byte/bit convention: the 512-bit AXI4-Stream carries wire byte k in
// tdata[8*k +: 8] (byte 0 in the low lane). Multi-byte *header* fields are
// big-endian on the wire, so field extraction concatenates MSB..LSB bytes
// explicitly (see uet_rx_parser.sv).
// =============================================================================
`ifndef UET_PKG_SV
`define UET_PKG_SV
package uet_pkg;
  // Constants below are a shared, documented set; not every one is referenced
  // by every module that imports the package (yet). Silence Verilator's
  // per-instance UNUSEDPARAM for the package as a whole.
  /* verilator lint_off UNUSEDPARAM */

  // ---- datapath geometry ----------------------------------------------------
  localparam int unsigned DATA_W = 512;              // stream / AXI data width
  localparam int unsigned KEEP_W = DATA_W/8;         // 64 byte lanes
  localparam int unsigned ADDR_W = 64;               // host AXI address width
  localparam int unsigned BYTES_PER_BEAT = DATA_W/8; // 64

  // ---- header geometry (bytes); see docs/register_map.md --------------------
  localparam int unsigned OUTER_LEN   = 42;          // Eth14 + IPv4 20 + UDP 8
  localparam int unsigned PDS_LEN     = 8;           // RUD request header
  localparam int unsigned SES_LEN     = 24;          // RDMA-Write header (subset)
  localparam int unsigned PROLOGUE_LEN = OUTER_LEN + PDS_LEN + SES_LEN; // 74
  // IPv4 total length of an RDMA-Write = IP_TOTLEN_OVERHEAD + ses.length
  // (IPv4 20 + UDP 8 + PDS 8 + SES 24); mirrored in dv/cocotb/bfm.py
  localparam logic [15:0] IP_TOTLEN_OVERHEAD = 16'd60;
  // Largest payload an accepted packet can carry: the parser requires
  // IPv4 total length == 60 + ses.length and the total length is 16 bits.
  // The DMA's counters are sized for it (DMA contract: length <= MAX_PAYLOAD):
  //   beats per packet <= ceil((63 + 65475) / 64) = 1025  -> 11 bits
  //   beats per burst  <= 4096 / 64 = 64                    ->  7 bits
  localparam logic [31:0] MAX_PAYLOAD = 32'd65475;

  // outer header byte offsets
  localparam int unsigned OFF_ETHERTYPE = 12;
  localparam int unsigned OFF_IP_VERIHL = 14;
  localparam int unsigned OFF_IP_TOTLEN = 16;  // 2B, IPv4 total length
  localparam int unsigned OFF_IP_PROTO  = 23;
  localparam int unsigned OFF_UDP_DPORT = 36;
  // PDS (offset 42)
  localparam int unsigned OFF_PDS_CTL   = 42;
  localparam int unsigned OFF_PDS_FLAGS = 43;
  localparam int unsigned OFF_PDS_PSN   = 44;  // 2B
  localparam int unsigned OFF_PDS_SPDC  = 46;  // 2B
  localparam int unsigned OFF_PDS_DPDC  = 48;  // 2B
  // SES (offset 50)
  localparam int unsigned OFF_SES_OPC   = 50;  // 1B
  localparam int unsigned OFF_SES_FLAGS = 51;  // 1B
  localparam int unsigned OFF_SES_MSGID = 52;  // 2B
  localparam int unsigned OFF_SES_RKEY  = 54;  // 4B
  localparam int unsigned OFF_SES_OFFS  = 58;  // 8B
  localparam int unsigned OFF_SES_LEN   = 66;  // 4B

  // ---- expected header constants --------------------------------------------
  localparam logic [15:0] ETHERTYPE_IPV4 = 16'h0800;
  localparam logic [7:0]  IP_PROTO_UDP   = 8'h11;
  localparam logic [15:0] UET_UDP_PORT   = 16'h12B9;   // 4793: IANA "uet" UDP port (UEC)
  localparam logic [3:0]  PDS_TYPE_RUD_REQ = 4'h1;     // pds.ctl[7:4]
  localparam logic [3:0]  PDS_TYPE_ACK     = 4'h3;     // pds.ctl[7:4] (TX ACK)
  localparam logic [3:0]  PDS_TYPE_NACK    = 4'h4;     // pds.ctl[7:4] (TX NACK)
  localparam logic [3:0]  PDS_NEXTHDR_SES  = 4'h2;     // pds.ctl[3:0]
  localparam logic [3:0]  PDS_NEXTHDR_NONE = 4'h0;     // ACK carries no SES

  // PSN scoreboard window + how much of the SACK bitmap the 64B ACK carries
  localparam int unsigned PSN_WIN   = 256;
  localparam int unsigned SACK_BYTES = 16;             // 128 bits in the ACK
  localparam logic [7:0]  UET_OP_RDMA_WRITE = 8'h01;   // ses.opcode

  // NACK reason (pds.flags byte of a NACK frame, offset 43)
  localparam logic [7:0]  NACK_RKEY   = 8'd1;    // R_Key mismatch (packet dropped)
  localparam logic [7:0]  NACK_BOUNDS = 8'd2;    // offset + length past MR_LEN (dropped)
  localparam logic [7:0]  NACK_TRUNC  = 8'd3;    // accepted frame ended short (not committed)
  localparam logic [7:0]  NACK_OOW    = 8'd4;    // PSN ahead of the scoreboard window

  // ack / nack frame field offsets (TX, 64 B frame)
  localparam int unsigned OFF_ACK_CUM   = 44;    // 2B cumulative PSN (next expected)
  localparam int unsigned OFF_NACK_PSN  = 46;    // 2B NACKed PSN (0 in an ACK)
  localparam int unsigned OFF_ACK_SACK  = 48;    // 16B SACK bitmap

  // CTRL bits
  localparam int unsigned CTRL_ENABLE   = 0;
  localparam int unsigned CTRL_SOFT_RST = 1;     // self-clearing
  localparam int unsigned CTRL_NACK_DIS = 2;     // 1: send no NACKs

  // ses.flags bit positions
  localparam int unsigned SES_FLAG_SOM = 0;
  localparam int unsigned SES_FLAG_EOM = 1;
  localparam int unsigned SES_FLAG_HD  = 2;
  localparam int unsigned SES_FLAG_ACK = 3;

  // ---- CSR byte offsets (AXI4-Lite) -----------------------------------------
  localparam logic [11:0] CSR_CTRL       = 12'h00;
  localparam logic [11:0] CSR_STATUS     = 12'h04;
  localparam logic [11:0] CSR_MR_BASE_LO = 12'h08;
  localparam logic [11:0] CSR_MR_BASE_HI = 12'h0C;
  localparam logic [11:0] CSR_MR_LEN     = 12'h10;
  localparam logic [11:0] CSR_MR_RKEY    = 12'h14;
  localparam logic [11:0] CSR_BASE_PSN   = 12'h18;
  localparam logic [11:0] CSR_RX_PKT_CNT = 12'h1C;
  localparam logic [11:0] CSR_ID         = 12'h20;
  localparam logic [11:0] CSR_EXP_PSN    = 12'h24;   // RO live next-expected PSN
  localparam logic [11:0] CSR_COMMIT_CNT = 12'h28;   // RO packets written + ACKed
  localparam logic [11:0] CSR_NACK_CNT   = 12'h2C;   // RO [15:0] NACKs sent, [31:16] dropped

  localparam logic [31:0] UET_ID_VALUE = 32'h5545_5401; // "UET" + v1

  // ---- AXI4 fixed encodings used by the DMA write engine --------------------
  localparam logic [2:0] AXSIZE_64B  = 3'b110;  // 64 bytes/beat
  localparam logic [1:0] AXBURST_INCR = 2'b01;

  // ---- parser -> DMA write descriptor ---------------------------------------
  typedef struct packed {
    logic [ADDR_W-1:0] addr;    // {MR_BASE} + ses.offset
    logic [31:0]       length;  // payload byte length
    logic [15:0]       psn;     // pds.psn
    logic [15:0]       msg_id;  // ses.msg_id
  } wr_desc_t;

  /* verilator lint_on UNUSEDPARAM */
endpackage
`endif
