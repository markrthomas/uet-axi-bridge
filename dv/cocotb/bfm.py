"""Lightweight BFMs + UET packet builder for the uet_axi_bridge cocotb bench.

Hand-rolled (no cocotbext-axi), matching the workspace house style. Request
signals are driven on the falling edge so the DUT samples clean values on the
next rising edge; handshakes are observed on the rising edge.
"""

import collections
import random

import cocotb
from cocotb.triggers import RisingEdge, FallingEdge, ClockCycles

# ---- CSR offsets (mirror rtl/uet_pkg.sv / docs/register_map.md) -------------
CSR_CTRL       = 0x00
CSR_STATUS     = 0x04
CSR_MR_BASE_LO = 0x08
CSR_MR_BASE_HI = 0x0C
CSR_MR_LEN     = 0x10
CSR_MR_RKEY    = 0x14
CSR_BASE_PSN   = 0x18
CSR_RX_PKT_CNT = 0x1C
CSR_ID         = 0x20
CSR_EXP_PSN    = 0x24   # RO live next-expected PSN (cumulative ACK point)
CSR_COMMIT_CNT = 0x28   # RO packets fully written (each one ACKed)
CSR_NACK_CNT   = 0x2C   # RO [15:0] NACKs sent, [31:16] NACKs dropped

UET_ID_VALUE   = 0x55455401

# STATUS bits
STS_ACTIVE     = 1 << 0
STS_RKEY_ERR   = 1 << 1
STS_BOUNDS_ERR = 1 << 2
STS_TRUNC_ERR  = 1 << 3

# CTRL bits
CTRL_ENABLE     = 1 << 0
CTRL_SOFT_RESET = 1 << 1
CTRL_NACK_DIS   = 1 << 2

# TX frames: pds.ctl[7:4] type; NACK reason codes (pds.flags, byte 43)
PDS_TYPE_ACK  = 0x3
PDS_TYPE_NACK = 0x4
NACK_RKEY, NACK_BOUNDS, NACK_TRUNC, NACK_OOW = 1, 2, 3, 4

BEAT_BYTES = 64

# IPv4 total length of a UET RDMA-Write = this + ses.length
# (mirrors uet_pkg::IP_TOTLEN_OVERHEAD; IPv4 20 + UDP 8 + PDS 8 + SES 24)
IP_TOTLEN_OVERHEAD = 60


# ---- AXI4-Lite master -------------------------------------------------------
class AxiLiteMaster:
    def __init__(self, dut):
        self.dut = dut

    def init(self):
        d = self.dut
        d.s_axil_awaddr.value = 0
        d.s_axil_awvalid.value = 0
        d.s_axil_wdata.value = 0
        d.s_axil_wstrb.value = 0
        d.s_axil_wvalid.value = 0
        d.s_axil_bready.value = 0
        d.s_axil_araddr.value = 0
        d.s_axil_arvalid.value = 0
        d.s_axil_rready.value = 0

    async def write(self, addr, data, strb=0xF):
        d = self.dut
        await FallingEdge(d.clk)
        d.s_axil_awaddr.value = addr
        d.s_axil_awvalid.value = 1
        d.s_axil_wdata.value = data
        d.s_axil_wstrb.value = strb
        d.s_axil_wvalid.value = 1
        d.s_axil_bready.value = 1
        while True:
            await RisingEdge(d.clk)
            if d.s_axil_awready.value == 1 and d.s_axil_wready.value == 1:
                break
        await FallingEdge(d.clk)
        d.s_axil_awvalid.value = 0
        d.s_axil_wvalid.value = 0
        while d.s_axil_bvalid.value != 1:
            await RisingEdge(d.clk)
        resp = int(d.s_axil_bresp.value)
        await FallingEdge(d.clk)
        d.s_axil_bready.value = 0
        return resp

    async def read(self, addr):
        d = self.dut
        await FallingEdge(d.clk)
        d.s_axil_araddr.value = addr
        d.s_axil_arvalid.value = 1
        d.s_axil_rready.value = 1
        while True:
            await RisingEdge(d.clk)
            if d.s_axil_arready.value == 1:
                break
        await FallingEdge(d.clk)
        d.s_axil_arvalid.value = 0
        while d.s_axil_rvalid.value != 1:
            await RisingEdge(d.clk)
        data = int(d.s_axil_rdata.value)
        await FallingEdge(d.clk)
        d.s_axil_rready.value = 0
        return data


# ---- RX AXI4-Stream driver --------------------------------------------------
class AxisRxDriver:
    def __init__(self, dut):
        self.dut = dut

    def init(self):
        d = self.dut
        d.s_axis_rx_tdata.value = 0
        d.s_axis_rx_tkeep.value = 0
        d.s_axis_rx_tvalid.value = 0
        d.s_axis_rx_tlast.value = 0

    async def send(self, pkt: bytes, gap=0):
        """Drive a byte string as 512-bit beats with tkeep/tlast."""
        d = self.dut
        for data, keep, last in bytes_to_beats(pkt):
            await FallingEdge(d.clk)
            d.s_axis_rx_tdata.value = data
            d.s_axis_rx_tkeep.value = keep
            d.s_axis_rx_tvalid.value = 1
            d.s_axis_rx_tlast.value = 1 if last else 0
            while True:
                await RisingEdge(d.clk)
                if d.s_axis_rx_tready.value == 1:
                    break
            await FallingEdge(d.clk)
            d.s_axis_rx_tvalid.value = 0
            d.s_axis_rx_tlast.value = 0
            if gap:
                await ClockCycles(d.clk, gap)


# ---- AXI4-MM write slave + byte-addressable memory model --------------------
class AxiMemSlave:
    """Models the host memory on the DUT's AXI4-MM write master.

    Writes land in self.mem (address -> byte). INCR, 64 B beats: beat k of a
    burst writes wstrb-selected lane L to address (aligned_awaddr + 64*k + L),
    where aligned_awaddr = awaddr - (awaddr % 64). Records each burst and
    asserts it never crosses a 4 KB boundary. With backpressure=True the AW/W
    ready lines are randomly throttled."""

    def __init__(self, dut, backpressure=False, seed=1):
        self.dut = dut
        self.mem = {}
        self.bursts = []            # (awaddr, awlen)
        self.b_owed = 0             # bursts past WLAST whose B is not yet sent
        self.bp = backpressure
        self.rnd = random.Random(seed)

    def init(self):
        self.dut.m_axi_awready.value = 0
        self.dut.m_axi_wready.value = 0
        self.dut.m_axi_bvalid.value = 0
        self.dut.m_axi_bresp.value = 0

    def read(self, addr, n):
        return bytes(self.mem.get(addr + i, 0) for i in range(n))

    async def _ready_driver(self):
        d = self.dut
        while True:
            await FallingEdge(d.clk)
            if self.bp:
                d.m_axi_awready.value = 1 if self.rnd.random() > 0.3 else 0
                d.m_axi_wready.value = 1 if self.rnd.random() > 0.4 else 0
            else:
                d.m_axi_awready.value = 1
                d.m_axi_wready.value = 1

    async def run(self):
        """AW, W and B as independent channels: every accepted AW is queued
        (the DMA may have several bursts in flight), W beats are buffered until
        their AW is there (AXI4 lets write data come first) and fill the oldest
        queued burst, and each completed burst owes one B, returned in order."""
        d = self.dut
        cocotb.start_soon(self._ready_driver())
        cocotb.start_soon(self._b_driver())
        aw_q = collections.deque()
        w_q = collections.deque()           # (wdata, wstrb, wlast) not yet placed
        k = 0
        while True:
            await RisingEdge(d.clk)
            if d.m_axi_awvalid.value == 1 and d.m_axi_awready.value == 1:
                awaddr = int(d.m_axi_awaddr.value)
                awlen = int(d.m_axi_awlen.value)
                self.bursts.append((awaddr, awlen))
                aligned = awaddr - (awaddr % BEAT_BYTES)
                first_page = aligned & ~0xFFF
                last_page = (aligned + awlen * BEAT_BYTES) & ~0xFFF
                assert first_page == last_page, \
                    f"burst awaddr=0x{awaddr:X} awlen={awlen} crosses a 4 KB boundary"
                aw_q.append((aligned, awlen))
            if d.m_axi_wvalid.value == 1 and d.m_axi_wready.value == 1:
                w_q.append((int(d.m_axi_wdata.value), int(d.m_axi_wstrb.value),
                            int(d.m_axi_wlast.value)))
            while aw_q and w_q:
                aligned, awlen = aw_q[0]
                wdata, wstrb, wlast = w_q.popleft()
                for L in range(BEAT_BYTES):
                    if (wstrb >> L) & 1:
                        self.mem[aligned + BEAT_BYTES * k + L] = (wdata >> (8 * L)) & 0xFF
                assert (wlast == 1) == (k == awlen), \
                    f"wlast {wlast} on beat {k} of awlen {awlen}"
                if k == awlen:
                    aw_q.popleft()
                    self.b_owed += 1
                    k = 0
                else:
                    k += 1
            assert len(w_q) <= 64, "more than a burst of write data ahead of its AW"

    async def _b_driver(self):
        d = self.dut
        while True:
            await FallingEdge(d.clk)
            if d.m_axi_bvalid.value == 1:
                continue                      # handshake sampled on the rising edge
            if self.b_owed:
                d.m_axi_bvalid.value = 1
                d.m_axi_bresp.value = 0
                while True:
                    await RisingEdge(d.clk)
                    if d.m_axi_bready.value == 1:
                        break
                self.b_owed -= 1
                await FallingEdge(d.clk)
                d.m_axi_bvalid.value = 0


# ---- TX AXI4-Stream monitor (decodes ACK frames) ---------------------------
PDS_TYPE_ACK = 0x3
UET_UDP_PORT = 0x12B9   # 4793: IANA "uet" UDP port (UEC)


class AxisTxMonitor:
    """Collects TX frames: ACKs in .acks, NACKs in .nacks, both in .frames
    (arrival order). A NACK also carries the cumulative PSN and SACK."""
    def __init__(self, dut):
        self.dut = dut
        self.frames = []            # every decoded frame, in order
        self.acks = []              # ACK frames
        self.nacks = []             # NACK frames ("code", "psn")

    def init(self):
        self.dut.m_axis_tx_tready.value = 0

    @staticmethod
    def decode(fb):
        return {
            "raw": fb,
            "ctl": fb[42] >> 4,
            "code": fb[43],
            "cum": (fb[44] << 8) | fb[45],
            "psn": (fb[46] << 8) | fb[47],
            "dst_mac": fb[0:6],
            "src_mac": fb[6:12],
            "ip_src": fb[26:30],
            "ip_dst": fb[30:34],
            "udp_sport": (fb[34] << 8) | fb[35],
            "udp_dport": (fb[36] << 8) | fb[37],
            "sack": fb[48:64],
        }

    async def run(self, ready=True):
        d = self.dut
        d.m_axis_tx_tready.value = 1 if ready else 0
        while True:
            await RisingEdge(d.clk)
            if d.m_axis_tx_tvalid.value == 1 and d.m_axis_tx_tready.value == 1:
                data = int(d.m_axis_tx_tdata.value)
                fb = bytes((data >> (8 * k)) & 0xFF for k in range(BEAT_BYTES))
                f = self.decode(fb)
                self.frames.append(f)
                if f["ctl"] == PDS_TYPE_NACK:
                    self.nacks.append(f)
                else:
                    assert f["ctl"] == PDS_TYPE_ACK, f"TX frame of unknown PDS type {f['ctl']:#x}"
                    assert f["code"] == 0 and f["psn"] == 0, "ACK with NACK fields set"
                    self.acks.append(f)


def bytes_to_beats(pkt: bytes, beat_bytes=BEAT_BYTES):
    """Chunk a wire byte string into (tdata_int, tkeep_int, tlast) beats.

    Byte k of the packet maps to tdata[8*k +: 8] (byte 0 in the low lane)."""
    beats = []
    n = len(pkt)
    if n == 0:
        return beats
    for i in range(0, n, beat_bytes):
        chunk = pkt[i:i + beat_bytes]
        data = 0
        keep = 0
        for j, b in enumerate(chunk):
            data |= b << (8 * j)
            keep |= 1 << j
        last = (i + beat_bytes) >= n
        beats.append((data, keep, last))
    return beats


# ---- UET RUD RDMA-Write packet builder --------------------------------------
def build_uet_write(psn=0, msg_id=0, rkey=0, offset=0, length=None,
                    payload=None, *, ethertype=0x0800, ip_proto=0x11,
                    udp_dport=UET_UDP_PORT, pds_ctl=0x12, ses_opcode=0x01,
                    ses_flags=0x03, eth_dst=0, eth_src=0, ip_src=0, ip_dst=0,
                    udp_sport=0, ip_len=None):
    """Build a 74-byte prologue + payload, all big-endian (see register_map.md).

    `length` is the on-wire ses.length field. If None it tracks len(payload);
    if payload is None, `length` bytes of a simple ramp are generated. The two
    can be set independently to exercise bounds checking without large stimulus.
    eth/ip/udp src+dst let a test check the ACK address swap.
    `ip_len` is the IPv4 total-length field. If None it is what the headers
    claim, 60 + ses.length (IPv4 20 + UDP 8 + PDS 8 + SES 24); the bridge
    rejects a packet whose two lengths disagree.
    """
    if payload is None:
        gen_len = length if length is not None else 0
        payload = bytes((i & 0xFF) for i in range(gen_len))
    if length is None:
        length = len(payload)

    p = bytearray(74)
    # Ethernet
    p[0:6] = eth_dst.to_bytes(6, "big")
    p[6:12] = eth_src.to_bytes(6, "big")
    p[12:14] = ethertype.to_bytes(2, "big")
    # IPv4
    p[14] = 0x45
    if ip_len is None:
        ip_len = IP_TOTLEN_OVERHEAD + length
    p[16:18] = (ip_len & 0xFFFF).to_bytes(2, "big")   # total length
    p[22] = 64              # ttl
    p[23] = ip_proto
    p[26:30] = ip_src.to_bytes(4, "big")
    p[30:34] = ip_dst.to_bytes(4, "big")
    # UDP
    p[34:36] = udp_sport.to_bytes(2, "big")
    p[36:38] = udp_dport.to_bytes(2, "big")
    # PDS (RUD request)
    p[42] = pds_ctl
    p[43] = 0
    p[44:46] = (psn & 0xFFFF).to_bytes(2, "big")
    # SES (RDMA-Write)
    p[50] = ses_opcode
    p[51] = ses_flags
    p[52:54] = (msg_id & 0xFFFF).to_bytes(2, "big")
    p[54:58] = (rkey & 0xFFFFFFFF).to_bytes(4, "big")
    p[58:66] = (offset & ((1 << 64) - 1)).to_bytes(8, "big")
    p[66:70] = (length & 0xFFFFFFFF).to_bytes(4, "big")
    return bytes(p) + bytes(payload)
