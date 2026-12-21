"""cocotb directed bench for uet_axi_bridge.

Phase 1 — CSR smoke, RX parser validation (accept / R_Key / bounds), soft reset.
Phase 2 — payload DMA placement: in-order writes of several sizes, unaligned
offsets, a 4 KB-boundary split, and AXI backpressure.

The TX ACK / PSN-scoreboard tests live in test_uet_ack.py.
"""

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge

from bfm import (AxiLiteMaster, AxisRxDriver, AxiMemSlave, build_uet_write,
                 CSR_CTRL, CSR_STATUS, CSR_MR_BASE_LO, CSR_MR_BASE_HI,
                 CSR_MR_LEN, CSR_MR_RKEY, CSR_BASE_PSN, CSR_RX_PKT_CNT, CSR_ID, CSR_COMMIT_CNT,
                 UET_ID_VALUE, STS_RKEY_ERR, STS_BOUNDS_ERR,
                 CTRL_ENABLE, CTRL_SOFT_RESET)

CLK_NS = 10
MR_BASE = 0x1_0000_0000
RKEY = 0xCAFED00D


def ramp(n, seed=3):
    return bytes(((i * 7 + seed) & 0xFF) for i in range(n))


async def setup(dut, backpressure=False):
    """Start clock + mem slave, build BFMs, apply reset. Returns (axil, rx, mem)."""
    cocotb.start_soon(Clock(dut.clk, CLK_NS, units="ns").start())
    axil = AxiLiteMaster(dut)
    rx = AxisRxDriver(dut)
    mem = AxiMemSlave(dut, backpressure=backpressure)
    axil.init()
    rx.init()
    mem.init()
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    await RisingEdge(dut.clk)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 2)
    cocotb.start_soon(mem.run())
    return axil, rx, mem


async def configure_mr(axil, base=MR_BASE, length=0x20000, rkey=RKEY,
                       base_psn=0, enable=True):
    await axil.write(CSR_MR_BASE_LO, base & 0xFFFFFFFF)
    await axil.write(CSR_MR_BASE_HI, (base >> 32) & 0xFFFFFFFF)
    await axil.write(CSR_MR_LEN, length)
    await axil.write(CSR_MR_RKEY, rkey)
    await axil.write(CSR_BASE_PSN, base_psn)
    if enable:
        await axil.write(CSR_CTRL, CTRL_ENABLE)


async def wait_mem(dut, mem, addr, expected, timeout=5000):
    for _ in range(timeout):
        if mem.read(addr, len(expected)) == expected:
            return
        await RisingEdge(dut.clk)
    got = mem.read(addr, len(expected))
    raise AssertionError(
        f"memory at 0x{addr:X} mismatch after {timeout} cycles\n"
        f"  expected {expected[:16].hex()}...\n  got      {got[:16].hex()}...")


# ======================================================================= Phase 1
@cocotb.test()
async def test_csr_smoke(dut):
    """Write/read every RW register; check reset defaults and the ID."""
    axil, _, _ = await setup(dut)

    assert await axil.read(CSR_ID) == UET_ID_VALUE, "ID register mismatch"
    assert await axil.read(CSR_STATUS) == 0, "STATUS not clear out of reset"
    assert await axil.read(CSR_RX_PKT_CNT) == 0, "RX_PKT_CNT not zero out of reset"

    checks = {
        CSR_MR_BASE_LO: 0x1234_5678,
        CSR_MR_BASE_HI: 0x9ABC_DEF0,
        CSR_MR_LEN:     0x0002_0000,
        CSR_MR_RKEY:    0xDEAD_BEEF,
        CSR_BASE_PSN:   0x0000_0042,
    }
    for addr, val in checks.items():
        await axil.write(addr, val)
    for addr, val in checks.items():
        got = await axil.read(addr)
        assert got == val, f"CSR 0x{addr:02X}: wrote 0x{val:08X}, read 0x{got:08X}"

    await axil.write(CSR_MR_RKEY, 0xFFFFFFFF, strb=0x1)
    got = await axil.read(CSR_MR_RKEY)
    assert got == 0xDEAD_BEFF, f"wstrb byte write wrong: 0x{got:08X}"

    await axil.write(CSR_CTRL, CTRL_ENABLE)
    assert (await axil.read(CSR_CTRL)) & CTRL_ENABLE, "ENABLE did not stick"
    dut._log.info("CSR smoke test OK")


@cocotb.test()
async def test_rx_accept(dut):
    """Two well-formed RUD RDMA-Write packets are accepted, counted and placed."""
    axil, rx, mem = await setup(dut)
    await configure_mr(axil)

    p0 = ramp(64, 1)
    await rx.send(build_uet_write(psn=1, msg_id=7, rkey=RKEY, offset=0x100, payload=p0))
    await wait_mem(dut, mem, MR_BASE + 0x100, p0)
    assert await axil.read(CSR_RX_PKT_CNT) == 1, "accepted packet not counted"
    assert await axil.read(CSR_STATUS) == 0, "unexpected error flag on good packet"

    p1 = ramp(128, 2)
    await rx.send(build_uet_write(psn=2, msg_id=8, rkey=RKEY, offset=0x200, payload=p1))
    await wait_mem(dut, mem, MR_BASE + 0x200, p1)
    assert await axil.read(CSR_RX_PKT_CNT) == 2, "second packet not counted"
    dut._log.info("RX accept test OK")


@cocotb.test()
async def test_rx_rkey_error(dut):
    """A packet with the wrong R_Key is dropped and sets the sticky flag."""
    axil, rx, _ = await setup(dut)
    await configure_mr(axil)

    await rx.send(build_uet_write(psn=1, rkey=0xBADBAD00, offset=0, payload=ramp(64)))
    await ClockCycles(dut.clk, 10)

    assert await axil.read(CSR_RX_PKT_CNT) == 0, "bad-rkey packet was counted"
    sts = await axil.read(CSR_STATUS)
    assert sts & STS_RKEY_ERR, f"RKEY_ERR not set (STATUS=0x{sts:08X})"
    assert not (sts & STS_BOUNDS_ERR), "spurious BOUNDS_ERR"

    await axil.write(CSR_STATUS, STS_RKEY_ERR)
    assert not (await axil.read(CSR_STATUS)) & STS_RKEY_ERR, "RKEY_ERR did not clear"
    dut._log.info("RX rkey-error test OK")


@cocotb.test()
async def test_rx_bounds_error(dut):
    """offset + length beyond MR_LEN is dropped and sets BOUNDS_ERR."""
    axil, rx, mem = await setup(dut)
    await configure_mr(axil, length=0x1000)        # 4 KiB region

    # offset 0xF00 + length 0x200 = 0x1100 > 0x1000 : dropped (no DMA)
    await rx.send(build_uet_write(psn=1, rkey=RKEY, offset=0xF00, length=0x200,
                                  payload=b""))
    await ClockCycles(dut.clk, 10)
    assert await axil.read(CSR_RX_PKT_CNT) == 0, "out-of-bounds packet counted"
    sts = await axil.read(CSR_STATUS)
    assert sts & STS_BOUNDS_ERR, f"BOUNDS_ERR not set (STATUS=0x{sts:08X})"
    assert not (sts & STS_RKEY_ERR), "spurious RKEY_ERR"

    # exactly fitting: offset 0xE00 + length 0x200 = 0x1000 == MR_LEN -> OK
    await axil.write(CSR_STATUS, STS_BOUNDS_ERR)
    p = ramp(0x200, 5)
    await rx.send(build_uet_write(psn=2, rkey=RKEY, offset=0xE00, payload=p))
    await wait_mem(dut, mem, MR_BASE + 0xE00, p)
    assert await axil.read(CSR_RX_PKT_CNT) == 1, "exactly-fitting packet rejected"
    assert await axil.read(CSR_STATUS) == 0, "error flag on exactly-fitting packet"
    dut._log.info("RX bounds-error test OK")


@cocotb.test()
async def test_rx_bounds_wrap(dut):
    """offset + length that wraps 2^64 is out of bounds, not a small end.

    offset = 2^64 - 0x100, length 0x200: a 64-bit sum wraps to 0x100 <= MR_LEN
    and would write 0x200 bytes at MR_BASE - 0x100, outside the region."""
    axil, rx, mem = await setup(dut)
    await configure_mr(axil, length=0x1000)
    await rx.send(build_uet_write(psn=1, rkey=RKEY, offset=(1 << 64) - 0x100,
                                  payload=ramp(0x200, 4)))
    await ClockCycles(dut.clk, 40)
    assert not mem.bursts, f"wrapping offset reached memory: {mem.bursts[:4]}"
    assert await axil.read(CSR_RX_PKT_CNT) == 0, "wrapping-offset packet counted"
    sts = await axil.read(CSR_STATUS)
    assert sts & STS_BOUNDS_ERR, f"BOUNDS_ERR not set (STATUS=0x{sts:08X})"
    assert not (sts & STS_RKEY_ERR), "spurious RKEY_ERR"
    dut._log.info("RX bounds-wrap test OK")


@cocotb.test()
async def test_rx_iplen_mismatch(dut):
    """A packet whose IPv4 total length disagrees with 60 + ses.length is
    dropped (no write, no count, no error flag), and the bridge still accepts
    the next good packet.

    Here ses.length claims 0x81 bytes but the frame (and its IPv4 length) carry
    only 54: accepted, the DMA would wait forever for the missing payload."""
    axil, rx, mem = await setup(dut)
    await configure_mr(axil)
    await rx.send(build_uet_write(psn=1, rkey=RKEY, offset=0, length=0x81,
                                  payload=ramp(54, 2), ip_len=60 + 54))
    await ClockCycles(dut.clk, 40)
    assert not mem.bursts, f"length-mismatch packet reached memory: {mem.bursts[:4]}"
    assert await axil.read(CSR_RX_PKT_CNT) == 0, "length-mismatch packet counted"
    assert await axil.read(CSR_STATUS) & (STS_RKEY_ERR | STS_BOUNDS_ERR) == 0, \
        "length mismatch is a format drop, not an R_Key / bounds error"

    p = ramp(100, 8)
    await rx.send(build_uet_write(psn=2, rkey=RKEY, offset=0x40, payload=p))
    await wait_mem(dut, mem, MR_BASE + 0x40, p)
    assert await axil.read(CSR_RX_PKT_CNT) == 1, "bridge stuck after the bad packet"
    dut._log.info("RX IPv4-length mismatch test OK")


@cocotb.test()
async def test_soft_reset(dut):
    """SOFT_RESET clears the packet counter and sticky errors."""
    axil, rx, mem = await setup(dut)
    await configure_mr(axil)

    p = ramp(64, 9)
    await rx.send(build_uet_write(psn=1, rkey=RKEY, offset=0, payload=p))
    await wait_mem(dut, mem, MR_BASE, p)
    await rx.send(build_uet_write(psn=2, rkey=0, offset=0, payload=ramp(64)))  # rkey err
    await ClockCycles(dut.clk, 10)
    assert await axil.read(CSR_RX_PKT_CNT) == 1
    assert (await axil.read(CSR_STATUS)) & STS_RKEY_ERR

    await axil.write(CSR_CTRL, CTRL_ENABLE | CTRL_SOFT_RESET)
    await ClockCycles(dut.clk, 4)
    assert await axil.read(CSR_RX_PKT_CNT) == 0, "SOFT_RESET did not clear counter"
    assert not (await axil.read(CSR_STATUS)) & STS_RKEY_ERR, "SOFT_RESET did not clear error"
    dut._log.info("soft-reset test OK")


# ======================================================================= Phase 2
@cocotb.test()
async def test_write_sizes(dut):
    """In-order RDMA-Write placement for several payload sizes."""
    axil, rx, mem = await setup(dut)
    await configure_mr(axil)

    cases = [(64, 0x000), (256, 0x400), (1000, 0x1000), (1, 0x2000), (63, 0x2100)]
    for n, off in cases:
        p = ramp(n, seed=off & 0xFF)
        await rx.send(build_uet_write(psn=off, rkey=RKEY, offset=off, payload=p))
        await wait_mem(dut, mem, MR_BASE + off, p)
    dut._log.info("write-size placement test OK")


@cocotb.test()
async def test_write_unaligned(dut):
    """Unaligned byte offset places payload at the exact address (wstrb lanes)."""
    axil, rx, mem = await setup(dut)
    await configure_mr(axil)

    for off, n in [(0x123, 200), (0x3F, 100), (0x1001, 130)]:
        p = ramp(n, seed=(off + 1) & 0xFF)
        await rx.send(build_uet_write(psn=off & 0xFFFF, rkey=RKEY, offset=off, payload=p))
        await wait_mem(dut, mem, MR_BASE + off, p)
        # neighbours must be untouched
        assert mem.read(MR_BASE + off - 1, 1) == b"\x00", "wrote below start"
        assert mem.read(MR_BASE + off + n, 1) == b"\x00", "wrote past end"
    dut._log.info("unaligned placement test OK")


@cocotb.test()
async def test_write_4k_split(dut):
    """A write crossing a 4 KB boundary is split into >=2 bursts, placed exactly."""
    axil, rx, mem = await setup(dut)
    await configure_mr(axil)

    off = 0xFC0                       # MR_BASE is 4 KB-aligned -> addr low = 0xFC0
    n = 0x200                         # 0xFC0 .. 0x11BF spans 0x1000
    p = ramp(n, 0x5A)
    await rx.send(build_uet_write(psn=3, rkey=RKEY, offset=off, payload=p))
    await wait_mem(dut, mem, MR_BASE + off, p)
    assert len(mem.bursts) >= 2, f"expected a 4 KB split, saw bursts={mem.bursts}"
    # the data landing is not the commit: that follows the last burst's B
    for _ in range(200):
        if await axil.read(CSR_COMMIT_CNT) == 1:
            break
    else:
        raise AssertionError("4 KB-split packet written but never committed")
    dut._log.info("4 KB-split placement test OK (bursts=%d)", len(mem.bursts))


@cocotb.test()
async def test_write_backpressure(dut):
    """Placement is correct under AXI AW/W backpressure (and RX back-pressure)."""
    axil, rx, mem = await setup(dut, backpressure=True)
    await configure_mr(axil)

    for i, (n, off) in enumerate([(256, 0x000), (300, 0x400), (64, 0x800)]):
        p = ramp(n, seed=i)
        await rx.send(build_uet_write(psn=i, rkey=RKEY, offset=off, payload=p))
        await wait_mem(dut, mem, MR_BASE + off, p)
    dut._log.info("backpressure placement test OK")
