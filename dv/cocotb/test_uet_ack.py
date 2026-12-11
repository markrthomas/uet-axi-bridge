"""cocotb ACK-path tests for uet_axi_bridge.

Phase 2/3 of the verification plan: the PSN scoreboard advances the cumulative
ACK correctly for in-order and out-of-order delivery, and the TX framer emits a
well-formed ACK frame with the peer's addressing swapped.
"""

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge

from bfm import (AxiLiteMaster, AxisRxDriver, AxiMemSlave, AxisTxMonitor,
                 build_uet_write, PDS_TYPE_ACK, UET_UDP_PORT,
                 CSR_CTRL, CTRL_ENABLE, CTRL_SOFT_RESET, CSR_EXP_PSN,
                 CSR_COMMIT_CNT, CSR_RX_PKT_CNT)
from test_uet_bridge import configure_mr, wait_mem, ramp, MR_BASE, RKEY, CLK_NS


async def setup_ack(dut):
    cocotb.start_soon(Clock(dut.clk, CLK_NS, units="ns").start())
    axil = AxiLiteMaster(dut)
    rx = AxisRxDriver(dut)
    mem = AxiMemSlave(dut)
    tx = AxisTxMonitor(dut)
    for b in (axil, rx, mem, tx):
        b.init()
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    await RisingEdge(dut.clk)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 2)
    cocotb.start_soon(mem.run())
    cocotb.start_soon(tx.run())
    return axil, rx, mem, tx


async def wait_acks(dut, tx, n, timeout=8000):
    for _ in range(timeout):
        if len(tx.acks) >= n:
            return
        await RisingEdge(dut.clk)
    raise AssertionError(f"got {len(tx.acks)} ACKs after {timeout} cycles, expected {n}")


@cocotb.test()
async def test_ack_inorder(dut):
    """In-order PSNs advance the cumulative ACK by one each; ACK fields swapped."""
    axil, rx, mem, tx = await setup_ack(dut)
    await configure_mr(axil, base_psn=0)

    EDST, ESRC = 0x001122334455, 0x66778899AABB
    ISRC, IDST, SPORT = 0x0A000001, 0x0A000002, 0x1234

    for psn in (0, 1, 2):
        p = ramp(64, psn)
        await rx.send(build_uet_write(
            psn=psn, rkey=RKEY, offset=psn * 0x100, payload=p,
            eth_dst=EDST, eth_src=ESRC, ip_src=ISRC, ip_dst=IDST, udp_sport=SPORT))
        await wait_mem(dut, mem, MR_BASE + psn * 0x100, p)

    await wait_acks(dut, tx, 3)
    cums = [a["cum"] for a in tx.acks[:3]]
    assert cums == [1, 2, 3], f"cumulative ACK sequence {cums} != [1,2,3]"

    a = tx.acks[0]
    assert a["ctl"] == PDS_TYPE_ACK, f"ACK ctl type {a['ctl']:#x}"
    assert a["dst_mac"] == ESRC.to_bytes(6, "big"), "ACK dst MAC != incoming src"
    assert a["src_mac"] == EDST.to_bytes(6, "big"), "ACK src MAC != incoming dst"
    assert a["ip_src"] == IDST.to_bytes(4, "big"), "ACK src IP not swapped"
    assert a["ip_dst"] == ISRC.to_bytes(4, "big"), "ACK dst IP not swapped"
    assert a["udp_dport"] == SPORT, "ACK dst port != incoming src port"
    assert a["udp_sport"] == UET_UDP_PORT, "ACK src port != UET port"
    dut._log.info("in-order ACK test OK")


@cocotb.test()
async def test_ooo_delivery(dut):
    """4 KB message as four 1 KB packets arriving PSN 3->1->4->2 (base_psn=1).

    Zero-copy placement at the right offsets; base_psn advances cleanly only
    after PSN 2 fills the gap. Cumulative ACK sequence: 1, 2, 2, 5."""
    axil, rx, mem, tx = await setup_ack(dut)
    await configure_mr(axil, base_psn=1)
    await axil.write(CSR_CTRL, CTRL_ENABLE | CTRL_SOFT_RESET)   # latch base_psn=1
    await ClockCycles(dut.clk, 4)

    blocks = {}
    for psn in (3, 1, 4, 2):
        off = (psn - 1) * 1024
        p = ramp(1024, psn)
        blocks[psn] = (off, p)
        await rx.send(build_uet_write(psn=psn, rkey=RKEY, offset=off, payload=p))
        await wait_mem(dut, mem, MR_BASE + off, p)

    await wait_acks(dut, tx, 4)
    cums = [a["cum"] for a in tx.acks[:4]]
    assert cums == [1, 2, 2, 5], f"cumulative ACK sequence {cums} != [1,2,2,5]"

    for psn, (off, p) in blocks.items():
        assert mem.read(MR_BASE + off, 1024) == p, f"PSN {psn} misplaced at off 0x{off:X}"
    dut._log.info("out-of-order delivery test OK (cums=%s)", cums)


@cocotb.test()
async def test_csr_live_status(dut):
    """EXP_PSN tracks the scoreboard's next-expected PSN and COMMIT_CNT counts
    packets fully written (one ACK each); a rejected packet changes neither,
    and SOFT_RESET clears the count and reloads EXP_PSN from BASE_PSN."""
    axil, rx, mem, tx = await setup_ack(dut)
    await configure_mr(axil, base_psn=1)
    await axil.write(CSR_CTRL, CTRL_ENABLE | CTRL_SOFT_RESET)   # latch base_psn=1
    await ClockCycles(dut.clk, 4)
    assert await axil.read(CSR_EXP_PSN) == 1
    assert await axil.read(CSR_COMMIT_CNT) == 0

    # PSN 3 (gap), 1, then 2 fills it: EXP_PSN 1 -> 2 -> 4
    for n, (psn, exp) in enumerate(((3, 1), (1, 2), (2, 4)), start=1):
        p = ramp(96, psn)
        await rx.send(build_uet_write(psn=psn, rkey=RKEY, offset=psn * 0x100, payload=p))
        await wait_acks(dut, tx, n)
        assert await axil.read(CSR_EXP_PSN) == exp, f"EXP_PSN after PSN {psn}"
        assert await axil.read(CSR_COMMIT_CNT) == n, f"COMMIT_CNT after PSN {psn}"

    # rejected (bad R_Key): counted by neither register
    await rx.send(build_uet_write(psn=4, rkey=RKEY ^ 1, offset=0, payload=ramp(32)))
    await ClockCycles(dut.clk, 40)
    assert await axil.read(CSR_COMMIT_CNT) == 3
    assert await axil.read(CSR_EXP_PSN) == 4
    assert await axil.read(CSR_RX_PKT_CNT) == 3

    await axil.write(CSR_CTRL, CTRL_ENABLE | CTRL_SOFT_RESET)
    await ClockCycles(dut.clk, 4)
    assert await axil.read(CSR_COMMIT_CNT) == 0, "SOFT_RESET did not clear COMMIT_CNT"
    assert await axil.read(CSR_EXP_PSN) == 1, "SOFT_RESET did not reload EXP_PSN"
    dut._log.info("CSR live-status test OK")
