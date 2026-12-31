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
                 CSR_COMMIT_CNT, CSR_RX_PKT_CNT, CSR_STATUS, STS_ACTIVE,
                 STS_TRUNC_ERR, STS_RKEY_ERR, STS_BOUNDS_ERR, PDS_TYPE_NACK,
                 CSR_NACK_CNT, CTRL_NACK_DIS, NACK_RKEY, NACK_BOUNDS, NACK_TRUNC,
                 NACK_OOW, CSR_MR_LEN)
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


async def wait_nacks(dut, tx, n, timeout=8000):
    for _ in range(timeout):
        if len(tx.nacks) >= n:
            return
        await RisingEdge(dut.clk)
    raise AssertionError(f"got {len(tx.nacks)} NACKs after {timeout} cycles, expected {n}")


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


@cocotb.test()
async def test_rx_truncated_frame(dut):
    """A frame the MAC cuts short of its own (consistent) headers is aborted:
    the bytes it did carry may be written, but there is no commit and no ACK;
    a NACK (TRUNC, the frame's PSN) goes out instead, TRUNC_ERR is set, and the
    bridge is idle again for the next packet.

    Three cuts (ses.length, frame bytes sent): mid-payload in a later beat,
    inside the final beat, inside beat 1; each with and without AXI
    back-pressure. Before the abort path the DMA waited forever for the
    missing payload and every later packet was blocked."""
    axil, rx, mem, tx = await setup_ack(dut)
    await configure_mr(axil, base_psn=0)
    cuts = ((300, 74 + 150), (100, 74 + 90), (40, 74 + 20))
    psn, acks, nacks = 0, 0, 0
    for bp in (False, True):
        mem.bp = bp
        for length, sent in cuts:
            pkt = build_uet_write(psn=psn, rkey=RKEY, offset=0x1000, payload=ramp(length, 1))
            assert len(pkt) == 74 + length
            await rx.send(pkt[:sent])
            for _ in range(400):                        # back to idle, not stuck
                await RisingEdge(dut.clk)
                if not dut.u_rx_parser.busy.value and not dut.u_dma.busy.value:
                    break
            else:
                raise AssertionError(f"bridge stuck after truncated frame (len {length}, sent {sent})")
            await ClockCycles(dut.clk, 20)
            assert len(tx.acks) == acks, f"truncated frame (len {length}, sent {sent}) was ACKed"
            nacks += 1
            await wait_nacks(dut, tx, nacks)
            n = tx.nacks[-1]
            assert (n["code"], n["psn"], n["cum"]) == (NACK_TRUNC, psn, psn), \
                f"truncation NACK: code {n['code']} psn {n['psn']} cum {n['cum']} (PSN {psn})"
            assert await axil.read(CSR_COMMIT_CNT) == acks
            sts = await axil.read(CSR_STATUS)
            assert sts & STS_TRUNC_ERR, f"TRUNC_ERR not set (STATUS=0x{sts:08X})"
            assert not sts & STS_ACTIVE, "still ACTIVE after the abort"
            await axil.write(CSR_STATUS, STS_TRUNC_ERR)
            assert not (await axil.read(CSR_STATUS)) & STS_TRUNC_ERR, "TRUNC_ERR did not clear"

            # the sender retransmits the same PSN whole: written and ACKed
            p = ramp(length, 2)
            await rx.send(build_uet_write(psn=psn, rkey=RKEY, offset=0x1000, payload=p))
            await wait_mem(dut, mem, MR_BASE + 0x1000, p)
            acks += 1
            await wait_acks(dut, tx, acks)
            assert tx.acks[-1]["cum"] == psn + 1, "retransmission not ACKed in order"
            assert await axil.read(CSR_COMMIT_CNT) == acks
            psn += 1
    assert not (await axil.read(CSR_STATUS)) & STS_TRUNC_ERR
    assert len(tx.nacks) == nacks and await axil.read(CSR_NACK_CNT) == nacks
    dut._log.info("truncated-frame abort test OK (%d cuts)", 2 * len(cuts))


@cocotb.test()
async def test_nack(dut):
    """NACKs: a rejected packet (R_Key, bounds) gets one at once, addressed to
    that packet's own sender, with its PSN; a PSN ahead of the 256-entry
    window gets one (OOW) and is not recorded; a duplicate behind the window is
    only re-ACKed; a format drop (not UET) gets none; CTRL.NACK_DIS stops them.
    With TX held, one NACK waits in the slot and the next is dropped and
    counted (NACK_CNT[31:16]); a waiting NACK goes out before the waiting ACK.
    Every NACK carries the live cumulative PSN."""
    axil, rx, mem, tx = await setup_ack(dut)
    await configure_mr(axil, length=0x10000, base_psn=10)
    await axil.write(CSR_CTRL, CTRL_ENABLE | CTRL_SOFT_RESET)   # latch base_psn = 10
    peer = dict(eth_src=0x0A0B0C0D0E0F, eth_dst=0x020000000001, ip_src=0x0A000001,
                ip_dst=0x0A000002, udp_sport=0x4000)
    other = dict(eth_src=0x0A0B0C0D0EAA, eth_dst=0x020000000001, ip_src=0x0A000099,
                 ip_dst=0x0A000002, udp_sport=0x4321)

    # an accepted packet first, so the stored (ACK) addressing is `peer`
    await rx.send(build_uet_write(psn=10, rkey=RKEY, offset=0, payload=ramp(64), **peer))
    await wait_acks(dut, tx, 1)

    # R_Key mismatch from `other`: NACK to `other`, PSN 77, live cum 11
    await rx.send(build_uet_write(psn=77, rkey=0xBAD, offset=0, payload=ramp(64), **other))
    await wait_nacks(dut, tx, 1)
    n = tx.nacks[0]
    assert (n["code"], n["psn"], n["cum"]) == (NACK_RKEY, 77, 11), n
    assert n["dst_mac"] == (0x0A0B0C0D0EAA).to_bytes(6, "big"), "NACK not to the rejected packet's sender"
    assert n["ip_dst"] == (0x0A000099).to_bytes(4, "big") and n["udp_dport"] == 0x4321
    assert n["ip_src"] == (0x0A000002).to_bytes(4, "big") and n["udp_sport"] == UET_UDP_PORT

    # bounds error (from `peer`)
    await rx.send(build_uet_write(psn=11, rkey=RKEY, offset=0xFFC0, payload=ramp(128), **peer))
    await wait_nacks(dut, tx, 2)
    n = tx.nacks[1]
    assert (n["code"], n["psn"], n["cum"]) == (NACK_BOUNDS, 11, 11), n
    assert n["dst_mac"] == (0x0A0B0C0D0E0F).to_bytes(6, "big")
    assert await axil.read(CSR_STATUS) & (STS_RKEY_ERR | STS_BOUNDS_ERR) == STS_RKEY_ERR | STS_BOUNDS_ERR

    # ahead of the window: base 11, PSN 11 + 256 -> NACK OOW, not recorded
    acks = len(tx.acks)
    await rx.send(build_uet_write(psn=11 + 256, rkey=RKEY, offset=0x100, payload=ramp(64), **peer))
    await wait_nacks(dut, tx, 3)
    n = tx.nacks[2]
    assert (n["code"], n["psn"], n["cum"]) == (NACK_OOW, 267, 11), n
    assert n["dst_mac"] == (0x0A0B0C0D0E0F).to_bytes(6, "big"), "OOW NACK uses the stored addressing"
    await wait_acks(dut, tx, acks + 1)                  # the commit is still re-ACKed
    assert tx.acks[-1]["cum"] == 11 and tx.acks[-1]["sack"] == bytes(16), "OOW PSN recorded"
    # the last in-window PSN (base + 255) is recorded, no NACK
    await rx.send(build_uet_write(psn=11 + 255, rkey=RKEY, offset=0x100, payload=ramp(64), **peer))
    await wait_acks(dut, tx, acks + 2)
    assert tx.acks[-1]["cum"] == 11 and len(tx.nacks) == 3

    # duplicate behind the window (PSN 10, already ACKed): re-ACK only
    await rx.send(build_uet_write(psn=10, rkey=RKEY, offset=0, payload=ramp(64), **peer))
    await wait_acks(dut, tx, acks + 3)
    assert tx.acks[-1]["cum"] == 11 and len(tx.nacks) == 3, "duplicate NACKed"

    # format drop (wrong UDP port): no NACK, no ACK
    await rx.send(build_uet_write(psn=12, rkey=RKEY, offset=0, payload=ramp(64),
                                  udp_dport=0x1234, **peer))
    await ClockCycles(dut.clk, 40)
    assert len(tx.nacks) == 3 and len(tx.acks) == acks + 3, "format drop answered"

    # NACK_DIS: an R_Key error sends nothing and counts nothing
    await axil.write(CSR_CTRL, CTRL_ENABLE | CTRL_NACK_DIS)
    assert await axil.read(CSR_CTRL) == CTRL_ENABLE | CTRL_NACK_DIS
    await rx.send(build_uet_write(psn=13, rkey=0xBAD, offset=0, payload=ramp(64), **peer))
    await ClockCycles(dut.clk, 40)
    assert len(tx.nacks) == 3 and await axil.read(CSR_NACK_CNT) == 3
    await axil.write(CSR_CTRL, CTRL_ENABLE)

    # TX held. An ACK goes on the bus first (TVALID held: AXI-Stream can't
    # take it back); behind it a NACK takes the slot, a second NACK is dropped
    # and counted, and a newer ACK waits. On release: the held ACK, then the
    # NACK (it beats the waiting ACK), then that ACK.
    dut.m_axis_tx_tready.value = 0
    await ClockCycles(dut.clk, 2)
    nframes = len(tx.frames)
    await rx.send(build_uet_write(psn=11, rkey=RKEY, offset=0, payload=ramp(64), **peer))
    await ClockCycles(dut.clk, 30)                      # its ACK (cum 12) is on the bus
    await rx.send(build_uet_write(psn=21, rkey=0xBAD, offset=0, payload=ramp(64), **peer))
    await rx.send(build_uet_write(psn=12, rkey=RKEY, offset=0, payload=ramp(64), **peer))
    await rx.send(build_uet_write(psn=22, rkey=0xBAD, offset=0, payload=ramp(64), **peer))
    await ClockCycles(dut.clk, 30)                      # psn 12 committed: ACK (cum 13) waits
    assert len(tx.frames) == nframes
    assert await axil.read(CSR_NACK_CNT) == (1 << 16) | 3, "second NACK not dropped / counted"
    dut.m_axis_tx_tready.value = 1
    await wait_acks(dut, tx, acks + 5)
    await ClockCycles(dut.clk, 10)
    new = [(f["ctl"], f["cum"], f["psn"]) for f in tx.frames[nframes:]]
    assert new == [(PDS_TYPE_ACK, 12, 0), (PDS_TYPE_NACK, 13, 21), (PDS_TYPE_ACK, 13, 0)], new
    assert await axil.read(CSR_NACK_CNT) == (1 << 16) | 4
    dut._log.info("NACK test OK (%d NACKs, 1 dropped)", len(tx.nacks))
