"""Randomized stress bench for uet_axi_bridge (`make stress`).

Drives long, seeded streams of UET RUD RDMA-Write packets through the bridge and
checks the whole result against an independent Python reference model:

  * a byte-addressable *golden memory* image (every accepted write applied in
    arrival order — the DUT is single-outstanding, so arrival order == commit
    order) compared byte-exact against the AXI4-MM memory slave, and
  * a *PSN scoreboard model* mirroring rtl/uet_pds_tracker.sv, whose cumulative
    ACK after each committed write must equal the ACK frames seen on TX.

The stream mixes valid writes (random offset / length / payload, naturally
hitting unaligned lanes and 4 KB-boundary burst splits), wrong-R_Key packets and
out-of-bounds packets (both dropped, sticky error flags set, one NACK each with
its reason and PSN). PSNs for the valid
writes are a shuffled contiguous block so the scoreboard sees genuine
out-of-order reassembly with gaps that fill and release the cumulative ACK.

Deterministic per seed. `make stress` runs a fixed sweep; override the env-driven
case with `make stress SEED=<n> STRESS_N=<pkts>`.
"""

import os
import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge

from bfm import (AxiLiteMaster, AxisRxDriver, AxiMemSlave, AxisTxMonitor,
                 build_uet_write, CSR_CTRL, CSR_STATUS, CSR_RX_PKT_CNT,
                 CTRL_ENABLE, CTRL_SOFT_RESET, STS_RKEY_ERR, STS_BOUNDS_ERR,
                 STS_ACTIVE, CSR_NACK_CNT, NACK_RKEY, NACK_BOUNDS)
from test_uet_bridge import configure_mr, CLK_NS, MR_BASE, RKEY


# ---- PSN scoreboard reference model (mirrors rtl/uet_pds_tracker.sv) ---------
class PsnModel:
    """Sliding-window cumulative-ACK model. One commit() per committed write,
    returning the cumulative-ACK PSN the DUT must emit (== base_psn)."""

    WIN = 256

    def __init__(self, base):
        self.base = base & 0xFFFF
        self.bm = [0] * self.WIN           # bm[j] <-> PSN base+j received

    def commit(self, psn):
        idx = (psn - self.base) & 0xFFFF
        if idx < self.WIN:                 # out-of-window commits are ignored
            self.bm[idx] = 1
        adv = 0
        while adv < self.WIN and self.bm[adv]:
            adv += 1
        self.base = (self.base + adv) & 0xFFFF
        self.bm = self.bm[adv:] + [0] * adv
        return self.base


async def setup_stress(dut, backpressure, seed):
    cocotb.start_soon(Clock(dut.clk, CLK_NS, units="ns").start())
    axil = AxiLiteMaster(dut)
    rx = AxisRxDriver(dut)
    mem = AxiMemSlave(dut, backpressure=backpressure, seed=seed ^ 0x5A5A)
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


def plan_stream(rnd, n, mr_len, base_psn, max_len):
    """Build a list of op dicts for one run and the reference expectations.

    Returns (ops, golden, exp_cnt, exp_cums, exp_rkey, exp_bounds, exp_nacks)
    where `golden` is the expected {addr: byte} image, `exp_cums` the
    cumulative-ACK sequence and `exp_nacks` the (code, PSN) of each NACK, in
    order (one per rejected packet).
    """
    # PSNs for the accepted writes: a shuffled contiguous block (realistic RUD
    # reassembly) plus a few duplicates to exercise the "already set" path.
    n_writes = max(1, int(n * 0.7))
    psns = list(range((base_psn + 0) & 0xFFFF, base_psn + n_writes))
    rnd.shuffle(psns)
    if n_writes >= 4:                      # inject a couple of duplicate PSNs
        psns.insert(rnd.randrange(len(psns)), psns[rnd.randrange(len(psns))])
        psns.insert(rnd.randrange(len(psns)), psns[rnd.randrange(len(psns))])

    ops = []
    for psn in psns:
        ops.append(("write", psn))
    # sprinkle in dropped packets (do not commit, no ACK, set sticky flags)
    for _ in range(n - n_writes):
        ops.append((rnd.choice(["rkey", "bounds"]), None))
    rnd.shuffle(ops)

    golden = {}
    exp_cnt = 0
    exp_rkey = False
    exp_bounds = False
    exp_cums = []
    exp_nacks = []
    psn_model = PsnModel(base_psn)
    built = []

    for kind, psn in ops:
        if kind == "write":
            length = rnd.randint(1, max_len)
            offset = rnd.randint(0, mr_len - length)       # in-bounds
            payload = bytes(rnd.getrandbits(8) for _ in range(length))
            pkt = build_uet_write(psn=psn, rkey=RKEY, offset=offset,
                                  payload=payload)
            for i, b in enumerate(payload):                # apply to golden
                golden[MR_BASE + offset + i] = b
            exp_cnt += 1
            exp_cums.append(psn_model.commit(psn))
            built.append(pkt)
        elif kind == "rkey":
            length = rnd.randint(1, max_len)
            offset = rnd.randint(0, mr_len - length)
            bad = (RKEY ^ (rnd.getrandbits(32) | 1)) & 0xFFFFFFFF
            bpsn = rnd.getrandbits(16)
            pkt = build_uet_write(psn=bpsn, rkey=bad, offset=offset,
                                  payload=bytes(rnd.getrandbits(8)
                                                for _ in range(length)))
            exp_rkey = True
            exp_nacks.append((NACK_RKEY, bpsn))
            built.append(pkt)
        else:  # bounds: offset + length strictly past MR_LEN
            length = rnd.randint(1, max_len)
            offset = rnd.randint(mr_len - length + 1, mr_len + max_len)
            bpsn = rnd.getrandbits(16)
            pkt = build_uet_write(psn=bpsn, rkey=RKEY, offset=offset,
                                  length=length, payload=b"")
            exp_bounds = True
            exp_nacks.append((NACK_BOUNDS, bpsn))
            built.append(pkt)

    return built, golden, exp_cnt, exp_cums, exp_rkey, exp_bounds, exp_nacks


async def run_random(dut, seed, n, mr_len=0x6000, max_len=2048,
                     base_psn=0, backpressure=False):
    rnd = random.Random(seed)
    axil, rx, mem, tx = await setup_stress(dut, backpressure, seed)
    await configure_mr(axil, base=MR_BASE, length=mr_len, rkey=RKEY,
                       base_psn=base_psn)
    # Latch base_psn into the PSN tracker (it (re)loads base_psn_init only on a
    # soft-reset pulse, like test_ooo_delivery). Also clears the RX counter.
    await axil.write(CSR_CTRL, CTRL_ENABLE | CTRL_SOFT_RESET)
    await ClockCycles(dut.clk, 4)

    pkts, golden, exp_cnt, exp_cums, exp_rkey, exp_bounds, exp_nacks = plan_stream(
        rnd, n, mr_len, base_psn, max_len)

    dut._log.info("stress seed=0x%X: %d packets (%d accepted), mr_len=0x%X, "
                  "max_len=%d, bp=%s", seed, len(pkts), exp_cnt, mr_len,
                  max_len, backpressure)

    for pkt in pkts:
        await rx.send(pkt, gap=rnd.choice([0, 0, 0, 1, 2]))

    # wait for every accepted write to commit + ACK, then settle
    for _ in range(200 * exp_cnt + 5000):
        if len(tx.acks) >= exp_cnt and len(tx.nacks) >= len(exp_nacks):
            break
        await RisingEdge(dut.clk)
    await ClockCycles(dut.clk, 20)

    # --- 1. byte-exact memory image --------------------------------------------
    assert mem.mem == golden, (
        f"seed 0x{seed:X}: memory image mismatch "
        f"(dut {len(mem.mem)} bytes, golden {len(golden)} bytes); "
        f"first diff at "
        f"{next((f'0x{a:X}' for a in sorted(set(mem.mem)|set(golden)) if mem.mem.get(a)!=golden.get(a)), 'none')}")

    # --- 2. no AXI burst crossed a 4 KB boundary (checked live in the slave) ----
    assert mem.bursts, "no AXI write bursts observed"

    # --- 3. accept counter + sticky error flags --------------------------------
    cnt = await axil.read(CSR_RX_PKT_CNT)
    assert cnt == exp_cnt, f"seed 0x{seed:X}: RX_PKT_CNT {cnt} != {exp_cnt}"
    sts = await axil.read(CSR_STATUS)
    assert bool(sts & STS_RKEY_ERR) == exp_rkey, \
        f"seed 0x{seed:X}: RKEY_ERR={bool(sts & STS_RKEY_ERR)} exp {exp_rkey}"
    assert bool(sts & STS_BOUNDS_ERR) == exp_bounds, \
        f"seed 0x{seed:X}: BOUNDS_ERR={bool(sts & STS_BOUNDS_ERR)} exp {exp_bounds}"
    assert not (sts & STS_ACTIVE), f"seed 0x{seed:X}: still ACTIVE after drain"

    # --- 4. cumulative-ACK sequence matches the scoreboard model ---------------
    assert len(tx.acks) == exp_cnt, \
        f"seed 0x{seed:X}: {len(tx.acks)} ACKs != {exp_cnt} committed writes"
    cums = [a["cum"] for a in tx.acks]
    assert cums == exp_cums, \
        f"seed 0x{seed:X}: cum-ACK sequence mismatch\n  dut={cums}\n  exp={exp_cums}"

    # --- 5. one NACK per rejected packet, in order; none sent are dropped ----
    nacks = [(f["code"], f["psn"]) for f in tx.nacks]
    assert nacks == exp_nacks, \
        f"seed 0x{seed:X}: NACK sequence mismatch\n  dut={nacks}\n  exp={exp_nacks}"
    ncnt = await axil.read(CSR_NACK_CNT)
    assert ncnt == len(exp_nacks), f"seed 0x{seed:X}: NACK_CNT 0x{ncnt:08X} != {len(exp_nacks)} sent, 0 dropped"

    dut._log.info("stress seed=0x%X OK: %d writes placed, %d bursts, "
                  "cum-ACK -> %d, %d NACKs", seed, exp_cnt, len(mem.bursts),
                  cums[-1] if cums else base_psn, len(nacks))


# ----------------------------------------------------------------- fixed sweep
@cocotb.test()
async def test_stress_sweep_a(dut):
    """Baseline randomized sweep, no backpressure."""
    await run_random(dut, seed=0x1111, n=50, base_psn=0)


@cocotb.test()
async def test_stress_sweep_b(dut):
    """Smaller writes, non-zero base_psn (soft-reset path not needed: CSR load)."""
    await run_random(dut, seed=0x2222, n=60, max_len=512, base_psn=100)


@cocotb.test()
async def test_stress_sweep_c(dut):
    """Large writes under AXI/RX backpressure — stresses the 4 KB splitter."""
    await run_random(dut, seed=0x3333, n=35, max_len=3072, mr_len=0x8000,
                     backpressure=True)


@cocotb.test()
async def test_stress_env(dut):
    """Env-overridable case: `make stress SEED=<n> STRESS_N=<pkts>`."""
    seed = int(os.environ.get("SEED", "0xC0FFEE"), 0)
    n = int(os.environ.get("STRESS_N", "48"))
    await run_random(dut, seed=seed, n=n, base_psn=seed & 0x3F)
