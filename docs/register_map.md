# uet-axi-bridge — CSR register map & packet header layout

> **Disclaimer — not for use in real hardware as is.** This is a design-verification
> / research project. The RTL, testbench and models are *modeled on* the Ultra
> Ethernet Transport (UET) specification and Arm AMBA AXI, but this repo is **not**
> a compliant or complete UET implementation. See the UET header note at the end
> for exactly which fields are modeled and which are simplified in v1.

The control plane is a 32-bit **AXI4-Lite** slave. Register offsets are byte
addresses within the 4 KiB CSR window (`s_axil_awaddr`/`s_axil_araddr` are 12
bits). All registers are 32 bits, little-endian, naturally aligned. Reads of
unmapped offsets return `0` with `OKAY`; writes to unmapped or read-only offsets
are accepted (`OKAY`) and have no effect.

## Register summary

| Offset | Name         | Access | Reset       | Description |
|--------|--------------|--------|-------------|-------------|
| `0x00` | `CTRL`       | RW     | `0x0000_0000` | Bridge control |
| `0x04` | `STATUS`     | RW1C*  | `0x0000_0000` | Status / sticky error flags |
| `0x08` | `MR_BASE_LO` | RW     | `0x0000_0000` | Memory-region base address, bits `[31:0]` |
| `0x0C` | `MR_BASE_HI` | RW     | `0x0000_0000` | Memory-region base address, bits `[63:32]` |
| `0x10` | `MR_LEN`     | RW     | `0x0000_0000` | Memory-region length in bytes (bounds check) |
| `0x14` | `MR_RKEY`    | RW     | `0x0000_0000` | Expected 32-bit remote key (R_Key) |
| `0x18` | `BASE_PSN`   | RW     | `0x0000_0000` | Initial expected packet sequence number |
| `0x1C` | `RX_PKT_CNT` | RO     | `0x0000_0000` | Count of accepted (valid) UET packets |
| `0x20` | `ID`         | RO     | `0x55455401` | Block ID / version: ASCII `"UET"` + version `0x01` |
| `0x24` | `EXP_PSN`    | RO     | `0x0000_0000` | Live next-expected PSN (cumulative ACK point), `[15:0]` |
| `0x28` | `COMMIT_CNT` | RO     | `0x0000_0000` | Count of packets fully written to memory (each one ACKed) |
| `0x2C` | `NACK_CNT`   | RO     | `0x0000_0000` | `[15:0]` NACK frames sent, `[31:16]` NACKs dropped |

\* `STATUS` error bits are **write-1-to-clear**: writing a `1` to a sticky error
bit clears it; writing `0` leaves it unchanged. `STATUS[0]` (`ACTIVE`) is
read-only and ignores writes.

## Bitfields

### `CTRL` (`0x00`, RW)

| Bits   | Field        | Description |
|--------|--------------|-------------|
| `[0]`  | `ENABLE`     | `1` = bridge accepts and processes RX packets. `0` = RX back-pressured/idle. |
| `[1]`  | `SOFT_RESET` | Write `1` to clear the PSN scoreboard, counters and sticky errors. Self-clearing (reads back `0`). |
| `[2]`  | `NACK_DIS`   | `1` = send no NACKs (and count none). Reset `0`: NACKs on. |
| `[31:3]` | reserved   | Writes ignored, reads `0`. |

### `STATUS` (`0x04`)

| Bits   | Field        | Access | Description |
|--------|--------------|--------|-------------|
| `[0]`  | `ACTIVE`     | RO     | `1` while the bridge is enabled and has at least one transaction in flight. |
| `[1]`  | `RKEY_ERR`   | RW1C   | Sticky: set when a packet's `ses.rkey` did not match `MR_RKEY`. |
| `[2]`  | `BOUNDS_ERR` | RW1C   | Sticky: set when `ses.offset + ses.length > MR_LEN` (full-width sum: an offset that wraps 2^64 is out of bounds). |
| `[3]`  | `TRUNC_ERR`  | RW1C   | Sticky: set when an accepted frame ended (TLAST, TKEEP) before `74 + ses.length` bytes. The packet was aborted: whatever payload it carried may have been written inside its own target range, but it was not committed or ACKed, so the sender retransmits. |
| `[31:4]` | reserved   | —      | Reads `0`. |

### `MR_BASE_LO` / `MR_BASE_HI` (`0x08` / `0x0C`, RW)

64-bit host physical base address of the single memory region, split low/high.
Target write address is `{MR_BASE_HI, MR_BASE_LO} + ses.offset`.

### `MR_LEN` (`0x10`, RW)

Memory-region length in bytes. A packet is dropped (and `BOUNDS_ERR` set) when
`ses.offset + ses.length > MR_LEN`. The sum is taken in 65 bits, so an offset
near 2^64 cannot wrap to a small end address and pass.

### `MR_RKEY` (`0x14`, RW)

Expected 32-bit remote key. A packet whose `ses.rkey != MR_RKEY` is dropped and
`RKEY_ERR` is set.

### `BASE_PSN` (`0x18`, RW)

Initial expected packet sequence number; anchors bit 0 of the PSN scoreboard
window. Only the low 16 bits are significant in v1 (PSN is 16-bit on the wire).

### `RX_PKT_CNT` (`0x1C`, RO)

Free-running count of packets that passed validation and were accepted for DMA.
Cleared by `CTRL.SOFT_RESET`.

### `ID` (`0x20`, RO)

Constant `0x55455401`: bytes `0x55 0x45 0x54` = ASCII `"UET"`, low byte `0x01`
= major version. Lets software probe the block.

### `EXP_PSN` (`0x24`, RO)

`[15:0]`: the PSN scoreboard's live next-expected PSN, i.e. the oldest PSN not
yet written: the cumulative-ACK point the next ACK will carry. Starts at
`BASE_PSN` after `CTRL.SOFT_RESET`; advances when the oldest missing packet
commits (out-of-order arrivals beyond a gap leave it unchanged). `[31:16]`
read `0`.

### `COMMIT_CNT` (`0x28`, RO)

Count of packets whose payload has been fully written (last write response
received) and committed to the scoreboard; each one produces an ACK. Differs
from `RX_PKT_CNT` while a packet is still being written. Cleared by
`CTRL.SOFT_RESET`.

### `NACK_CNT` (`0x2C`, RO)

`[15:0]`: NACK frames sent on TX. `[31:16]`: NACKs dropped because the TX
framer's one NACK slot was taken, either by a NACK still waiting for TX, or by
a parser NACK in the same clock as a tracker (out-of-window) one. A dropped NACK
leaves the sender's retransmit timeout to recover. Both halves wrap at 2^16.
Cleared by `CTRL.SOFT_RESET`. NACKs suppressed by `CTRL.NACK_DIS` count in
neither half.

---

## Packet header layout (v1, modeled on UET AI Base Profile / RUD)

v1 handles a single Packet Delivery Context (PDC) and a single Memory Region
carrying **RUD RDMA-Write** packets only. The on-the-wire prologue the parser
consumes is **74 bytes**, laid out as:

```
byte 0                                        byte 73
|<-- outer 42B -->|<-- PDS 8B -->|<--- SES 24B --->| payload ...
 Eth(14) IPv4(20) UDP(8)  RUD request    RDMA-Write
```

Because `74 % 64 != 0`, the payload does **not** start on a 64-byte boundary; it
begins 10 bytes into beat 1 (byte 74). The RX parser therefore realigns the
payload with a 2-beat barrel shifter before issuing it to the DMA engine.

All multi-byte header fields are **big-endian** (network byte order), consistent
with Ethernet/IP/UDP framing.

### Outer headers (42 B)

| Offset | Size | Field | Notes |
|--------|------|-------|-------|
| 0  | 6 | `eth.dst_mac` | |
| 6  | 6 | `eth.src_mac` | |
| 12 | 2 | `eth.ethertype` | `0x0800` = IPv4 |
| 14 | 1 | `ipv4.ver_ihl` | `0x45` expected |
| 15 | 1 | `ipv4.dscp_ecn` | |
| 16 | 2 | `ipv4.total_len` | must equal `60 + ses.length` (`IP_TOTLEN_OVERHEAD`), else the packet is dropped as malformed |
| 18 | 2 | `ipv4.id` | |
| 20 | 2 | `ipv4.flags_frag` | |
| 22 | 1 | `ipv4.ttl` | |
| 23 | 1 | `ipv4.proto` | `0x11` = UDP |
| 24 | 2 | `ipv4.hdr_csum` | not checked in v1 |
| 26 | 4 | `ipv4.src_ip` | |
| 30 | 4 | `ipv4.dst_ip` | |
| 34 | 2 | `udp.src_port` | |
| 36 | 2 | `udp.dst_port` | must equal `UET_UDP_PORT` (`0x12B9` = 4793, the IANA-registered "uet" UDP port; see pkg) |
| 38 | 2 | `udp.length` | |
| 40 | 2 | `udp.csum` | not checked in v1 |

### PDS header — RUD request (8 B, offset 42)

| Offset | Size | Field | Notes |
|--------|------|-------|-------|
| 42 | 1 | `pds.ctl`   | `[7:4]` type (`0x1` = RUD request), `[3:0]` next_hdr (`0x2` = SES RDMA) |
| 43 | 1 | `pds.flags` | `[0]` ACK-request, `[1]` retransmit, rest reserved |
| 44 | 2 | `pds.psn`   | 16-bit packet sequence number |
| 46 | 2 | `pds.spdcid`| source PDC id |
| 48 | 2 | `pds.dpdcid`| destination PDC id |

### SES header — RDMA Write (24 B, offset 50)

| Offset | Size | Field | Notes |
|--------|------|-------|-------|
| 50 | 1 | `ses.opcode` | `0x01` = RDMA-Write (see pkg `UET_OP_*`) |
| 51 | 1 | `ses.flags`  | `[0]` SOM, `[1]` EOM, `[2]` HD (header_data valid), `[3]` ACK-req |
| 52 | 2 | `ses.msg_id` | message id (echoed in response) |
| 54 | 4 | `ses.rkey`   | remote key; checked against `MR_RKEY` |
| 58 | 8 | `ses.offset` | 64-bit buffer offset into the memory region |
| 66 | 4 | `ses.length` | payload byte length |
| 70 | 4 | `ses.hdr_data_hi` reserved | v1: reserved (full 64-bit header_data not used) |

### v1 simplifications vs. the UET specification

- Single PDC, single MR configured by CSRs; no connection/PDC table.
- RUD RDMA-Write only; no Read, Atomic, Send, or matching (RUDI/ROD) semantics.
- No Transport Security Sublayer (TSS / AES-GCM).
- Static entropy / no congestion-control spraying.
- SES header is a compact 24 B subset; the spec's full 44 B standard header,
  the 64-bit `header_data` completion field and extension headers are reserved.
- Header checksums (IPv4, UDP) are not validated; `udp.length` is not checked.
- Validation order at beat 1: format (EtherType, `ipv4.total_len`, IP proto,
  UDP port, PDS type, SES opcode; a mismatch is a silent drop) → `R_Key`
  (`RKEY_ERR`) → bounds (`BOUNDS_ERR`). The write descriptor goes to the DMA
  at beat 1, before the frame's end is seen. If the frame then ends short of
  `74 + ses.length` bytes (the MAC cut it), the parser aborts the packet: the
  DMA completes any burst in flight with zero-strobe beats, issues no more,
  and skips the commit (no ACK, a `NACK_TRUNC` instead); `TRUNC_ERR` is set.
  `RX_PKT_CNT` still counts the packet (it was accepted at beat 1);
  `COMMIT_CNT` does not.
- NACKs are a modeled subset: four reason codes, one pending NACK, no NACK
  rate limiting or retransmit request for gaps (the SACK covers gaps).

---

## TX ACK / NACK frame (64 B, one TLAST beat)

The bridge answers on its TX AXI4-Stream with one 64-byte frame per ACK or
NACK. The outer headers answer the peer: the stored outer header of the last
accepted packet (single PDC), or for an R_Key / bounds NACK the rejected
packet's own. The header is captured when the frame starts and held, with
TDATA, until TREADY.

| Offset | Size | Field | ACK | NACK |
|--------|------|-------|-----|------|
| 0  | 6  | `eth.dst_mac` | answered `eth.src_mac` | same |
| 6  | 6  | `eth.src_mac` | answered `eth.dst_mac` | same |
| 12 | 2  | `eth.ethertype` | `0x0800` | same |
| 14 | 20 | IPv4 | answered header, `ver_ihl 0x45`, `total_len 50`, `ttl 64`, proto UDP, checksum 0, src/dst IP swapped | same |
| 34 | 8  | UDP | ports swapped, length 30, checksum 0 | same |
| 42 | 1  | `pds.ctl` | `0x30` (type ACK, no next header) | `0x40` (type NACK) |
| 43 | 1  | `pds.flags` | `0` | NACK reason (below) |
| 44 | 2  | cumulative PSN | next expected PSN (`EXP_PSN`) | same, live |
| 46 | 2  | NACKed PSN | `0` | the PSN being NACKed |
| 48 | 16 | SACK | window bits 0..127 (bit *j* = `cum + j` received; bit 0 always 0) | same |

NACK reasons (`uet_pkg::NACK_*`):

| Code | Name | When | The packet |
|------|------|------|-----------|
| `1` | `NACK_RKEY`   | `ses.rkey != MR_RKEY` (beat 1) | dropped |
| `2` | `NACK_BOUNDS` | `ses.offset + ses.length > MR_LEN` (beat 1) | dropped |
| `3` | `NACK_TRUNC`  | accepted frame ended short (`TRUNC_ERR`) | aborted, not committed |
| `4` | `NACK_OOW`    | committed with a PSN ahead of the scoreboard window (`PSN - EXP_PSN` in `[256, 2^15)`) | written, not recorded |

Format drops (not UET, IPv4 length mismatch) and runts get no NACK; a duplicate
behind the window is re-ACKed, not NACKed.

ACKs coalesce (the newest scoreboard state is sent); NACKs are events. One
NACK waits at a time: a pending NACK goes out before a pending ACK (an ACK
already on the bus stays there), and a NACK that finds the slot taken is
dropped and counted in `NACK_CNT[31:16]`. A NACK frame doesn't consume the
pending ACK: it still follows.

See `rtl/uet_pkg.sv` for the bit-accurate SystemVerilog structs and the
authoritative constant values.
