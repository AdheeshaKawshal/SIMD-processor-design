# Top-Level SoC Architecture

Source diagram: `images/SIMD_Architecture.png` (drawn with 4 PEs, which is also the
current design, see `04-pe-design-local-accumulate.md`).

## Overview

```
                         Main Memory (DDR) ─ DDR memory controller
                          ▲        ▲        ▲
                      Input A   Input B   Output
                       DMA       DMA       DMA          ◀── addresses from the AGU
                          │        │        ▲
                          ▼        ▼        │
                     Memory     Memory    Result
                     bank A     bank B    memory
                          └─ Data Fetch Unit ─┘   ▲
                          Vector A / Vector B     │
                        PE0  PE1  PE2  PE3        │  (4-wide array)
                   └─ Ext-out→Ext-in reduction wires + 1 mux ─┘
                              OUTPUT bus ─────────┘

 PS (ARM) ──AXI-Lite──▶ CSR regs ─ Instruction memory ─ Config regs
                              │
   Program counter ──▶ Instruction Fetch Unit ──▶ Decoder ──▶ SIMD Controller
        ▲  reset PC                                    │        (operation, mask)
        └──────────────────────────────────────────────┤             │
                                                        ├──▶ PE Controller ──▶ PEs
                                                        └──▶ Config regs / AGU

  Status register update ◀── controller        Interrupt line: SIMD Processor ──▶ PS
```

## Component roles and reasoning

**PS ↔ AXI-Lite ↔ {CSR registers, Instruction Memory, Config registers}**: the
control-plane path. The ARM application processor writes the program and configuration
values, starts/stops execution and reads status through this register-style interface,
separate from the bulk data path. This satisfies the specification's requirement that
instructions be programmed via OCM or AXI-GP: AXI-Lite (a general-purpose, control-plane
AXI variant) is the appropriate interconnect class for this low-bandwidth traffic, as
opposed to the high-bandwidth AXI-HP path used for bulk data.

**CSR registers** (`05-isa-design-local-accumulate.md`): `CTRL` (`START`,
`SOFT_RESET`, `IRQ_EN`), `START_PC`, `PROG_LEN`, optional `DATA_FORMAT` on the control
side; `STATUS` (`BUSY`, `DONE`, `ERROR`, current opcode, instruction count), `ERR_CODE`,
`CUR_PC`, `CYCLE_CNT` on the status side. The status registers are driven only by the
core (the diagram's "Status register update" arrow); PS writes to them are ignored except
write-1-to-clear on `DONE`/`ERROR`.

**Program counter → Instruction Fetch Unit → Decoder**: a standard fetch-decode front
end. The PC starts at `START_PC` and the program ends when it reaches
`START_PC + PROG_LEN`, at which point the controller sets `DONE` and raises the
interrupt (there is no `HALT` opcode). The decoder unpacks the 5-bit opcode and the
fields; "Reset PC" in the diagram is the path by which `SOFT_RESET`/start reloads the PC.
The decoder forwards Control-layout instructions (`SET_*`, `VLOAD`, …) to the config
registers/AGU, and Compute-layout instructions to the SIMD controller.

**SIMD Controller and PE Controller**: the SIMD controller turns each compute instruction
into an *operation* and the active-PE *mask*; the PE controller turns those into the
per-PE signals (`alu_op`, `acc_mode`, `sel_a`, `sel_b`, per-PE enable) and, for
`DOT_RED`, runs the reduction step counter that drives the two reduction muxes and
stalls fetch until the reduction finishes.

**Config registers + Address Generation Unit (AGU)**: `SET_VBASE`, `SET_VSTRIDE`,
`SET_VLENGTH`, `SET_SBASE`, `SET_SCALAR` fill four base/stride/length/scalar slots. A
`VLOAD`/`VLOAD_PAIR`/`VSTORE`/`SLOAD`/`SSTORE` triggers the AGU, which computes
`addr_k = BASE + k·STRIDE` and drives the DMA controllers (the diagram's "AXI-Lite port
A / B / R" lines run from the AGU to the Input A, Input B and Output DMA controllers).
The AGU latches base/stride/length at trigger time, so the shared registers may be
reprogrammed immediately after. Stride is what realises **transpose** with no extra
hardware.

**Input A / Input B DMA controllers → Memory bank A / Memory bank B**: two physically
separate banks, each fed by its own DMA controller from DDR. Two independent banks is why
the ISA carries two independent operand addresses (`A`, `B`) per instruction rather than
one shared address. Each bank is sliced per PE: PE `k` owns a 16-slot slice, and
vector element `k` lands in PE `k mod PE_COUNT`.

**Data Fetch Unit → Vector A / Vector B buses → PE array**: one compute instruction's
`A`/`B` addresses select one slot in every PE's bank slice; the fetch unit lays those
elements across the 4 PEs' lanes in parallel, so one instruction issue processes 4
elements (one 64-bit bank word per operand). The same unit performs **scalar broadcast**: when an operand address equals
`SCALAR_ADDR`, it replicates the scalar register across all lanes instead of reading
memory, so no per-lane copy of a scalar is ever stored.

**PE array → OUTPUT bus → Result memory → Output DMA → DDR**: results are written into
Result memory (per-PE slices) and only DMA'd back to main memory when `VSTORE`/`SSTORE`
runs, keeping the working set in local memory during a computation. Dot-product partial
sums never touch Result memory: they live in the PEs' accumulators until `DOT_RED`
produces the single scalar (see the PE document).

**Interrupt line (SIMD Processor → PS)**: driven by `STATUS.DONE` and `STATUS.ERROR`
(gated by `CTRL.IRQ_EN`), satisfying the interrupt requirement and letting the ARM-side
driver avoid polling.

## Data-path widths and why `PE_COUNT = 4`

Figures are for the Zybo Z7-20 (XC7Z020); confirm against UG585 / DS187 and the board
manual before quoting them in the report. "Cycle" is one PL clock (100 MHz assumed).

| Stage | Width / rate | Notes |
|---|---|---|
| DDR3L interface | 32 bit, ~1050 MT/s → ~4.2 GB/s peak (~3 GB/s realistic) | shared by the ARM, every DMA and refresh; 64 bits per DDR clock cycle because both edges transfer |
| AXI-HP ports to the PL (4) | 64 bit (or 32), PL clock | 64 bit × 100 MHz = 0.8 GB/s per port = **4 Q1.15 elements per cycle** at peak, ~3 sustained. FIFOs in the port cross the PL/PS clock domains |
| AXI-GP ports | 32 bit | control only (AXI-Lite: CSRs, instruction memory, DMA registers) |
| DMA IP (AXI DMA / CDMA) | 32–1024 bit configurable | narrowed to 64 bit at the HP port; a wider DMA adds no bandwidth |
| AXI BRAM controller | 32–1024 bit | port A of the bank BRAM; port B faces the PEs with its own width (Block Memory Generator allows different widths per port) |
| BRAM (RAMB36E1) | up to 36 bit/port true dual port, 72 bit simple dual port | bank width is built by placing BRAMs side by side; 140 RAMB36 on the device |
| PE array, one operand | 4 × 16 = 64 bit per cycle | exactly one HP beat |

**Balance argument.** Each operand (A and B) has its own input DMA and HP port, so the
array can consume at most what one port delivers: 4 elements per cycle per operand. Four
PEs match that; eight would need 16 elements per cycle for a streamed dot product, which
two ports cannot supply (the DDR total would also be nearly exhausted with four ports at
100 MHz). For streamed kernels 8 PEs therefore achieve the same ~3 MACs/cycle as 4 PEs
with half the utilisation. More PEs only help when data is reused from the banks (blocked
matrix multiply) or both ports feed one operand. `PE_COUNT` stays a parameter so the
report can show measured throughput at 2, 4 and 8 PEs.

**Path and coherence.** The ARM writes data to DDR and programs the DMA through an
AXI-GP port; the DMA is a master on an AXI-HP port, reads DDR, and writes the bank through
the AXI BRAM controller (memory-mapped) or an AXI-Stream-to-BRAM writer. HP ports are not
cache-coherent: the C driver must flush the data cache over any buffer the DMA will read
and invalidate it over any buffer the DMA wrote, and use physically contiguous buffers.

**Burst efficiency.** One AXI burst of 4 beats × 64 bit is 32 bytes, exactly one DDR3
burst (8 × 32 bit). Long contiguous bursts run near peak; strided or single-element reads
still cost a full DDR burst each, which is why column access is slow and why matrix
multiply prefers contiguous rows (see `02-required-operations.md`).

## Instruction loading path

The PS writes the 32-bit instructions into Instruction Memory through the AXI-Lite slave,
one write per instruction (the 32-bit word was chosen partly so that no instruction needs
two AXI-Lite writes). The instruction memory is 1024 words (10-bit `START_PC`/PC);
`PROG_LEN` (9-bit) bounds a single program to 512 instructions. The PS then writes
`START_PC`, `PROG_LEN`, sets `IRQ_EN` and writes `START`.

## Interconnect choice: AXI SmartConnect over AXI Interconnect

Both the control-plane (AXI-Lite) and data-plane (AXI-HP, for DMA-to-DDR traffic) paths
use **AXI4 / AXI4-Lite** exclusively — nothing in this design needs legacy AXI3 support.
AXI SmartConnect is recommended over the older AXI Interconnect IP for this reason: it
targets AXI4/AXI4-Lite-only designs specifically and synthesises to better
resource-utilisation and timing results than the general-purpose AXI Interconnect, which
carries extra logic to support AXI3 compatibility this design does not use.

## Compliance mapping to the project specification

| Spec requirement | How this architecture satisfies it |
|---|---|
| ≥2 PEs | 4 PEs provided; `PE_COUNT` is a parameter (power of two, ≤ 16) |
| Coupled to an application processor | ARM PS, connected via the AXI-Lite control path, the DMA data path and an interrupt line |
| Application processor programs instructions and input data | PS writes instruction memory and CSRs over AXI-Lite and places data in DDR for the DMAs |
| Data shared via DMA through main memory | Input A / Input B / Output DMA controllers, all driven by the AGU and routed through the DDR memory controller |
| Instructions programmed via OCM or AXI-GP | Instruction memory is written over the AXI-Lite path from the PS |
| Interrupts for completion / exceptions | `DONE` and `ERROR` status bits drive one interrupt line back to the PS |
| Scalar / vector / matrix operations | Full table except cross product (excluded) — `02-required-operations.md` |
| Parameterisation, scalability, throughput optimisation, resource use | `PE_COUNT` parameter; reduction grows by one step per doubling; MAC-per-lane mapped to DSP48E1; `CYCLE_CNT` for measurement |
| DMA initialisation and streaming demonstration | `VLOAD`/`VSTORE` stream vectors through the AGU and DMAs; tiled execution streams long vectors through the small banks |

## Local memory handling

**Dual-port BRAM is the mechanism.** Each bank (A, B, Result) is a BRAM with two
independent ports: port A faces the DMA side (AXI BRAM controller or stream writer) and
port B faces the PEs/data fetch unit. One port can write one address while the other reads
a different address in the same cycle, at full speed. Port B's width is chosen
independently of port A's (Block Memory Generator allows different widths), so a bank word
on the PE side is `PE_COUNT × 16` bits. Read latency is one cycle (two with the output
register enabled for timing), which the data fetch unit and controller must allow for.

**Double buffering.** Each bank is split into two halves selected by the top address bit.
While the PEs read one half, the DMA fills the other; at a tile boundary the controller
flips the bit on both sides, and nothing is copied. The Result bank works the same way in
reverse (PEs write one half while the output DMA drains the other). The halves never
overlap, so the same-address collision case of BRAM (undefined or write-mode dependent
read data) cannot occur. Double buffering is needed at any `PE_COUNT`: it is what lets the
4-PE array reach the DMA rate. It does **not** raise the ceiling set by the DMA rate.

**Transfer sizing.** A DMA transfer costs a fixed start-up latency plus one beat per cycle.
The latency is amortised by making transfers long, which is limited by the **bank size,
not the PE count**: a 4-PE array can fetch the same 8-element or 60-element tile in one
transfer as an 8-PE array can. Do not size transfers to the PE count. AXI also allows
several outstanding read requests, so back-to-back bursts overlap their latencies. The
practical lever for lower overhead is therefore **deeper banks** (fewer, larger transfers),
which is cheap because a BRAM is far deeper than the 16 slots currently addressed.

**Load phase vs. compute phase.** Loading a whole tile and then computing on it (no
overlap) costs `load + compute`; with double buffering it costs about `max(load, compute)`.
Wider arrays shorten only the compute term, so their benefit shows only when compute
exceeds load, i.e. when each loaded element is reused (blocked matrix multiply) or the
fixed per-dot-product reduction is hidden behind the next load.

**Bank organisation (leaning, not decided).** Wide-word banks, where one bank word holds
one element per lane (64 bits for 4 PEs) and one read at one address feeds the whole array,
match a contiguous DMA burst directly and keep the fetch path simple. The alternative,
narrow per-PE slices, is easier to reason about per PE but wastes BRAM width.

## Open items

- **Bank depth.** 16 slots is too small (60 elements per vector at 4 lanes) and costs
  extra transfers. Decide the depth together with the double-buffer split and the address
  field width (`05-isa-design-local-accumulate.md`, open item 6).
- **AXI-HP port arrangement.** Input A, Input B and Output DMAs can share one HP port via
  SmartConnect or use separate ports; decide with the DMA burst design.
