# Processing Element (PE) Design — With Adder Tree (superseded)

## Status

**Superseded** by `04-pe-design-local-accumulate.md` (8 PEs, no adder tree). Kept for
comparison; the text below still describes the 4-PE adder-tree design as it was written
when it was the active decision. The alternative design
that avoids a dedicated adder tree entirely — reusing the PE array's own ALUs for
cross-PE reduction via a register feedback network — is preserved in
`04-pe-design-no-adder-tree.md` for comparison. Both are internally consistent; this
one trades a small amount of extra hardware (a combinational adder tree + a persistent
accumulator slot) for a simpler ISA and fewer instructions per dot product.

## Governing philosophy (unchanged)

The PE itself is still "just a simple ALU" (`ADD`/`SUB`/`MUL`, one operation per
cycle) — everything above that (sequencing, matrix decomposition, double-talk
detection) is still pushed into software. The one addition here is a **shared
reduction unit sitting after the PE array**, not inside any individual PE, that
collapses all `PE_COUNT` lanes' products into one scalar in a single cycle.

## What we're taking from the ISA specification PDF, and what we're not

The `SIMD Processor ISA Specification.pdf` (Adheesha, Sep 2026) describes a more
general, parameterizable-`P` design with its own `DOT_CLR`/`DOT_ACC` opcodes explicitly
driving an adder tree. We adopt that reduction mechanism and its "narrow storage, wide
accumulate" numeric discipline. We are **not** adopting, for this project's scope:

- The **AGU / `SET_BASE` / `SET_STRIDE` / `LOAD` / `STORE`-triggered DMA streaming**
  model, where instructions themselves trigger bursts from DRAM into tiny 16-slot
  per-PE local memories. Our top-level architecture (`06-top-level-architecture.md`)
  already bulk-preloads Data Memory A/B/Result via CDMA *before* a program runs, and
  every instruction addresses those memories directly — this is simpler and matches
  what's already decided at the SoC level. Revisit only if streaming turns out to be
  needed.
- **`DOT_SFT`** (auto-incrementing output index for scans of many dot products) — our
  code generator already emits a fresh `Addr_R` per dot product, so an
  auto-increment opcode buys nothing here.
- **Cross product and RLS support** — out of scope per `01-application-and-algorithm.md`
  and `02-required-operations.md`.
- The PDF's 40-bit-word-spanning-two-32-bit-AXI-words instruction format — see
  `05-isa-design-with-adder-tree.md` for why our narrower scope lets the whole
  instruction fit in a single 32-bit word instead.

## PE datapath

```
 Data Mem A ──▶ IN A ─┐
                       ├── ALU (ADD / SUB / MUL) ──▶ elementwise result (per lane)
 Data Mem B ──▶ IN B ─┘                │
                                        │  (only when alu_op = MUL, feeding the
                                        ▼   reduction path below)
                              per-lane product, one per PE
```

Each PE is unchanged from the simplest possible ALU: two inputs straight from Data
Memory A/B, one operation, one output. There is no feedback mux, no `a_sel`/`b_sel` —
those only existed in the no-adder-tree design to let PEs reach each other's
registers. Here, cross-lane combination is handled entirely by dedicated hardware
sitting after the array.

## The reduction unit

```
        PE0.product  PE1.product  PE2.product  PE3.product
              │            │            │            │
              └─────┬──────┘            └─────┬──────┘
                 adder (L1)                 adder (L1)
                     └──────────┬──────────────┘
                             adder (L2)
                                 │
                           reduce_sum (this pass)
                                 │
               ┌─────────────────┴─────────────────┐
               │ DOT_CLR: Result[R] <= reduce_sum    │
               │ DOT_ACC: Result[R] <= Result[R] +   │
               │           reduce_sum                 │
               └───────────────────────────────────────┘
```

This is a combinational binary tree (`log2(PE_COUNT) = 2` adder levels for
`PE_COUNT = 4`), sized for guard bits as in `03-numeric-format.md`. Unlike the
no-adder-tree design, **there is no per-PE accumulator register** — the running sum
lives directly in Result Memory at address `R`, and `DOT_CLR`/`DOT_ACC` both write it
on every single pass (not just at the end). This means the *last* instruction of a
dot-product sequence already leaves the correct final scalar sitting in Result Memory
— no separate final store instruction is needed, unlike a MAC-only per-PE design that
still has to commit its own register somewhere.

## Worked example — 256-tap LMS dot product, this variant

| Step | Instructions | What happens |
|---|---|---|
| First pass | 1 × `DOT_CLR` (`Addr_A=w_base`, `Addr_B=x_base`, `Addr_R=y_addr`) | adder tree reduces the 4 products from taps {0,1,2,3}, **overwrites** `Result[y_addr]` |
| Remaining passes | 63 × `DOT_ACC` (`Addr_A=w_base+j`, `Addr_B=x_base+j`, `Addr_R=y_addr`, `j=1..63`) | adder tree reduces the next 4 taps each pass, **adds onto** `Result[y_addr]` |

**Total: 64 instructions, 1 scalar output** — compare to the no-adder-tree variant's 66
(64 MAC + 2 register-only reduction stages). The saving is small in instruction count
(2 instructions) but real in *mechanism*: this variant needs zero extra reduction-stage
instructions ever, regardless of `PE_COUNT`, because the whole `PE_COUNT`-wide
reduction happens in the same cycle as the multiply, in dedicated hardware — the
no-adder-tree variant's `log2(PE_COUNT)` extra instructions per dot product is the
direct cost of *not* having this hardware.

## Fused weight update (`WUPD`) — the other benefit of this variant

Because a dedicated arithmetic path already exists outside the plain PE ALUs, this
variant can also afford **one fused instruction** for the LMS weight update, instead of
the no-adder-tree variant's `MUL`-then-`ADD` decomposition:

```
WUPD   Addr_A = x_base+j,  Addr_R = w_base+j   (Addr_B points at the broadcast µ·e[n] scalar)
       -- Result[w_base+j] <= Result[w_base+j] + mem[Addr_B] * mem[Addr_A]
```

64 chunks × **1** instruction = 64 instructions per full weight-update pass over 256
taps, versus 128 for the no-adder-tree variant's `MUL`+`ADD` decomposition. See
`05-isa-design-with-adder-tree.md` for the full opcode and field definitions.

## Numeric width and the accumulator

Following the PDF's "narrow storage, wide accumulate" guidance: the adder tree and the
running-sum write-back to Result Memory both operate at the full 48-bit width used
throughout this project (see `03-numeric-format.md`), narrowing to 16-bit Q1.15 only
if/when a value is later read back out to DRAM by the PS. This costs nothing in DSP
slices — only the adder tree itself (LUT fabric) needs the extra width; the multiplier
inside each PE stays 16×16.

**Known risk, carried over from the PDF**: if `µ·e[n]·x[n-i]` rounds to a value smaller
than the Q1.15 LSB before being added by `WUPD`, that weight update silently rounds to
zero and the filter stops adapting on that tap even though the algorithm should still
be converging. Mitigated the same way — `WUPD`'s add happens at 48-bit width before any
narrowing — but worth simulating (Q1.15 vs. floating-point reference) before committing
final values for `µ` and tap count, per the PDF's own recommendation.

## Register/datapath widths

| Element | Width | Notes |
|---|---|---|
| IN A, IN B (per PE) | 16-bit | Q1.15, matches memory width |
| Per-PE product (feeding the adder tree) | 32-bit | Q1.15 × Q1.15 = Q2.30 |
| Adder tree internal width, Result-Memory accumulator slot | 48-bit | guard bits per `03-numeric-format.md` |
