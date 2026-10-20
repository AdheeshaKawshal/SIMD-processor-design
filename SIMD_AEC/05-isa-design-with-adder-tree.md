# ISA Design — With Adder Tree (superseded)

## Status

**Superseded** by `05-isa-design-local-accumulate.md`; kept for comparison. The text
below still describes the 4-PE adder-tree ISA as it was written when it was the active
decision, paired with `04-pe-design-with-adder-tree.md`.
The alternative, register-feedback-only ISA (no dedicated reduction hardware) is
preserved in `05-isa-design-no-adder-tree.md`. Structure and field-encoding discipline
here are adapted from `SIMD Processor ISA Specification.pdf` (Adheesha, Sep 2026),
scoped down to this project's target (single-mic LMS AEC: no RLS, no cross product, no
AGU/DRAM-streaming — see `04-pe-design-with-adder-tree.md` for exactly what was and
wasn't carried over and why).

## Instruction word format

Every instruction is a **fixed 32-bit word**, one instruction per word, one word per
BRAM location in Instruction Memory — no instruction ever spans two memory locations.

```
 [31:28]      [27:20]      [19:12]      [11:4]       [3:0]
┌─────────┬────────────┬────────────┬────────────┬──────────┐
│ opcode  │  Addr_A    │   Addr_B   │   Addr_R   │ reserved │
│ (4 bits)│  (8 bits)  │  (8 bits)  │  (8 bits)  │ (4 bits) │
└─────────┴────────────┴────────────┴────────────┴──────────┘
```

**Why 32 bits, not 40 like the reference spec**: the reference design's 40-bit word is
sized for its own `SET_BASE` instruction (a 32-bit DRAM address plus slot-select bits),
which this project doesn't use — we address Data Memory A/B/Result directly, already
bulk-loaded by CDMA before a run starts (see `06-top-level-architecture.md`). Dropping
that requirement means every field here fits in 32 bits with 4 bits to spare, and — a
genuine simplification over the reference spec — the instruction never needs to span
two 32-bit AXI-Lite words the way a 40-bit instruction does.

**Why 8-bit address fields**: each addressable local memory needs to hold at least 64
words per PE (256 taps ÷ `PE_COUNT=4`), for both the `x` history and the `w` weights,
plus headroom for temporaries and matrix-op operands. 8 bits gives 256 addressable
words per PE per memory — comfortably above the 64-word minimum, with room to spare for
larger matrix operands without changing the instruction format.

**Reserved bits**: the 4 trailing bits are unused by every current opcode and must be
written `0` by the assembler/code generator — this is free headroom for a future field
(e.g. a predicate/mask bit) without widening the word.

**Which fields an opcode actually uses is opcode-implied, not a separate control bit**:
there is no explicit `write_en` field. Whether `Addr_R` is written, and whether it
overwrites or accumulates, follows directly from which opcode was decoded (see the
table below) — exactly as in the reference spec, where "fields an opcode doesn't use
are don't-care."

## Final opcode set

| Opcode | Value | A used | B used | R used | Semantics |
|---|---|---|---|---|---|
| `NOP` | `0000` | – | – | – | Idle cycle; PC still advances. Filler only, not an end-of-program marker. |
| `HALT` | `0001` | – | – | – | Asserts a dedicated `halt` signal: freezes the PC and drives the completion interrupt to the PS. |
| `ADD` | `0010` | yes | yes | yes | `Result[R] = mem[A] + mem[B]`, elementwise across all `PE_COUNT` active lanes, one cycle. |
| `SUB` | `0011` | yes | yes | yes | `Result[R] = mem[A] - mem[B]`. Used for the LMS error `e[n] = d[n] - y[n]`. |
| `MUL` | `0100` | yes | yes | yes | `Result[R] = mem[A] * mem[B]`. If an operand address falls in the scalar-broadcast bank (see `04-pe-design-with-adder-tree.md`'s predecessor doc), that value is replicated across all lanes. |
| `DOT_CLR` | `0101` | yes | yes | yes | Adder tree reduces `mem[A][i] * mem[B][i]` across all lanes in one cycle, **overwrites** `Result[R]`. First instruction of a dot-product sequence. |
| `DOT_ACC` | `0110` | yes | yes | yes | Same reduction, but **adds onto** the existing `Result[R]`. Every instruction after the first in a dot-product sequence. |
| `WUPD` | `0111` | yes (=x) | yes (=µ·e, broadcast) | yes (=w) | `Result[R] = Result[R] + mem[B] * mem[A]` — the entire LMS weight-update step, one instruction, one chunk. |
| `SHIFT` | `1000` | – | – | yes | `Result[R] = neighbor_left.Result[R]`; lane 0 instead takes the next fresh sample. Advances the LMS delay line. Optional — include only if the demo needs a genuinely sliding window rather than a fresh DMA load per sample block. |
| — reserved | `1001`–`1111` (7 values) | | | | Held for future extensions without re-encoding the existing set. |

## Why this is simpler than the no-adder-tree ISA in one respect, and costlier in another

- **Simpler**: no `a_sel`/`b_sel` fields at all. Every operand is always fresh from
  memory; the adder tree (not operand routing) does the cross-lane work. There's also
  no `r_select`-style field, unlike the reference repo examined early in this design
  process (`ARCHITECTURE.md`), because write-back source is opcode-implied here too —
  `DOT_CLR`/`DOT_ACC` always write from the adder tree, everything else always writes
  from the plain ALU, so no separate mux-select bit is ever needed.
- **Costlier**: needs the actual adder-tree circuit + a persistent accumulator
  behavior in Result Memory (see `04-pe-design-with-adder-tree.md`), which the
  no-adder-tree design avoids entirely. That's the real trade being made by choosing
  this variant.

## Worked example 1 — 256-tap dot product (`y[n]`)

```
DOT_CLR  Addr_A=w_base,    Addr_B=x_base,    Addr_R=y_addr
DOT_ACC  Addr_A=w_base+1,  Addr_B=x_base+1,  Addr_R=y_addr
DOT_ACC  Addr_A=w_base+2,  Addr_B=x_base+2,  Addr_R=y_addr
...
DOT_ACC  Addr_A=w_base+63, Addr_B=x_base+63, Addr_R=y_addr
```

**64 instructions total, 1 scalar output.** The last `DOT_ACC` already leaves the
correct `y[n]` in Result Memory — no separate store instruction.

## Worked example 2 — vector length not a multiple of 4 (padding convention, unchanged)

Same convention as the no-adder-tree design: the code generator zero-fills unused
lanes of the final chunk in Data Memory A/B before issuing that chunk's instruction.
For `N = 10`, `PE_COUNT = 4`: `ceil(10/4) = 3` instructions, the third with 2 real
lanes and 2 zero-padded lanes; the caller simply never reads the padded slots back as
meaningful data. This applies identically to `ADD`/`SUB`/`MUL`/`DOT_CLR`/`DOT_ACC` —
zero-padding is always safe for these opcodes since `0 + x = x` and `0 * x = 0`
contribute nothing wrong to a sum.

## Worked example 3 — LMS weight update (`WUPD`)

```
WUPD  Addr_A=x_base,    Addr_B=mu_e_broadcast, Addr_R=w_base
WUPD  Addr_A=x_base+1,  Addr_B=mu_e_broadcast, Addr_R=w_base+1
...
WUPD  Addr_A=x_base+63, Addr_B=mu_e_broadcast, Addr_R=w_base+63
```

**64 instructions total** for a full 256-tap weight-update pass — half the
no-adder-tree variant's 128, since `WUPD` fuses the multiply and the accumulate-add
into one instruction rather than needing a separate `MUL` and `ADD`.

## `HALT` semantics (unchanged from the no-adder-tree design)

`NOP` advances the PC and does nothing else. `HALT` asserts a dedicated `halt` signal
that freezes the PC and drives the completion interrupt — this must be wired as its
own signal in the controller, not inferred implicitly from the opcode value.

## Full coverage against the required operation table

| Spec-required operation | Opcode sequence |
|---|---|
| Scalar add / sub / mul | single `ADD` / `SUB` / `MUL`, length-1 address |
| Vector add / sub | `ADD` / `SUB`, elementwise, `ceil(N/4)` instructions, zero-padded tail |
| Vector scalar-mul / elementwise-mul | `MUL` (broadcast via memory replication for the scalar case) |
| Vector dot product | `DOT_CLR` then `ceil(N/4)-1` × `DOT_ACC` — see Worked example 1 |
| Vector cross product | **excluded** (out of scope) |
| Matrix add / sub / scalar-mul | `ADD` / `SUB` / `MUL` over the flattened matrix |
| Matrix-vector multiply | one dot-product sequence per output row, fresh `Addr_R` per row |
| Matrix-matrix multiply | one matrix-vector-multiply per column of the second matrix |
| Transpose | no opcode — addressing pattern only, decided by the code generator |
| LMS weight update (application-specific) | `WUPD`, one instruction per 4-wide chunk — see Worked example 3 |

## Scaling note: instruction memory sizing (unchanged reasoning)

No hardware loop counter here either — every unrolled instruction must fit in
Instruction Memory before a run starts. A full dot product is 64 instructions, a full
weight-update pass is 64 (down from the no-adder-tree variant's 66 and 128
respectively) — trivially small for the AEC target. As before, this design does not
commit to sizing Instruction Memory for arbitrarily large one-shot matrix-matrix
multiplies; see `05-isa-design-no-adder-tree.md` for the identical reasoning, which
applies unchanged to this variant.
