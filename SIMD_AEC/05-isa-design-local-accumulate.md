# ISA Design — 4 PEs, Local Accumulation (current default)

## Status

**This is the currently active ISA decision**, paired with
`04-pe-design-local-accumulate.md`. It supersedes `05-isa-design-with-adder-tree.md`
and `05-isa-design-no-adder-tree.md` (kept for comparison). The encodings follow the
team's diagrams `images/ISA_Compute.png`, `images/ISA_Memory.png`,
`images/Control_Registers.png` and `images/Status_Registers.png`, which in turn adapt
`SIMD Processor ISA Specification.pdf` (Adheesha, Sep 2026). Where this document
**departs from or adds to the diagrams**, it says so in "Changes relative to the
diagrams" so the diagrams can be brought in line.

Items marked **(proposal)** are this document's interpretation and need confirming; they
are collected in "Open items".

## Instruction word format

Every instruction is a fixed **32-bit word**, one instruction per Instruction-Memory
location, written by the PS through AXI-Lite (one AXI-Lite write per instruction — the
reference PDF's 40-bit word needed two).

```
 [31:27]          [26:0]
┌─────────┬──────────────────────────────────────────┐
│ opcode  │  payload (layout depends on the opcode)  │
│ (5 bits)│                                          │
└─────────┴──────────────────────────────────────────┘
```

The opcode is always in the same place and is decoded first. Unused bits are reserved and
written `0`. Two payload layouts cover everything:

| Layout | Used by | Payload |
|---|---|---|
| **Compute** | `ADD SUB MUL DOT_CLR DOT_ACC DOT_RED WUPD PE_EXPORT` (and `NOP`) | `A[26:23]` `B[22:19]` `R[18:15]` `rsvd[14:0]` — each a 4-bit local address; an opcode reads only the fields it uses |
| **Control** | `SET_*`, `VLOAD`, `VLOAD_PAIR`, `VSTORE`, `SLOAD`, `SSTORE` | slot and/or local address in the high bits, a `value[15:0]` (or `mask[15:0]`) at the low end |

Compute instructions are broadcast to all PEs (gated by the active-PE mask); Control
instructions execute once in the control unit and configure or trigger data movement.

## Opcode table

| Opcode | Value | Fields | Semantics |
|---|---|---|---|
| `NOP` | `00000` | – | Idle cycle; PC advances. |
| `ADD` | `00001` | A B R | `Result[R] = bankA[A] + bankB[B]` per active lane; accumulator also updated. |
| `SUB` | `00010` | A B R | `Result[R] = bankA[A] - bankB[B]`. |
| `MUL` | `00011` | A B R | `Result[R] = bankA[A] * bankB[B]`. An operand address equal to `SCALAR_ADDR` (**proposal**: 15) reads the scalar register broadcast to every lane. |
| `DOT_CLR` | `00100` | A B | Every PE: `acc = A*B` (active lanes) or `acc = 0` (inactive lanes). No memory write. First instruction of a dot product. |
| `DOT_ACC` | `00101` | A B | Every active PE: `acc += A*B`. No memory write. |
| `DOT_RED` | `00110` | R | Runs the 2-step reduction of `04-pe-design-local-accumulate.md` (multi-cycle, fetch stalled). Result: PE0's accumulator holds the scalar; it is written to `Result[R]` of lane 0 and latched in the scalar result register. Independent of the mask. |
| `SHIFT` | `00111` | R | `Result[R] = neighbour_left.Result[R]`; lane 0 takes a fresh value. Delay-line advance. Kept from the diagram; semantics deferred (open item 5). |
| `WUPD` | `01000` | A R | `Result[R] = Result[R] + scalar * bankA[A]` (scalar broadcast from the scalar register). Executed as two internal steps on the existing PE (`acc = scalar*A`, then `Result[R] = Result[R] + acc`) — no new PE hardware. |
| `PE_EXPORT` | `01001` | A | Exports a local value onto the shared output bus, one PE at a time, for debug/readback. |
| `SET_VBASE_HI` | `01010` | slot, value | `VBASE[slot][31:16] = value` — DRAM base of vector slot 0–3. |
| `SET_VBASE_LO` | `01011` | slot, value | `VBASE[slot][15:0] = value`. |
| `SET_VSTRIDE` | `01100` | slot, value | Element stride of the vector slot (contiguous = element size; `row_width × element size` = column walk, i.e. **transpose**). |
| `SET_VLENGTH` | `01101` | slot, value | Element count of the vector slot; drives `ceil(LENGTH / PE_COUNT)` load passes. |
| `SET_SBASE_HI` | `01110` | slot, value | High half of the DRAM address of scalar slot 0–3. |
| `SET_SBASE_LO` | `01111` | slot, value | Low half. |
| `SET_SCALAR_HI` | `10000` | slot, value | High half of scalar register `S[slot]` (immediate, no DRAM access). |
| `SET_SCALAR_LO` | `10001` | slot, value | Low half. |
| `SET_MASK` | `10010` | mask | 16-bit active-PE mask; `0` = decode but discard. Used for scalar (single-lane) steps. |
| `VLOAD` | `10011` | l_addr, slot | Address-generation unit streams vector slot `slot` from DRAM through the input DMA into the matching bank at local address `l_addr`, element `k` into PE `k mod PE_COUNT`; unused lanes of a final short pass are **zero-filled** (**proposal**). |
| `VLOAD_PAIR` | `10100` | l_addr0 slot0 l_addr1 slot1 | Two `VLOAD`s sharing one lane counter, issued together (operands A and B of a dot product). |
| `VSTORE` | `10101` | l_addr, slot | Reverse direction: Result memory → output DMA → DRAM at `VBASE[slot] + k·VSTRIDE[slot]`. |
| `SLOAD` | `10110` | slot | Loads a scalar from DRAM at `SBASE[slot]` into `S[slot]` through the DMA path. |
| `SSTORE` | `10111` | slot | Stores a scalar (**proposal**: the scalar result register written by `DOT_RED`) to DRAM at `SBASE[slot]`. |
| — reserved | `11000`–`11111` | | 8 values held for future extension. |

**Slot convention** (software, not hardware — inherited from the reference PDF): slot 0 =
operand A, slot 1 = operand B, slot 2 = result/output, slot 3 = spare. `VLOAD` slot 0
therefore targets bank A and slot 1 targets bank B; `VSTORE` slot 2 reads Result memory.

**There is no `HALT`.** End of program is `PC = START_PC + PROG_LEN`
(`Control_Registers.png`): the controller then sets `STATUS.DONE`, clears `BUSY` and
raises the interrupt if `CTRL.IRQ_EN` is set.

## Changes relative to the diagrams

1. `DOT_SFT` (`00110`) is **renamed `DOT_RED`** and redefined: the diagram's field
   layout (only `R`) is kept, but the operation is now the 2-step cross-PE reduction
   rather than an output-index advance. The opcode value is unchanged.
2. `DOT_CLR`/`DOT_ACC` no longer use `R`: with local accumulation they write no memory.
3. `WUPD` has no `B` field: its multiplier operand is the broadcast scalar.
4. `SCALAR_ADDR` (local address 15) is reserved as the scalar-broadcast source; usable
   local slots are 0–14. The diagrams do not say how a scalar reaches the lanes.

## Operand memory model

Each PE owns three private 16-slot × 16-bit slices (Q1.15): **bank A**, **bank B** and
**Result** (`images/SIMD_Architecture.png`). Compute instructions read bank A at `A` and
bank B at `B`, and write Result at `R`. A scalar operand is not stored per lane: the data
fetch unit replicates the scalar register across the lanes when the address is
`SCALAR_ADDR`.

Capacity consequence: one vector occupies up to 15 slots × 4 lanes = **60 elements** in a
bank (one bank word is 4 × 16 = 64 bits, matching one AXI-HP beat). That is small, so
tiling is the normal case rather than the exception: longer vectors stream through in
tiles (possible because the accumulators persist across loads — see the PE document), and
matrices are likewise tiled by the code generator. If this proves too tight, the slot
count is the thing to grow (open item 6), not the lane count.

## Sequences the core operations compile to

`P = PE_COUNT = 4`. "Load" means the `SET_*` instructions plus `VLOAD_PAIR`.

**Vector dot product, `N ≤ 60`** — `ceil(N/P)` passes:

```
Load   a -> bank A, b -> bank B
DOT_CLR  A=0,  B=0
DOT_ACC  A=1,  B=1
...                         ; ceil(N/4) - 1 of these
DOT_ACC  A=k,  B=k
DOT_RED  R=y                ; ~5 cycles, fixed
SSTORE   slot               ; optional: scalar to DRAM
```

`N = 32` → 1 `DOT_CLR` + 7 `DOT_ACC` + 1 `DOT_RED` = 9 instructions, ≈ 8 + 5 cycles
(issue-limited plus the fixed reduction). Compare the adder-tree variant's
`ceil(N/4)` instructions with no reduction stall, and the old 4-PE no-adder-tree
variant's `ceil(N/4) + 2`.

**Dot product with `N > 60`:** `DOT_CLR` on the first tile, then alternate
`VLOAD_PAIR` / `DOT_ACC…`, then one `DOT_RED`.

**Scalar `e = d − y`:** `SET_MASK 0x0001` then `SUB`, then `SET_MASK 0x000F` (all 4
PEs active).

**LMS weight update over `N` taps, `mu_e` in the scalar register:**
`SET_SCALAR_*` (or `SLOAD`) then `ceil(N/4)` × `WUPD A=x+j, R=w+j`.

## Full coverage against the required operation table

| Spec-required operation | Realisation |
|---|---|
| Scalar add / sub / mul | `ADD` / `SUB` / `MUL` with `SET_MASK 0x0001` (or a length-1 vector) |
| Vector add / sub | `ADD` / `SUB`, `ceil(N/4)` instructions; zero-filled tail |
| Vector scalar-multiply | `MUL` with one operand at `SCALAR_ADDR` |
| Vector element-wise multiply | `MUL` |
| Vector dot product | `DOT_CLR`, `DOT_ACC`…, `DOT_RED` |
| Vector cross product | **excluded** — no opcode, no software routine (see `02-required-operations.md`) |
| Matrix add / sub / scalar-multiply | `ADD` / `SUB` / `MUL` over the flattened (row-major) matrix |
| Matrix-vector multiply | one dot-product sequence per row: `SET_VBASE` advance, `VLOAD_PAIR`, `DOT_*`, `DOT_RED`, `SSTORE` |
| Matrix-matrix multiply | `C[i,j] = dot(row i of A, row j of Bᵀ)` with Bᵀ prepared by the ARM; every dot product is two contiguous-row streams (see `02-required-operations.md`) |
| Transpose | no opcode: `SET_VSTRIDE = row_width × element size` on load/store (kept even though matrix multiply uses a software-transposed B) |

Application-specific (not in the spec table): LMS weight update = `WUPD`.

## Control and status registers

As drawn in `Control_Registers.png` / `Status_Registers.png` (AXI-Lite slave, PS-facing):

| Offset | Register | Fields |
|---|---|---|
| `0x00` | `CTRL` | `START`[0] W1S/SC, `SOFT_RESET`[1] W1S/SC, `IRQ_EN`[2] RW |
| `0x04` | `START_PC` | `[9:0]` — first instruction (up to 1024 instructions addressable) |
| `0x08` | `PROG_LEN` | `[8:0]` — instruction count |
| `0x0C` | `DATA_FORMAT` (optional) | `FORMAT`[1:0] |
| `0x20` | `STATUS` | `BUSY`[0], `DONE`[1] W1C, `ERROR`[2] W1C, `CUR_OPCODE`[15:8], `INSTR_DONE_CNT`[24:16] |
| `0x24` | `ERR_CODE` | `CODE`[3:0], `ERR_PC`[25:16] |
| `0x28` | `CUR_PC` | `PC`[9:0] |
| `0x2C` | `CYCLE_CNT` | `CYCLES`[31:0] |

`DONE` and `ERROR` are the two interrupt sources; `CYCLE_CNT` gives the measured
throughput for the benchmarking the evaluation criteria ask for. Instruction memory is
mapped in a separate AXI-Lite region (see `06-top-level-architecture.md`).

## Loops and program length (direction: move loops into the controller)

**Problem.** Without any loop support, every pass of every dot product is an unrolled
instruction. A matrix product has `M × N` dot products of several instructions each, so a
modest 16×16 multiply is well over 1,000 instructions — beyond the 512 a single program
can hold (`PROG_LEN` is 9 bits) — and would have to be split into many programs, each
costing an ARM relaunch and an interrupt.

**Direction (proposal, not yet specified).** Keep the instruction set simple and let the
controller do the repetition, in the usual vector-processor way: a small hardware loop
engine with

- an **inner loop** over the vector length already held in `SET_VLENGTH`, so one `DOT`
  command runs all `ceil(N/PE_COUNT)` passes, clearing, accumulating and reducing on its
  own;
- an **outer loop** over rows (a row count with base-address increments), so one command
  covers a whole matrix-vector multiply;
- optionally a third level for matrix-matrix multiply, only if the demo needs it.

Keep it **generic** (nested counters with base and stride increments), not a separate
state machine per kernel: each special case is more RTL to verify in a 1.5-month schedule.
The instruction set remains the interface the specification asks to be defined; the
instructions simply become higher-level and configured through the `SET_*` registers. It
also lets the controller start the next tile's DMA while the current tile computes
(double buffering, `06-top-level-architecture.md`).

Until this is specified, programs are unrolled by the ARM-side code generator:
1024 addressable instructions (`START_PC` is 10 bits), comfortable for a single kernel at
`N ≤ 60` per tile, with larger work split into tiles/programs.

## Open items

1. **`DOT_RED` as one instruction vs. two.** A single multi-cycle instruction keeps
   programs short; the alternative is two explicit reduction-step instructions, which
   would remove the internal step counter but expose the microarchitecture to software.
2. **Scalar broadcast addressing.** Reserving local address 15 for `S0` costs one of 16
   slots and leaves `S1`–`S3` without a read path; the alternative is a dedicated
   scalar-select field or software replication of the scalar into memory.
3. **`SSTORE` source.** Assumed to be the `DOT_RED` result register; the diagram only shows `slot`.
4. **Zero-fill of the final load pass** is assumed to be done by the address-generation
   unit; the alternative is for the ARM to pad the data in DRAM.
5. **`SHIFT` and `PE_EXPORT`** are carried over from the diagram and depend on the
   application; define them when an application is chosen. A `SHIFT` between PEs'
   Result memories needs a PE-to-PE data path that the current array only provides for
   accumulators.
6. **Local memory depth.** 4-bit addresses give 16 slots per bank, which with 4 lanes is
   only 60 usable elements per vector. A BRAM is far deeper than 16 words, so the depth
   is cheap to grow: widen `A/B/R` (the payload has 15 reserved bits) and make the depth
   a parameter. This is the most likely field-width change once the memory model is
   settled. Deeper banks also mean fewer, larger DMA transfers (less start-up overhead)
   and leave room for the double-buffer split bit.
7. **Loop engine.** Decide how many loop levels the controller provides, what the loop
   registers are (reuse `SET_VLENGTH` for the inner count; an outer row count and
   base/stride increments), and which commands repeat. See "Loops and program length".
8. **Double buffering control.** Who flips the buffer-select bit at a tile boundary (the
   loop engine or an explicit instruction), and how a compute pass waits for its DMA to
   complete.
