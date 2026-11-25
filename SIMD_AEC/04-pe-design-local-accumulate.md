# PE and PE-Array Design — 4 PEs, Local Accumulation, Reduction Through the PEs (current default)

## Status

**This is the currently active PE/array decision.** It supersedes
`04-pe-design-with-adder-tree.md` and `04-pe-design-no-adder-tree.md`, which are kept
for comparison only. It is drawn in `images/PE_Architecture.png` and
`images/PE_Array_Architecture.png` (the array image shows two groups of 4 PEs; the
current design is **one** group, `PE_COUNT = 4`).

## Why 4 PEs

The default is `PE_COUNT = 4` because the data path from DDR sets the speed, not the
number of multipliers. One AXI-HP port is 64 bits wide, i.e. 4 Q1.15 elements per PL
clock cycle at peak (about 3 sustained), and each operand (A and B) arrives on its own
port. Four PEs consume exactly 4 elements of each operand per cycle, matching one port
each. With 8 PEs a streamed kernel (dot product, element-wise operation, matrix-vector
multiply) still moves 3 MACs per cycle, because the memory cannot supply more — the
extra PEs would sit about half idle while costing a third reduction step and more
routing and verification. Eight PEs only pay off when data is reused from the local banks
(blocked matrix multiply) or when both input ports feed one operand. `PE_COUNT` remains a
**parameter** (power of two, ≤ 16 because `SET_MASK` carries 16 mask bits) so throughput
at 2, 4 and 8 PEs can be measured and reported; 4 is the reference configuration. See
`06-top-level-architecture.md` for the bandwidth figures.

Numbering note: this document numbers PEs `PE0`–`PE3` (as the RTL will). In design
discussion the same PEs were called 1st–4th.

## The decision in one paragraph

The array has `PE_COUNT = 4` identical PEs. During a dot product **every PE accumulates
its own strided share of the products in its own accumulator register, and nothing
crosses between PEs**. Only once, at the very end, the 4 partial sums are combined by the
PEs' own ALUs over fixed PE-to-PE wires in a 2-step binary tree (`log2(4)`). There is no
adder tree, no separate reduction unit, and no per-element reduction traffic.

## Governing philosophy (unchanged)

The PE stays "just a simple ALU with an accumulator". Anything above that — sequencing,
matrix decomposition, tiling of long vectors — lives in the program and the controller.
The only array-level hardware beyond the PEs is a few fixed wires and one mux that make
the final reduction possible.

## PE datapath

```
           Ext in ─────┐      IN A (from bank A)            IN B (from bank B)
                       │            │                              │
   accumulator ──┐     ▼            ▼                              ▼
                 └──▶ [ mux A ]◀─ sel A                     [ mux B ]◀─ sel B ◀── accumulator
                          │                                        │
                       ┌──┴──┐                                  ┌──┴──┐
                       │ IN A│  (register)                      │ IN B│  (register)
                       └──┬──┘                                  └──┬──┘
                          └─────────────┐        ┌─────────────────┘
                                        ▼        ▼
                              Operation sel ──▶ ALU (ADD / SUB / MUL)
                                                 │
                                        ┌────────┴────────┐
                                        │   Accumulator   │ ◀── overwrite / accumulate
                                        │    (48-bit)     │
                                        └───┬─────────┬───┘
                                            │         │
                                        Ext out     OUTPUT (→ Result memory)
```

- **`mux A`** (`sel_a`, 2 bits): `IN A` (fresh operand from bank A), `Ext in` (another
  PE's accumulator — used only by the reduction), or this PE's own accumulator.
- **`mux B`** (`sel_b`, 1 bit): `IN B` (fresh operand from bank B) or this PE's own
  accumulator.
- **`IN A` / `IN B` registers**: pipeline registers between the muxes and the ALU.
- **ALU**: one generic unit, `alu_op ∈ {ADD, SUB, MUL}`.
- **Accumulator**: one 48-bit register. It is the single place a PE keeps running state,
  and it is reused for three jobs: the dot-product running sum, the source of the
  reduction (`Ext out`), and a feedback operand (`sel_a/sel_b = accumulator`).
- **`Ext out`** is always the accumulator. **`Ext in`** is selected by the array-level
  wiring described below. **`OUTPUT`** carries the (narrowed) accumulator to Result
  memory when an instruction writes back.

### Accumulator write-back mode (carried by the opcode)

| Mode | Effect | Used by |
|---|---|---|
| overwrite | `acc <= alu_result` | `ADD`, `SUB`, `MUL`, `DOT_CLR`, reduction steps' first load |
| accumulate | `acc <= acc + IN_A * IN_B` | `DOT_ACC` |

The accumulate mode is a **write-back mode, not an input-mux choice**: during `DOT_ACC`
both `IN A` and `IN B` hold fresh memory operands and the old accumulator is added to the
product inside the ALU. (Routing the old accumulator through `mux B` would multiply by it
instead — this was the error corrected in `04-pe-design-no-adder-tree.md`.) In RTL,
`acc <= acc + a*b;` maps onto a single DSP48E1 multiply-accumulate (see
`03-numeric-format.md`).

The `sel_a/sel_b = accumulator` and `Ext in` paths exist for **plain `ADD`/`SUB`
instructions** that need an accumulator as an operand — the reduction steps below, and
the second half of a fused weight update (`05-isa-design-local-accumulate.md`).

### Datapath widths

| Element | Width | Notes |
|---|---|---|
| Memory operands (banks A/B, Result) | 16-bit | Q1.15 |
| `IN A` / `IN B` registers | 48-bit | memory operands are sign-extended in; the `Ext in` path needs the full 48 bits |
| `MUL` operands | low 16 bits | `MUL` uses only the sign-extended 16-bit operand values, so the multiplier stays 16×16 |
| Product | 32-bit | Q1.15 × Q1.15 = Q2.30 |
| Accumulator, `Ext out`, `Ext in` | 48-bit | see `03-numeric-format.md` for the guard-bit budget |
| One operand vector across the array | 4 × 16 = 64-bit | exactly one AXI-HP beat; one bank word |

## Array organisation

```
  [cascade mux] ──▶ mux0 ─▶ PE0   PE1   PE2   PE3
```

Every instruction is broadcast to all PEs; a 16-bit **active-PE mask** (`SET_MASK`, only
the low `PE_COUNT` bits used) gates which PEs apply an instruction. A masked-off PE
decodes the instruction and discards the result.

## The reduction network

### The rule

Reduction takes `log2(PE_COUNT)` steps. In step `s` (`s = 1, 2`), every PE whose index
is a multiple of `2^s` receives the accumulator of PE `i + 2^(s-1)` over `Ext in` and
performs `acc <= acc + ext_in`. Every other PE is masked off for that step.

| Step | Transfers (sender → receiver) | Receivers add | Partial sums afterwards |
|---|---|---|---|
| 1 | PE1→PE0, PE3→PE2 | PE0, PE2 | pairs: {0,1} {2,3} |
| 2 | PE2→PE0 | PE0 | all 4, in PE0's accumulator |

PE0's accumulator is then the dot-product result and leaves on its `Ext out`.

Toy example, partial sums `[3, 7, 2, 5]`:

```
Start:   PE0=3   PE1=7   PE2=2   PE3=5
Step 1:  PE0=10          PE2=7
Step 2:  PE0=17          → answer, in PE0's accumulator
```

### Wiring and muxes

A binary tree over `P` leaves has `P − 1` edges, so the array needs exactly `P − 1` fixed
wires (3 for `P = 4`), each from one PE's `Ext out` to one receiver's `Ext in` input:

| Receiver | `Ext in` sources | Needs a mux? |
|---|---|---|
| PE0 | PE1 (step 1), PE2 (step 2), cascade port (see below) | **yes** — 3-way |
| PE2 | PE3 (step 1) | no, fixed wire |
| PE1, PE3 | none | `Ext in` unused in reduction |

So the whole array needs one mux, in front of PE0, controlled by the step counter of the
reduction sequencer (next section), not by a per-instruction field. The number of mux
inputs a PE needs is one more than the number of trailing zeros in its index, so for
larger `PE_COUNT` only the power-of-two-indexed PEs gain inputs; for `PE_COUNT = 8` a
second mux would appear at PE4 (2-way) and PE0's grows to 4-way.

### Sequencing and latency

The two steps are not two program instructions. A single instruction (`DOT_RED`,
`05-isa-design-local-accumulate.md`) makes the SIMD controller run a small internal
step counter, driving the PE0 mux, the receiver mask and `sel_a = Ext in`,
`sel_b = accumulator`, `alu_op = ADD` for each step, and stalling instruction fetch until
it finishes.

Because `IN A` is a register, one step costs two cycles: the sender's accumulator is
captured into `IN A` (and the receiver's own into `IN B`), then the ALU adds and the
result lands in the accumulator. The steps are data-dependent, so they cannot overlap.
Expected cost of `DOT_RED` is therefore **about 4 cycles plus the write-back cycle**, a
fixed cost paid once per dot product whatever the vector length. The exact figure is set
by the final pipeline depth in RTL (see open items).

### Why a tree over a serial chain

A chain (PE3→PE2→PE1→PE0) needs no mux beyond the fixed neighbour wires, but costs
`P − 1 = 3` dependent steps instead of 2. At `P = 4` the difference is one step
(two cycles), so the chain is a legitimate simplification to consider; the tree is kept
as the default because it costs a single 3-way mux and its advantage grows by one step
per doubling of `PE_COUNT` (7 vs. 3 at `P = 8`), which matches the scalability criterion.

### Extending to more than one array (cascade)

PE0's mux has one extra input, the **cascade port**, fed from an outer mux that selects
"which PE array" the extra operand comes from (`PE_Array_Architecture.png`, "Other PEs"
input). This lets several arrays be combined: each array first reduces internally, then
the array results are added through PE0's cascade input. The baseline design is a single
array; the port is kept so that scaling up does not change the PE.

## Why local accumulation is the right trade here

| Property | Consequence |
|---|---|
| No cross-PE traffic while accumulating | Each `DOT_ACC` is one cycle per `PE_COUNT` products; throughput is `PE_COUNT` MACs/cycle while the data path can supply it |
| Reduction cost is fixed | `log2(P)` steps once per dot product, independent of vector length (vs. every pass for an adder tree that writes Result memory each cycle) |
| No extra arithmetic hardware | Reuses the PE ALU and the 48-bit accumulator |
| Accumulators persist across loads | A vector longer than the local banks can be streamed through in tiles: `DOT_CLR` on the first tile, `VLOAD` the next tile, `DOT_ACC` again, and one `DOT_RED` at the end. Loads never touch the accumulators |
| Masked lanes must not pollute the sum | `DOT_CLR` clears **every** accumulator (an inactive lane is set to 0, not left stale), and the load zero-fills unused lanes of a final short pass, so `DOT_RED` can always sum all `PE_COUNT` lanes |

## Register/control summary

| Signal | Width | Source | Meaning |
|---|---|---|---|
| `alu_op` | 2 | decoder | ADD / SUB / MUL |
| `acc_mode` | 1 | decoder | overwrite vs. accumulate |
| `sel_a` | 2 | decoder / reduction sequencer | `IN A` / `Ext in` / accumulator |
| `sel_b` | 1 | decoder / reduction sequencer | `IN B` / accumulator |
| `pe_en[i]` | 1 per PE | `SET_MASK`, or the reduction sequencer during `DOT_RED` | apply or discard |
| `ext_sel` (PE0 mux) | 2 | reduction sequencer | PE1 / PE2 / cascade |

## Open items

1. **Reduction pipeline depth.** The 2-cycles-per-step figure assumes `IN A` is a plain
   register and the ALU result is written straight to the accumulator. If the DSP48E1
   is run with its input/multiplier/output registers enabled for timing, the step latency
   grows; fix it once the timing target is chosen.
2. **Narrowing policy.** Writing a 48-bit accumulator to a 16-bit Result-memory word
   (truncate / round / saturate) is still undecided — see `03-numeric-format.md`.
3. **Timing of the PE0 path.** PE0's `Ext in` mux plus `mux A` is the longest added
   path; check it in static timing before adding more cascade inputs.
4. **Measure the PE-count trade-off.** Build with `PE_COUNT` = 2, 4, 8 and report
   throughput for streaming kernels vs. reuse-heavy kernels against the measured DMA
   rate.
