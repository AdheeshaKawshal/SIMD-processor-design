# Processing Element (PE) Design — Without Adder Tree (alternative)

## Status

**Superseded, but it is the ancestor of the active design.** The current default,
`04-pe-design-local-accumulate.md`, also has no adder tree and reduces through the
PEs' own ALUs, but with 8 PEs, accumulation kept purely local, reduction done once at the
end in a 3-step tree over fixed wires, and no `a_sel`/`b_sel` feedback fields. This
document describes the earlier 4-PE form, where the reduction was ordinary `ADD`
instructions and the weight update reused the same feedback muxes. Kept for comparison.

## Governing philosophy

The PE is deliberately kept minimal: it is "just a simple ALU," with essentially all
complexity — sequencing, reduction, matrix decomposition, double-talk detection — pushed
into software (the ARM-side code generator and sequencer). Every feature added to the
PE was added only because software could not reasonably substitute for it; nothing was
added "because a real processor would have it."

## Final PE datapath

```
   Data Mem A ──┐                              ┌── Data Mem B
                │                              │
             a_sel MUX                      b_sel MUX
          (fresh / own acc)      (fresh / own acc / neighbor acc)
                │                              │
              IN A ─────────────┬──────────  IN B
                                 │
                               ALU  ◀── alu_op (ADD / SUB / MUL)
                                 │
                          ┌──────┴──────┐
                          │  acc_reg    │  ◀── accumulate flag (MUL only)
                          │  (48-bit)   │
                          └──────┬──────┘
                                 │
                    ┌────────────┼────────────┐
                    ▼            ▼            ▼
              write_en?     fed to A-mux   fed to neighbor
              (→ Result Mem) of THIS PE     PE's b_sel MUX
              (next cycle)   (next cycle)   (next cycle)
```

- **`acc_reg`**: one 48-bit register per PE. It always latches the ALU's output every
  cycle. This single register is reused for three different jobs — MAC accumulation,
  the operand source for cross-PE reduction, and the operand source for AXPY — instead
  of adding a separate register for each.
- **`a_sel`** (1 bit): selects IN A from either Data Memory A (fresh) or this PE's own
  `acc_reg` (feedback).
- **`b_sel`** (2 bits): selects IN B from Data Memory B (fresh), this PE's own `acc_reg`
  (self-feedback), or a **neighbor** PE's `acc_reg`, routed in over a fixed wire (see
  "Cross-PE reduction network" below).
- **ALU**: one generic arithmetic unit, `alu_op ∈ {ADD, SUB, MUL}`.
- **Accumulate flag** (carried by the opcode, not a separate field — see
  `05-isa-design-no-adder-tree.md`): when set and `alu_op = MUL`, the ALU performs
  `acc_reg <= acc_reg + IN_A * IN_B` instead of `acc_reg <= IN_A * IN_B`. This maps
  directly onto a Xilinx DSP48E1 slice's native multiply-accumulate mode (see
  `03-numeric-format.md`) — it is not a second arithmetic unit, just a different
  write-back mode of the same multiplier/adder hardware already present in one DSP48E1.

## Correction from an earlier draft

An earlier version of this document described MAC's accumulation as simply "the
feedback mux selects the PE's own previous output as IN B, and the ALU adds this
cycle's product to it." That description does not actually work: multiplying `IN_A` by
`IN_B` when `IN_B` already holds the *old accumulator value* computes
`IN_A * acc_reg_old`, not `IN_A * IN_B_fresh + acc_reg_old` — the two fresh operands
needed for the multiply and the running sum cannot both occupy `IN_B` in the same
cycle.

**The fix**: MAC's accumulation is a *write-back mode* on `acc_reg`, not an input-mux
choice. Both `IN_A` and `IN_B` stay fresh from Data Memory A/B during a MAC, exactly
like a plain `MUL`; the only difference is whether the result overwrites `acc_reg` or
adds onto it. The `a_sel`/`b_sel` feedback muxes exist for a *different* purpose:
routing accumulator values (this PE's own, or a neighbor's) back into the ALU for
**cross-PE reduction** and **AXPY**, both of which are plain `ADD`s once the muxes give
the ALU access to `acc_reg` values on both sides. Splitting these into two distinct
mechanisms (write-back mode for MAC, input muxing for everything else) is what makes
both actually implementable with a single 2-input ALU.

## Cross-PE reduction network

Once all `PE_COUNT` PEs finish their own strided MAC accumulation, their partial sums
must be combined into one scalar — this reduction is done with the PEs' own ALUs, with
**no dedicated adder-tree unit**, by wiring each PE's `acc_reg` output to specific other
PEs' `b_sel` (and `a_sel`) muxes. For `PE_COUNT = 4` this is a 2-stage butterfly network,
fixed and hardwired (not a general crossbar):

```
Stage 1 (distance-2 pairing):   PE0.acc <= PE0.acc + PE2.acc
                                 PE1.acc <= PE1.acc + PE3.acc
Stage 2 (distance-1 pairing):   PE0.acc <= PE0.acc + PE1.acc
                                 └─ final sum now sits in PE0's acc_reg
```

Each stage is one ordinary `ADD` instruction, broadcast to all 4 PEs simultaneously
(same control signals to every lane, consistent with everything else being SIMD):
`a_sel = 1` (own `acc_reg`), `b_sel` selects the fixed neighbor wire for that stage.
`write_en = 0` for stage 1; `write_en = 1` and `Addr_R = <result address>` for stage 2,
so the second reduction instruction doubles as the store — no separate store
instruction is needed. The other 3 lanes still physically write their (meaningless)
values into the other 3 slots of that same Result-Memory word; the code generator and
ARM-side read-back logic simply know only slot 0 is the real answer.

**Worked example — 256-tap LMS dot product (`y[n] = Σ w_i · x[n-i]`), PE_COUNT = 4:**

| Step | Instructions | What happens |
|---|---|---|
| Accumulate | 64 × `MAC` (`Addr_A = w_base+j`, `Addr_B = x_base+j`, `j = 0..63`) | PE0 sums taps {0,4,8,...,252}, PE1 sums {1,5,...,253}, PE2 sums {2,6,...,254}, PE3 sums {3,7,...,255} — each into its own `acc_reg`, nothing written to memory (`write_en = 0`) |
| Reduce, stage 1 | 1 × `ADD`, `a_sel=1`, `b_sel=`neighbor(dist-2) | PE0.acc += PE2.acc, PE1.acc += PE3.acc |
| Reduce, stage 2 + store | 1 × `ADD`, `a_sel=1`, `b_sel=`neighbor(dist-1), `write_en=1`, `Addr_R=y_addr` | PE0.acc += PE1.acc, then the whole word (PE0's `y[n]` in slot 0) is written to Result Memory |

**Total: 66 instructions, 1 scalar output**, and critically, this 66-instruction
sequence never touches Data Memory or Result Memory except for the initial 64 fresh
reads and the single final write — the entire reduction happens register-to-register
inside the PE array in exactly 2 extra cycles, regardless of how many taps the filter
has (the reduction cost is always `log2(PE_COUNT)` instructions, not something that
grows with the vector length).

**Toy example — reducing 4 already-computed partial sums `[3, 7, 2, 5]`:**

```
Start:   PE0=3   PE1=7   PE2=2   PE3=5
Stage 1: PE0=3+2=5   PE1=7+5=12   (PE2, PE3 unchanged, ignored from here on)
Stage 2: PE0=5+12=17                → this is the answer, sitting in PE0.acc_reg
```

## Resolving the AXPY open item (no new opcode needed)

An earlier draft of `05-isa-design-no-adder-tree.md` left the LMS weight update
(`w_i[n+1] = w_i[n] + µ·e[n]·x[n-i]`) as an open decision between adding a dedicated
`AXPY` opcode or decomposing it into `MUL` then `ADD` through a temporary memory buffer.

**Decision: decompose into `MUL` then `ADD`, but using the *same* `acc_reg` feedback
mechanism built for reduction — not a round-trip through a temporary memory buffer.**
No new opcode and no new hardware are needed:

```
Step 1 (MUL, fresh):        acc_reg <= (µ·e[n]) * x[n-i]      -- both operands fresh from memory
Step 2 (ADD, b_sel = self):  result  <= w_i[n] + acc_reg        -- a_sel=0 (fresh w_i), b_sel=01 (own acc_reg)
                                                                    write_en=1, Addr_R = w_i address (in place)
```

This reuses exactly the `b_sel = own acc_reg` path already required for reduction —
the *same* piece of hardware serves MAC's cross-PE reduction and the AXPY weight
update. This closes the open item: 2 instructions per 4-wide chunk of the filter (128
instructions for all 256 taps), no temporary buffer, no new opcode, no new control
field beyond `a_sel`/`b_sel` which reduction already needed.

## Why there is no separate multiplier/adder pair

A single ALU that performs `ADD`, `SUB`, or `MUL` based on `alu_op` already provides a
bypass for pure addition/subtraction for free (it simply never invokes multiplication
for those opcodes). The MAC write-back mode described above adds no second arithmetic
unit either — `acc_reg <= acc_reg + a*b` is exactly the DSP48E1's native
multiply-accumulate function, already present in the one DSP slice that also serves
plain `MUL`. The final design converged on one ALU per PE, period.

## Handling scalar operands (broadcast)

Some operations (scalar multiply, vector scalar-multiply, matrix scalar-multiply, and
the `µ·e[n]` scalar factor in AXPY) need one operand to be a single value applied
identically across all 4 PE lanes, but the datapath only has per-lane vector buses
(Vector A, Vector B) — no separate broadcast bus. Rather than adding broadcast hardware
(a wider mux and a scalar register), this is handled entirely in software: the code
generator writes the same scalar value into all 4 consecutive words of the relevant
memory before issuing the instruction, so the existing per-lane fetch path reads
identical values on every lane with zero new hardware.

## Register and datapath widths

| Element | Width | Notes |
|---|---|---|
| IN A, IN B (external memory side) | 16-bit | Q1.15, matches memory width |
| `a_sel` | 1 bit | fresh Data Mem A vs. own `acc_reg` |
| `b_sel` | 2 bits | fresh Data Mem B / own `acc_reg` / neighbor `acc_reg` (2 fixed wires, one per reduction stage) |
| ALU internal datapath, `acc_reg` | 48-bit | sized for widened multiply product + accumulation guard bits (see `03-numeric-format.md`) |

16-bit values are sign-extended to 48 bits entering the ALU; 48-bit results are
narrowed back to 16-bit Q1.15 only when written out to Result Memory — reduction and
AXPY intermediate steps stay at full 48-bit precision in `acc_reg` throughout.
