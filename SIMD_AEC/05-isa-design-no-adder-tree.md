# ISA Design — Without Adder Tree (alternative)

## Status

**Superseded** by `05-isa-design-local-accumulate.md` (see
`04-pe-design-no-adder-tree.md` for how the active design descends from this one).
Paired with `04-pe-design-no-adder-tree.md`; kept for comparison.

## Final opcode set

| Opcode | Instruction | alu_op | accumulate (write-back mode) | write_en |
|---|---|---|---|---|
| `000` | NOP | — | — | 0 |
| `001` | HALT | — | — | 0 |
| `010` | ADD A B R | ADD | — | 1 |
| `011` | SUB A B R | SUB | — | 1 |
| `100` | MUL A B R | MUL | overwrite `acc_reg` | 1 |
| `101` | MAC A B R | MUL | **accumulate** onto `acc_reg` | 1 |

6 opcodes, 3-bit opcode field, 2 codes still reserved for future use. Every compute
instruction also carries `a_sel`, `b_sel` (see below), and three addresses: `Addr_A`
(into Data Memory A), `Addr_B` (into Data Memory B), `Addr_R` (into Result Memory).

## Two extra control fields: `a_sel` and `b_sel`

These were added after working through how MAC's accumulation, cross-PE reduction, and
the AXPY weight update actually source their operands (see `04-pe-design-no-adder-tree.md` for the
full derivation and the correction to an earlier, non-working description of MAC).

| Field | Bits | Values |
|---|---|---|
| `a_sel` | 1 | `0` = fresh Data Memory A, `1` = this PE's own `acc_reg` |
| `b_sel` | 2 | `00` = fresh Data Memory B, `01` = this PE's own `acc_reg`, `10` = neighbor `acc_reg` (reduction stage 1, distance-2), `11` = neighbor `acc_reg` (reduction stage 2, distance-1) |

For ordinary `ADD`/`SUB`/`MUL`/`MAC` on fresh data, both fields are `0`/`00` and can be
left at their default — they only matter for the two special instruction shapes below.

## Why `a_sel`/`b_sel` replace a separate reduction-unit control scheme

A reference SIMD implementation examined during this design process uses a similar
opcode → control-signal decode structure, but its dot-product support requires a
*separate, dedicated* reduction unit outside the PE array, driven by a 2-bit
accumulate-control field (shift / accumulate / clear) plus a 1-bit result-source mux
choosing between the PE array's own output and that second unit's buffer.

This design needs neither of those. `a_sel`/`b_sel` let the *existing* ALU read back
`acc_reg` values — its own or a neighbor's — instead of fresh memory, which is enough to
implement cross-PE reduction and AXPY as plain `ADD` instructions, with no second
arithmetic unit and no `r_select`-equivalent field: there is only ever one possible
result source, the PE's own `acc_reg`.

## No hardware loop counter

Instructions do not carry a vector-length or loop-count field. A single instruction
processes exactly one 4-wide SIMD chunk (one element per PE). Longer vector operations
are realized by the ARM-side code generator **unrolling** the loop directly into a
straight-line sequence of instructions written into instruction memory, rather than by
adding loop-control state machine hardware to the controller.

## Worked example 1 — 256-tap dot product (the LMS `y[n]` computation)

See `04-pe-design-no-adder-tree.md` §"Cross-PE reduction network" for the full instruction table.
Summary: 64 `MAC` instructions (one per 4-wide chunk of the 256 taps) + 2 `ADD`
reduction-stage instructions (fixed cost, independent of tap count) = **66
instructions, 1 scalar output**. The last reduction instruction sets `write_en=1` and
doubles as the store — no separate store instruction is issued.

## Worked example 2 — vector length not a multiple of 4 (padding convention)

For a vector operation on length `N` where `N mod 4 ≠ 0`, the code generator emits
`ceil(N/4)` instructions as usual, and the *tail* chunk is padded:

**Decision**: the code generator zero-fills the unused lanes of the final chunk in
both Data Memory A and Data Memory B before issuing the instruction (rather than
special-casing the hardware). For `ADD`/`SUB`, `0 op 0 = 0` in the unused lanes, so the
tail write to Result Memory is harmless — the caller simply never reads those trailing
addresses as meaningful data.

Example, `N = 10`, `PE_COUNT = 4`:

```
Chunk 0: elements 0,1,2,3    → 1 ADD instruction, all 4 lanes real data
Chunk 1: elements 4,5,6,7    → 1 ADD instruction, all 4 lanes real data
Chunk 2: elements 8,9,pad,pad → 1 ADD instruction, lanes 2 and 3 read zero-filled memory
```

Total: `ceil(10/4) = 3` instructions; the result's last word has 2 valid elements and 2
zero elements that are simply not read back by the caller.

## Worked example 3 — AXPY (LMS weight update), resolving the previous open item

Previously left open as a choice between a dedicated `AXPY` opcode or a `MUL`+`ADD`
decomposition through a temporary memory buffer. **Resolved**: decompose into `MUL`
then `ADD`, reusing the `b_sel = own acc_reg` path built for reduction — no new opcode,
no temporary buffer:

```
MUL   Addr_A = mu_e_base+j, Addr_B = x_base+j                      -- acc_reg <= (µ·e[n]) * x[n-i]
ADD   Addr_A = w_base+j,   a_sel=0, b_sel=01, write_en=1, Addr_R = w_base+j
                                                                     -- w_i[n+1] = w_i[n] + acc_reg, written in place
```

64 chunks × 2 instructions = 128 instructions per full weight-update pass over all 256
taps.

## `HALT` semantics

`NOP` advances the program counter and does nothing else — it is filler, not an
end-of-program marker (unlike a reference design that overloads `NOP` for this).
`HALT` is the explicit end-of-program instruction: on decode, it asserts a dedicated
`halt` control signal that (a) freezes the PC / stops further instruction fetch, and
(b) drives the completion interrupt line back to the PS (see `06-top-level-architecture.md`).
This must be wired as its own signal, not inferred implicitly from the opcode value —
without it, `HALT` is behaviorally identical to `NOP` and the interrupt never fires.

## Full coverage against the required operation table

| Spec-required operation | Opcode sequence |
|---|---|
| Scalar add / sub / mul | single `ADD` / `SUB` / `MUL`, length-1 address |
| Vector add / sub | `ADD` / `SUB`, elementwise, `ceil(N/4)` instructions with zero-padded tail |
| Vector scalar-mul / elementwise-mul | `MUL` (broadcast via memory replication for the scalar case) |
| Vector dot product | `MAC` sequence (one per PE's strided subset) + `log2(PE_COUNT)` register-only `ADD` reduction stages, the last of which also stores — see Worked example 1 |
| Vector cross product | **excluded** |
| Matrix add / sub / scalar-mul | `ADD` / `SUB` / `MUL` over the flattened matrix |
| Matrix-vector multiply | one dot-product sequence per output row |
| Matrix-matrix multiply | one matrix-vector-multiply per column of the second matrix (dot product nested two loops deep) |
| Transpose | no opcode — addressing pattern only, decided by the code generator |
| LMS weight update (AXPY, application-specific, not in the spec table) | `MUL` then `ADD` with `b_sel=01` — see Worked example 3 |

See `02-required-operations.md` for the full reasoning behind the spec-table mapping.

## Scaling note: instruction memory sizing

Because there is no hardware loop counter, every unrolled instruction must physically
fit in instruction memory before a run starts. For the target application (256-tap
AEC), a full dot product is 66 instructions and a full weight-update pass is 128 —
trivially small. This design explicitly does **not** commit to supporting arbitrarily
large one-shot matrix-matrix multiplies (which would unroll into instruction counts
that scale as `rows × cols × ceil(inner/4)` and could exceed any reasonably sized
instruction memory); that is consistent with the project's AEC-first scope decision in
`01-application-and-algorithm.md`, not an oversight.
