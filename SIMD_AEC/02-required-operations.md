# Required Operations

## Scope statement (required)

This system supports the full operation table required by the project specification
**except cross product**. All matrix-level operations (add, subtract, scalar
multiplication, matrix-vector multiplication, matrix-matrix multiplication, transpose)
are realised as **compiler/code-generator-produced sequences of native vector
operations** — never as dedicated hardware. Cross product is excluded entirely: no
opcode, no software routine, no hardware support; its added complexity is not justified
within the project's scope.

## The primitive operations

Every required operation reduces to these hardware primitives
(`05-isa-design-local-accumulate.md`):

- **Elementwise**: `ADD`, `SUB`, `MUL` across the 4 lanes, one cycle per 4 elements.
- **Per-lane accumulate**: `DOT_CLR` / `DOT_ACC` (`acc = A*B` / `acc += A*B`), no
  cross-lane traffic.
- **Cross-lane reduction**: `DOT_RED`, a 2-step tree over fixed PE-to-PE wires
  (`04-pe-design-local-accumulate.md`).
- **Data movement**: `VLOAD`/`VSTORE` (vectors), `SLOAD`/`SSTORE` (scalars), with
  base/stride/length set by `SET_V*` instructions.
- **Scalar broadcast**: the scalar register read at `SCALAR_ADDR`.

## Mapping the full spec table to this design

`P = PE_COUNT = 4`.

| Spec-required operation | How it is realised |
|---|---|
| Scalar add / sub / mul | `ADD` / `SUB` / `MUL` with `SET_MASK 0x0001` (single active lane), or a length-1 vector |
| Vector add / sub | `ADD` / `SUB`, elementwise, `ceil(N/P)` instructions; the load zero-fills the unused lanes of the last pass |
| Vector scalar-multiply | `MUL` with one operand at `SCALAR_ADDR`: the scalar register is broadcast to all lanes by the data fetch unit, so no per-lane copy of the scalar is stored |
| Vector element-wise multiply | `MUL` with both operands genuine per-lane vectors |
| Vector dot product | `DOT_CLR`, then `ceil(N/P) − 1` × `DOT_ACC`, then one `DOT_RED`. Each PE accumulates elements `k ≡ i (mod P)` locally; `DOT_RED` sums the 4 partials in 2 steps. Fixed reduction cost (~5 cycles), independent of `N` |
| Vector cross product | **excluded** — no opcode, no software routine |
| Matrix add / sub / scalar-multiply | `ADD` / `SUB` / `MUL` over the matrix treated as one flattened (row-major) vector |
| Matrix-vector multiply | One dot-product sequence **per output row**, `result[row] = dot(matrix_row, vector)`: advance `SET_VBASE` by a row, `VLOAD_PAIR`, `DOT_CLR/ACC`, `DOT_RED`, `SSTORE` the scalar |
| Matrix-matrix multiply | `C[i,j] = dot(row i of A, row j of Bᵀ)`: the ARM transposes B once in software, then every element of C is a dot product of two **contiguous rows**, one streamed by the Input A DMA and one by the Input B DMA — see "Matrix multiply and the column-access problem" |
| Transpose | **No opcode, no extra hardware.** `SET_VSTRIDE = row_width × element size` makes `VLOAD`/`VSTORE` walk memory by column instead of by row — a pure addressing decision. Matrix multiply does not rely on it (see below), but the processor keeps the capability so transpose is a supported operation of the processor itself |

## Why this is a clean justification, not a workaround

Every matrix-level requirement collapses onto the same two primitives: the per-lane
multiply-accumulate and the once-per-result reduction. Matrix-matrix multiply → matrix-
vector multiply → dot product. The "matrix layer" of the specification therefore rests
on hardware that exists anyway, plus address-generation choices made in software and in
the AGU's stride register.

## Matrix multiply and the column-access problem

DDR holds matrices row by row. A row is one contiguous block and streams at the full DMA
rate; a column is scattered, one element per row. Reading it with a stride costs a whole
DDR burst (32 bytes) per 2-byte element. A row-times-column dot product therefore cannot
use the DMA efficiently unless the column is made contiguous first.

Options considered:

| Option | Idea | Verdict |
|---|---|---|
| Dedicated transpose hardware | a buffer that reorders tiles | rejected: extra hardware for something the address generator already does |
| Strided reads in the AGU | `SET_VSTRIDE` walks a column | kept for the transpose operation and as a fallback; too slow to be the matmul path |
| Software transpose | ARM writes Bᵀ to DDR once; matmul is then row · row | **chosen for the first version** |
| Tiling | work on blocks that fit the banks | **required regardless** — the banks are finite — but it does not remove the column problem by itself |
| Row-scaling form | `C[i,:] = Σₖ A[i,k]·B[k,:]`, reading only rows of B and one scalar of A at a time, accumulating in the PEs with no reduction | deferred (see below) |

**Chosen flow.** The ARM prepares A and Bᵀ in DDR and flushes the data cache (HP ports are
not coherent). For each C element one row of A goes in through Input A DMA into bank A and
one row of Bᵀ through Input B DMA into bank B, the PEs accumulate locally, `DOT_RED`
produces the scalar, and the output DMA writes C in row-major order. Matrix-vector
multiply needs no transpose at all (rows of A against a vector).

**Known problems with this method** (carried as design risks, not hidden):

1. *DDR bandwidth.* Each step needs a fresh element of both operands per lane. With no
   reuse the array is DMA-bound, which is why `PE_COUNT = 4`.
2. *Program length.* `M × N` dot products unrolled exceed the instruction memory quickly;
   this is the reason for moving loops into the controller
   (`05-isa-design-local-accumulate.md`, "Loops and program length").
3. *Reduction on every output element.* The fixed `DOT_RED` cost (~5 cycles, one PE
   working) dominates for short rows; hiding it behind the next load, or a second
   accumulator per PE so one result reduces while the next accumulates, is a later
   optimisation.
4. *Scalar outputs.* Each dot product yields one number, so the output DMA sees many tiny
   writes unless results are gathered before `SSTORE`/`VSTORE`.
5. *Tiling complexity.* Row length above the bank capacity, edge blocks that are not a
   multiple of `PE_COUNT` (padding waste), and the choice of which operand stays resident
   in the banks all live in the code generator.
6. *Software transpose cost.* It uses ARM time and an extra copy of B in DDR, and is
   about as costly as the multiply itself for small sizes if B changes every time. It is
   worthwhile when B is reused. It is also software, not the processor, which is why
   strided transpose stays in the hardware.

**Deferred alternative: row-scaling form.** It needs only contiguous rows, uses all lanes
every step, and needs no per-element reduction (removing problems 3, 4 and 6). It requires
two small pieces of hardware the design does not have yet: a lane-broadcast operand
(one element from a chosen lane and slot driven to all lanes) and a write-back of the
per-lane accumulators to Result memory. Revisit if matrix multiply becomes the headline
demo or software transpose proves too costly.

## Scale and capacity

- Each PE has 16-slot local banks, so a vector resident in a bank holds at most 15 × 4 =
  60 elements (`SCALAR_ADDR` takes one slot; the slot count is cheap to grow, see the ISA
  document's open items). Longer vectors are processed in **tiles**:
  the PEs' accumulators persist across `VLOAD`s, so a long dot product is one `DOT_CLR`,
  alternating `VLOAD_PAIR` / `DOT_ACC…`, and a single `DOT_RED` at the end. Matrices are
  tiled the same way by the code generator.
- Loops: the direction is for the controller to run the inner (vector-length) and outer
  (row) loops so programs stay short; until that is specified each tile's sequence is
  unrolled by the ARM-side code generator (10-bit PCs, 1024 instructions). See
  `05-isa-design-local-accumulate.md`. The design does not promise to hold an arbitrarily
  large one-shot matrix-matrix multiply in instruction memory; that is a scope decision,
  not an oversight.
- The number of instructions for a length-`N` dot product is `ceil(N/4) + 1`, versus
  `ceil(N/4) + 2` for the previous 4-PE feedback design, plus a fixed ~5-cycle reduction
  paid once per dot product. The lane count is 4 because the DMA path delivers 4
  elements per cycle per operand; see `04-pe-design-local-accumulate.md`.

## Application-specific operations (not in the spec table)

For the LMS demonstration application only: `WUPD` (fused weight update, runs as two
internal steps on the existing PE) and `SHIFT` (delay-line advance). They are optional
extras and do not affect the requirement mapping above. See
`01-application-and-algorithm.md` for the algorithm.
