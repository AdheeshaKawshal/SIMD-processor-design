# 09 - Handling Vectors and Matrices Larger Than the Hardware Limit

ARM-side (software) view. The hardware can only work on a limited size at once (local buffers, tile size, number of
instructions). When the real problem is bigger, the ARM program splits it into pieces ("tiles") the hardware can handle,
runs them one after another, and combines the results.

Based on the current `main` branch (commit `794e7f7`). Companion docs: `07-instruction-generation.md`,
`08-memory-and-addresses-arm.md`.

---

## 1. Units used in this document

| Term | Meaning |
|---|---|
| element | one 16-bit value (Q1.15) = 2 bytes |
| word (SIMD side) | 64 bits = 8 bytes = 4 elements |
| ARM word | 32 bits (not used for SIMD data) |
| tile / block | a rectangular piece of a bigger matrix, small enough for the hardware |
| stride | distance in DDR between the start of one row and the start of the next, in 64-bit words |

Current hardware limits (from `main`):

- Three local buffers (input A, input B, output), each 1024 words deep = 8 KB = 4096 elements.
- A descriptor must satisfy `lbase + words <= 1024`, where `words = rows * ceil(cols / 4)`.
- Instruction memory holds 32 instructions.
- 16 descriptors (shared use between A, B and output pools; check exact split in `AGU.sv`).

---

## 2. Element-wise operations (add, sub, ...)

No real tiling is needed. Element `i` of the output depends only on element `i` of the inputs, and memory is contiguous.

- Treat the whole matrix as one flat vector.
- Cut it into chunks that fit a local buffer.
- The ARM loops over the chunks, moving the DDR addresses forward each time.
- Each chunk: load A chunk and B chunk, compute (VADD / VSUB / MADD / MSUB), store the result chunk.

---

## 3. Matrix multiplication

### 3.1 Block formula

Split each matrix into tiles. For a 16x16 matrix and a 4x4 tile, the matrix is a 4x4 grid of tiles.

```
C(I,J) = A(I,0)·B(0,J) + A(I,1)·B(1,J) + A(I,2)·B(2,J) + A(I,3)·B(3,J)
```

Tiles multiply like numbers. Each product `A(I,K)·B(K,J)` is one hardware multiply. The sum over K is done by
accumulating across tiles.

### 3.2 Where the accumulation happens

Two levels:

1. **Inside a tile (hardware):** the multiply sums over the tile's inner dimension using the wide accumulator
   (48-bit in the DSP) and narrows once at the end.
2. **Across tiles (software):** no accumulate instruction. The ARM keeps a running C tile in DDR and adds each new
   product to it with an ordinary MADD ("addition after addition").

### 3.3 Where the intermediate results live

The hardware rule is: compute sources A and B come from the input buffers, and the result goes to the output buffer.
So a result cannot feed the next add directly. Each accumulation step is:

```
product (output buffer) -> store to DDR -> reload into an input buffer
running C tile (DDR)    -> reload into the other input buffer
MADD -> result in output buffer -> store back to DDR (final location, using the stride)
```

The running sums are kept in DDR, so local memory only ever holds a few tiles. This is what makes the scheme scalable.

### 3.4 Finding a tile in DDR (stride)

A tile is not contiguous in DDR because its rows are one full matrix row apart.

- Tile start address: `base + (tile_row * T) * row_bytes + (tile_col * T) * 2`
- `SET_STRIDE` is set to the big matrix's row pitch in 64-bit words (for a 16x16 matrix: 16 elements = 4 words).
- The address generator then issues one DMA transaction per tile row at `ddr_base + r * stride` and packs the rows
  tightly in the local buffer at `lbase + r * cols_words`.
- Stores use the same stride logic, so a finished tile lands directly in its correct place in the big C matrix.
- `stride < cols_words` is rejected with error 4 (bounds/size).
- To move to another tile, only the DDR address changes; shape and stride stay.

Hardware stride is kept because it needs one tile load per instruction. Without it the ARM would need one load per tile
row (4x more instructions out of only 32 slots), or copy tiles into contiguous scratch arrays, or store matrices
pre-blocked in DDR.

### 3.5 Loop order

**Option 1 - finish one C tile at a time (K innermost):**

```
for I: for J: for K:  C(I,J) += A(I,K) * B(K,J)
```

Only one tile is in progress at a time. Each A and B tile is reloaded for every product.

**Option 2 - K outer (recommended):**

```
for K: for I: for J:  C(I,J) += A(I,K) * B(K,J)
```

All C tiles are in progress at once; the running sums live directly in the final C matrix in DDR.

| | Option 1 (K innermost) | Option 2 (K outer) |
|---|---|---|
| Multiplies (16x16, 4x4 tile) | 64 | 64 |
| Adds | 48 | 48 |
| C store/reload per add | yes | yes |
| A/B tile loads | 128 | 32 (tiles kept resident per pass) |
| Extra scratch | one tile | none |
| Final C available | tile by tile | only after the last pass |

In one K pass only the A tiles `A(0..3,K)` and B tiles `B(K,0..3)` are needed; they give all 16 products, so load them
once and reuse them. K outer does not reduce the C traffic, only the A/B loads. For small cases the two orders are
equivalent; K outer scales better.

Initialization: either zero the result matrix first, or let the K = 0 pass store its product directly with no add
(saves one add per tile).

### 3.6 Tile size is a parameter

A real implementation will use a tile bigger than 4x4. Keep the tile sizes as named constants and let the planner read
them, so a hardware change only changes a constant.

| Tile (elements) | Words per tile |
|---|---|
| 4x4 | 4 |
| 8x8 | 16 |
| 16x16 | 64 |
| 32x32 | 256 |
| 64x64 | 1024 (whole buffer) |

Bigger tiles mean fewer K steps (K / tile), less software accumulation, less rounding error and more reuse. The limits
are local memory (1024 words per buffer, several tiles resident at once) and the multiplier array (220 DSP slices on the
Z7-20). If the matrix fits in one hardware tile there is no tiling at all.

### 3.7 Edge tiles and padding

When a dimension is not a multiple of the tile size, the last tiles are smaller. `SET_SHAPE` can describe the smaller
tile directly, and the hardware masks partially used lanes (padding lanes are written 0), so no extra padding in memory
is needed. If padding is needed for any reason, pad with zeros: they do not change the sums.

### 3.8 The 32-instruction limit

Do not put every tile step in instruction memory at once.

- **Reuse one small program** (load A tile, load B tile, multiply, accumulate, store). The ARM rewrites only the DDR
  address instructions between runs and starts it again.
- **Batch several tile steps** per program to reduce the number of start/wait cycles.

---

## 4. Precision of the across-tile accumulation

- Each tile product is narrowed to 16 bits before it goes to DDR. Each narrowing adds a rounding error, and the errors
  add up over the K steps.
- The DPU currently wraps around on overflow, so adding partial sums can give a large wrong value.

Options:

| Fix | Effect |
|---|---|
| Saturating add | overflow clips instead of wrapping (minimum needed) |
| Scale each partial down (for example by the number of K steps) | no overflow, loses some low bits |
| Store partials at 32 bits (two words each) | full precision, double the memory traffic |

Using larger tiles (fewer software additions) reduces the problem.

---

## 5. Software structure

| Part | Job |
|---|---|
| Planner | decides the tile order (K outer), tile addresses, how many tiles fit resident, edge shapes |
| Generator | builds the instruction words for one tile step (descriptor setup, loads, multiply, MADD, store) |
| Driver | writes the instructions to instruction memory, starts, waits, checks the status and error registers |

All three are plain C on the ARM. Generation and loading stay separate. Before each START, flush the data cache for
buffers the PL reads; after DONE, invalidate before the ARM reads results; do not touch buffers while the PL runs.

---

## 6. What the hardware can and cannot do today

Available:

- Strided tile loads and stores, `SET_LBASE` placement, descriptor footprints, overlap protection.
- VADD, VSUB, MADD, MSUB (lane-wise, 4 x 16-bit lanes, wrap-around).

Missing for this plan:

- **A tile multiply instruction** (two tiles in, one tile out, internal wide accumulation, programmable narrowing).
- **Saturating add** (or another overflow policy).
- Possibly more descriptors, or a clear split of descriptors between the A, B and output pools.

Everything else in the plan (strided tiles, element-wise adds, store back) is already supported.

---

## 7. Open points

- Tile size the hardware should support (depends on DSP count, buffer depth and target workloads: AEC filters, CNN layers).
- Multiply instruction format and how the narrowing shift/round/saturate is set.
- Overflow policy for the software accumulation (saturating add, scaling or 32-bit partials).
- Descriptor budget for keeping A and B tiles resident across a K pass.
- Updating docs 07 and 08 to match `main` (stride, `lbase`, 1024-word buffers, 3-operand compute form).
