# SIMD Processor ISA: Descriptors, Load/Store and Compute

32-bit instructions. `opcode[31:27]`, then fields from bit 26 downward.

## Opcode space (one shared 5-bit space)

| Range | Class |
|---|---|
| `00000`–`01101` | Compute (`00000` VADD, `00001` VSUB, `00010` MADD, `00011` MSUB, `00100` MMUL, `00101` VMUL (`VMUL.S` with bit 11), `00110` VDOT, `00111` MTRANS implemented) |
| `10000`–`10110` | Descriptor config (`10000` `10001` `10010` `10011` `10100` implemented) |
| `11000`–`11101` | Load / store |
| `11110` | Control: `JUMP` |
| `01110`–`01111`, `10111`, `11111` | Free |

## Data model

- An element is 16 bits. A BRAM word is 64 bits = **4 elements** (four independent lanes in the DPU).
- A vector or matrix is `rows x cols` elements, stored row-major. Each row is padded up to whole words, so a row takes `cols_words = ceil(cols / 4)` words and the whole object takes
  `words = rows * cols_words` BRAM words (its **footprint**). The same padded layout is used in DRAM: row `r` starts at word `r * cols_words`. A vector is a matrix with `rows = 1`.
- The three buffers (input A, input B, output) are 1024 words deep (`MEM_ADDR_WIDTH = 10`). **The buffer depth is the only size limit**: a descriptor must satisfy `lbase + words <= 1024`.

## Descriptor contents

```
descriptor[i] = { ddr_base, rows, cols, lbase, stride,                // set by SET_* instructions
                  words,                                              // derived by hardware at SET_SHAPE
                  pool,                                               // written by hardware at issue
                  valid, pending, ready, busy, computing, shape_busy } // status, written by hardware
```

- 16 descriptors in the table (parameter `TAB_ID_W = 4` in the wrapper). The `desc` handle in the instructions is a 5-bit field `[26:22]` (same width for the dst / A / B fields), so the table can grow to 32 by setting `TAB_ID_W = 5`; with 4, an id of 16..31 raises `ERR_DESC` in the decoder (it never aliases onto a low descriptor). The table was 32 entries for one build and went back to 16 to test whether the LUT count was the limit. A descriptor is a **vector / matrix register**: the program names it, it does not name addresses in the compute and load/store instructions.
- Pools: `00` = Pool A, `01` = Pool B, `10` = Result pool. A pool is a BRAM (1024 x 64 bit) plus its DMA channel (Input A DMA, Input B DMA, Output DMA).
- The pool is **not** set by a `SET_*` instruction. It is implied by the instruction that uses the descriptor (see Load / store) and is written into the descriptor when the transfer is issued.
- **Placement is manual.** `SET_LBASE d, base` gives the BRAM **word address where the data starts**. It is an address only; it never gives a size. The size comes from `SET_SHAPE` (rows x cols), so the descriptor occupies `[lbase, lbase + words)` of the buffer of its pool (input A / input B for a load, the output buffer for a compute result). If `SET_LBASE` is never written the base is 0 (or whatever an earlier program left in the descriptor).
- Descriptors keep their `ddr_base`, `lbase` and `stride` between programs (only a reset clears them), so a program should set every field it relies on; `SET_STRIDE d, 0` makes a descriptor contiguous again.
- Two descriptors in the same pool may overlap on purpose, to reuse buffer space. The hardware does not check that; the program is responsible for not overwriting data it still needs.
- Status bits are updated by hardware, not by `SET_*` instructions.

## Descriptor config instructions

| Instr | opcode | desc `[26:22]` | rsvd | value `[15:0]` |
|---|---|---|---|---|
| SET_DDR_HI | `10000` | desc | `[21:16]` | `ddr_base[31:16]` |
| SET_DDR_LO | `10001` | desc | `[21:16]` | `ddr_base[15:0]` |
| SET_LBASE | `10010` | desc | `[21:18]` rsvd, `[17:16]` = destination pool of a compute result (`00` output buffer, `01` pool A, `10` pool B, `11` illegal) | BRAM word address of the first word (`lbase`) |
| SET_STRIDE | `10011` | desc | `[21:16]` | DRAM row pitch in 64-bit words (0 = rows are contiguous in DRAM) |
| SET_SCALAR_HI | `10101` | desc | `[21:16]` | immediate `[31:16]` (**not implemented**, raises `ERR_ILLEGAL_OP`) |
| SET_SCALAR_LO | `10110` | desc | `[21:16]` | immediate `[15:0]` (**not implemented**, raises `ERR_ILLEGAL_OP`) |

`SET_SHAPE` sets rows and columns with one instruction (the 5-bit descriptor id and the two 11-bit fields fill the 27 bits below the opcode, which is what limits the descriptor count to 32):

| Instr | opcode | desc `[26:22]` | rows `[21:11]` | cols `[10:0]` |
|---|---|---|---|---|
| SET_SHAPE | `10100` | desc | rows (1 for a vector) | columns, in 16-bit elements |

- `SET_SHAPE` also marks the descriptor `valid` and starts the **footprint unit** in the AGU, which computes `words = rows * ceil(cols / 4)` once and stores it in the descriptor. It uses shift-and-add (no multiplier / DSP): one cycle per bit of `rows` (1 cycle for a vector, 7 for 100 rows), and it stops early if the total already exceeds the buffer depth (the descriptor is then out of bounds).
- While the unit runs the descriptor is `shape_busy`. An instruction that uses it simply waits (no error). One unit is shared by all descriptors, so a second `SET_SHAPE` waits in the decoder until the first one is finished.
- The program writes only `rows` and `cols`; it never gives a total count, so the two cannot disagree.
- `SET_VROWS` and `SET_VLENGTH` are removed. `SET_SBASE_HI/LO` is removed. Scalars use the same descriptor and `SET_DDR`.

## Tiles of a bigger matrix: SET_STRIDE

A big matrix lives in DRAM row-major with a row pitch of `P` words. A tile (`rows x cols`) of it is a descriptor whose `ddr_base` is the tile's top-left word, whose shape is the **tile** size, and whose stride is `P`:

```
SET_DDR_HI/LO d0, address of the tile's top-left word
SET_LBASE     d0, base          // where the packed tile goes in the BRAM
SET_STRIDE    d0, P             // DRAM row pitch in 64-bit words
SET_SHAPE     d0, tile_rows, tile_cols
```

- **Contiguous** (`stride = 0`, or `stride = cols_words`, or `rows = 1`): the whole footprint moves in **one** DMA transaction.
- **Strided** (`stride > cols_words`, `rows > 1`): the AGU sequences the transfer row by row. Tile row `r` is one DMA transaction of `cols_words` words at DRAM word `ddr_base + r * stride`, written to the BRAM at `lbase + r * cols_words`. The DRAM address advances by an add (no multiplier). The tile is **packed** in the BRAM, so compute and the footprint do not depend on the stride.
- A row starts only when the previous row is complete (buffer filled and DMA idle). The descriptor stays `pending` until the last row is in the buffer, then becomes `ready`. A `VLOAD_PAIR` sequences the A and B tiles in parallel.
- `VSTORE` does the same in the opposite direction: the result tile is drained one row per transaction into `ddr_base + r * stride`. A compute result gets its shape from the compute, so the result descriptor needs `SET_STRIDE` (and `SET_DDR`, `SET_LBASE`) but no `SET_SHAPE`.
- Loading and storing can use different strides, e.g. strided A and B tiles with a packed result.
- A stride smaller than `cols_words` (rows would overlap in DRAM) is rejected with `ERR_BOUNDS`. A single-row descriptor ignores its stride.
- The tile's DRAM column offset and the pitch must keep every row 8-byte aligned (offsets and pitch are in whole words, and `cols` is padded to 4 elements).
- Every row is a separate DMA programming sequence, so many short rows cost more than few long ones. Placing the next tile at a different `SET_LBASE` lets its load overlap the current compute.
- The hardware computes one tile per instruction; stepping over the tiles of a large matrix is the program's job (e.g. one program per tile).

## Load / store instructions

| Instr | opcode | Fields | Meaning |
|---|---|---|---|
| VLOAD | `11000` | desc `[26:22]`, pool `[21:20]` (`00` = A, `01` = B), rsvd `[19:0]` | One DMA transfer from `ddr_base` into the given pool at `lbase` for `words` words, on the DMA of that pool. Writes `pool` into the descriptor. Sets `pending`, then `ready` when the data is in the buffer. A result pool (`10`) here is an error. |
| VLOAD_PAIR | `11001` | descA `[26:22]`, descB `[21:17]`, rsvd `[16:0]` | Starts both input DMAs in the same cycle. `descA` is loaded into pool A and `descB` into pool B. |
| VSTORE | `11010` | desc `[26:22]`, rsvd `[21:0]` | Output DMA copies the descriptor's result region (`lbase`, `words`) to `ddr_base`. The descriptor must be a compute result (`dst` of VADD / VSUB / MADD / MSUB / VMUL / VDOT, else `ERR_DESC`); the store waits until it is `ready`. |
| SLOAD | `11011` | desc `[26:22]`, rsvd `[21:0]` | **Not implemented** (`ERR_ILLEGAL_OP`). A scalar is a 1 x 1 descriptor loaded with `VLOAD`. |
| SSTORE | `11100` | desc `[26:22]`, rsvd `[21:0]` | **Not implemented** (`ERR_ILLEGAL_OP`). Store a 1 x 1 result with `VSTORE`. |
| WAIT | `11101` | desc `[26:22]`, mode `[21]`, rsvd `[20:0]` | Stalls decode until `ready` (mode 0) or `!busy && !pending && !computing` (mode 1) for `desc`. |

A load or store request is rejected with `ERR_BOUNDS` (4) if the footprint is 0, does not fit the buffer, `lbase + words > 1024`, or the stride is smaller than one row. A load channel is busy until its buffer is filled **and** its DMA is idle again, so back-to-back loads on one channel are safe.

## Control: JUMP and the PS handshake

| Instr | opcode | Fields | Meaning |
|---|---|---|---|
| JUMP | `11110` | wait `[26]`, rsvd `[25:10]`, target `[9:0]` | `pc = target` (an instruction index). `wait = 0`: jump at once. `wait = 1`: sync with the PS first (below), then jump. A target at or beyond `INST_COUNT` raises `ERR_OVERRUN` (5). |

`JUMP target, 1` makes a program that loops and hands over to the PS each round, without a new START (so descriptors keep their state, the instruction memory stays frozen):

1. **Drain.** The decoder waits until all loads, stores and computes of the program are finished (the last `VSTORE` is in DRAM).
2. **DONE.** It raises `PROC_STATUS.DONE`. `BUSY` stays 1: the program is waiting, not finished.
3. **PS.** It sees DONE, reads the results, writes the next input, then writes `PROC_CTRL.GO` (bit 1, self-clearing). The GO write clears DONE on the same clock edge, so the PS never reads a stale DONE after the write.
4. **Release.** The decoder consumes the trigger and jumps to `target`.

`GO` is **sticky**: a GO written before the decoder reaches the wait is remembered and the wait passes at once (and DONE is not raised for that round), until a wait consumes it. Two writes before it is consumed count as one. A GO while the decoder is idle (no program running) is ignored. An error or a new START clears a pending GO.

Typical program: setup (`SET_*`) once, then `loop: VLOAD_PAIR; compute; VSTORE; JUMP loop,1`. The input must be at the same DRAM addresses each round (the descriptors are not rewritten). With `target = 0` the whole program, setup included, runs again.

A program with no `JUMP` ends as before (after the last instruction and the DMA drain, `DONE` with `BUSY = 0`). A loop never ends by itself: stop it with a reset.

## Compute instructions

Three operands, RISC-V style. All three are descriptor ids (vector / matrix registers); the addresses come from the descriptors, never from the instruction.

| Instr | opcode | dst `[26:22]` | srcA `[21:17]` | srcB `[16:12]` | rsvd `[11:0]` |
|---|---|---|---|---|---|
| VADD | `00000` | R | A | B | 0 |
| VSUB | `00001` | R | A | B | 0 |
| MADD | `00010` | R | A | B | 0 |
| MSUB | `00011` | R | A | B | 0 |
| MMUL | `00100` | R | A | B | 0 |
| VMUL | `00101` | R | A | B | `[11]` = srcA is a scalar (`VMUL.S`), `[10:0]` = 0 |
| VDOT | `00110` | R | A | B | 0 |
| MTRANS | `00111` | R | A | unused | 0 |

All elements are **signed 16-bit**. For the multiplying instructions (`VMUL`, `VDOT`) the product of two elements is 32 bits wide, and the result is narrowed once, at the end, by **adding 0.5 and dropping the low bits** (round half up): `((value + RND) >>> FRAC_BITS)[15:0]`, with `RND = 1 << (FRAC_BITS-1)` when `ROUND_EN = 1` (default) and 0 otherwise. `FRAC_BITS` is the number of fraction bits n of the Qm.n format (m = 16 - n) and is a DPU / wrapper parameter (default 15 = Q1.15; 8 = Q8.8; 0 = plain integers, no rounding). The accumulators are 48 bits (`ACC_W = 3 * LANE_W`), so sums of products keep every bit until this final narrowing. There is no saturation: a result outside the 16-bit range wraps, like `VADD` / `VSUB`.

`VMUL d2, d0, d1` is the element-wise product `d2[i] = d0[i] * d1[i]`: a flat walk like `VADD`, same shape and result rules. Every PE forms the 32-bit product of its lane, adds `RND`, drops the low `FRAC_BITS` bits and keeps the next 16. It writes one result word per cycle, with the same timing as `VADD`.

`VMUL.S d2, d0, d1` (`VMUL` with bit 11 set, the bit under srcB) multiplies a **scalar** with a vector or matrix, written `s * M`: `d2[i] = s * d1[i]`, where `d0` (srcA, pool A) is the 1 x 1 scalar and `s` is lane 0 of its word (the other lanes are padding and are ignored). `d1` (srcB, pool B) is the vector or matrix, may have any shape, and `d2` takes its shape. The scalar is always srcA: the side is fixed, like `a * b` with `a` the scalar, and there is no scalar-in-B form. The DFU keeps the A read address on the scalar's word for the whole run and the DPU gives lane 0 of that word to every PE. The scalar is loaded like any other descriptor (`SET_DDR_*`, `SET_LBASE`, `SET_SHAPE d0, 1, 1`, then a load into pool A), and a `VDOT` result (1 x 1) can be used as one after a `VSTORE` and a load back into pool A. The shape check is `d0` = 1 x 1 instead of "same shape as `d1`". The scalar form exists only for `VMUL`.

`VDOT d2, d0, d1` is the dot product `d2 = sum(d0[i] * d1[i])`. Each PE keeps a 48-bit accumulator and adds `a * b` of its lane every cycle (padding lanes of the last word of a row add 0, as in the `M` forms). After the last word the PE accumulators are summed with the PEs' own adders as a binary tree: the registers are fed back to the adder inputs, PE `i` adds the pair `acc[2i]`, `acc[2i+1]` and loads the sum into `acc[i]`, so every level halves the number of values (4 PEs: `acc0 = acc0+acc1` and `acc1 = acc2+acc3`, then `acc0 = acc0+acc1`; `log2(PEs)` cycles). The sum is narrowed to 16 bits as above and written to the output buffer at `dst`'s `lbase`: lane 0 of one word, the other lanes 0. `dst` gets shape 1 x 1 (1 word), so `VSTORE d2` writes one 64-bit word whose low 16 bits are the result. Operands may be vectors (1 row) or matrices (the sum runs over every element). It takes `LEVELS + 2` cycles after the last word.

`MMUL d2, d0, d1` is the matrix product `d2 = d0 x d1`: `d0` (pool A) is M x K, `d1` (pool B) is K x N and `d2` becomes M x N (`cols(d0)` must equal `rows(d1)`, else `ERR_BOUNDS`). Both matrices are row-major with rows padded to whole words, as for every descriptor. Processing element `p` computes output column `LANES*j + p` of word `j` of an output row: in every step all PEs multiply the **same** element `A[i][k]` with their own lane of the B word `(k, j)`, which holds `B[k][LANES*j .. LANES*j+LANES-1]` (no transpose is needed), and add it to their accumulator. The A element comes from a shift register in the DPU: an A word is loaded every `LANES` steps and shifts one lane per step, so the element in lane 0 is always the one needed. After `K` steps the accumulators of all PEs are one result word, each lane narrowed like the dot product (`((acc + RND) >>> FRAC_BITS)[15:0]`); the padding columns of the last word of a C row are 0. The result is written packed row-major at `dst`'s `lbase` (`M * ceil(N/LANES)` words) and one MAC per PE and cycle gives `M * ceil(N/LANES) * K` cycles. Before the run the AGU's shift-and-add footprint unit computes `dst`'s footprint (the descriptor is `shape_busy` for about `log2(M)` cycles), then the DFU checks that it fits at `dst`'s `lbase` (`ERR_BOUNDS` otherwise). A and B must each fit their buffer entirely (tiling over K is not supported: the compute cannot read a partial result back); tiling over M and N is done by the program with `SET_STRIDE`.

`MTRANS d2, d0` is the transpose `d2 = d0^T`: `d0` (pool A) is M x N and `d2` becomes N x M, one result row per source column, rows padded to whole words with 0 in the padding lanes. The srcB field is ignored. The DPU gathers one element per cycle: for every result word the DFU reads the A word of `LANES` consecutive source rows (one word per cycle, the address advancing by the words per row) and the DPU keeps lane `column mod LANES` of each in the next lane of its output register (source rows past the last row give 0), so a result word takes `LANES` cycles and the whole run about `M * N` cycles. The source must be `ready` (no early start, like `MMUL`). The footprint of `d2` (`N * ceil(M/LANES)` words) is computed by the AGU's footprint unit before the run, as for `MMUL`, and the result may go to the output buffer or into pool A / B through the destination pool field of `d2`; the program keeps it apart from the source region.

**Scalars** are 1 x 1 descriptors: one element in lane 0 of a 64-bit word, the other lanes are padding (their value is ignored). Scalar `+`, `-`, `*` are `VADD`, `VSUB`, `VMUL` with two 1 x 1 operands.

| Operation | Instruction |
|---|---|
| vector `+` / `-` | `VADD` / `VSUB` (`MADD` / `MSUB` for matrices) |
| vector `*` vector (element-wise) | `VMUL` |
| scalar `*` vector / matrix | `VMUL.S` (bit 11, scalar in srcA) |
| dot product | `VDOT` |
| matrix `x` matrix | `MMUL` |
| transpose | `MTRANS` |
| scalar `+` / `-` / `*` scalar | `VADD` / `VSUB` / `VMUL` on 1 x 1 descriptors |

**Destination pool, a field of the `dst` descriptor** set by bits `[17:16]` of `SET_LBASE` (so where a result goes is defined with the other descriptor fields, not in the compute instruction; `SET_LBASE d, base, pool`): `00` = the result goes to the output buffer (the default, `VSTORE` reads it there), `01` = it is written into input buffer A **instead of** the output buffer, `10` = into input buffer B instead, `11` raises `ERR_ILLEGAL_OP` at the `SET_LBASE`. The field stays in the descriptor like `lbase` does, so every `SET_LBASE` on a result descriptor should give it. With `01` / `10` the words go to `dst`'s `lbase` of that input buffer and `dst` becomes a pool-A / pool-B descriptor, so the next compute can use it directly as `srcA` (pool A) or `srcB` (pool B) without a trip through DRAM (e.g. `(A x B) x E` or `F x (A x B)`); the next compute waits until it is `ready`. Such a result is not in the output buffer, so it **cannot be stored**: `VSTORE` of it raises `ERR_DESC`. A result that must reach DRAM has to be the output of a compute with destination `00`. Rules:

- The DPU owns that input buffer's write port for the whole run. The compute waits until the load into that buffer has finished (`pending` cleared and its DMA idle), and a `VLOAD` / `VLOAD_PAIR` into that buffer waits until the compute is done. The other buffer can load meanwhile.
- The result region `[lbase, lbase + words)` must not overlap the source region in the same buffer (`srcA` for pool A, `srcB` for pool B), else `ERR_BOUNDS`; overlapping a region of the other buffer is fine (different BRAM). It must fit the buffer, else `ERR_BOUNDS`.
- `VSTORE` accepts only a descriptor whose compute result is in the output buffer (destination `00`); the AGU keeps a "result" flag that a compute with destination `01` / `10`, a load or a new `SET_SHAPE` clears.

`VADD d2, d0, d1` means `d2 = d0 + d1`; `VSUB` is `d2 = d0 - d1`. The data path is **four processing elements** (PEs): a 64-bit buffer word holds four 16-bit elements and PE `p` works on lane `p`, so four elements are combined per cycle (wrap-around, no carry between lanes). Other compute opcodes (`00111`–`01101`) are reserved and raise `ERR_ILLEGAL_OP`.

The `V` and `M` forms differ in how they walk the operands:

| | `VADD` / `VSUB` (vector) | `MADD` / `MSUB` (matrix) |
|---|---|---|
| Walk | one flat run over all `words` words | row by row: `rows` rows of `cols_words` words, with a row counter and a word-in-row counter |
| Lanes of the last word of a row | all four computed | only the lanes that belong to a column (`cols` need not be a multiple of 4); the **padding lanes are written as 0** |
| Result | padding lanes hold `A op B` of whatever the operands had there | clean matrix: zero padding in every row |

Use the `M` forms for matrices: the zero padding keeps the result valid as input of later matrix operations (a dot product, for example, must not pick up garbage from padding). For a matrix whose `cols` is a multiple of 4, or for a plain vector, both forms give the same result.

The DFU (compute address unit) executes them, independently of the load/store engine:

- **Operands:** `srcA` must be a pool-A descriptor and `srcB` a pool-B descriptor (one read port per input buffer). They must have the same shape (`rows` and `cols`), except for `VMUL.S`, where `srcA` must be 1 x 1 (a scalar) and `srcB` is the vector / matrix. `dst` must differ from both.
- **Issue:** like VLOAD, issue is non-blocking. The decoder holds the request until the DFU accepts it, then moves on. The DFU waits until `srcA` and `srcB` are `ready`, `dst` is not `pending` / `busy`, no descriptor is `shape_busy`, and the previous compute is finished.
- **Shape:** for `MADD` / `MSUB` the shape check is on `rows` and `cols` (a 4 x 8 and an 8 x 4 matrix are different even though both are 8 words).
- **Result:** `dst` gets pool = result and the shape of the operands (`srcB` for `VMUL.S`; 1 x 1 for `VDOT`; `rows(srcA) x cols(srcB)` for `MMUL`). It is written to the output buffer at `dst`'s own `lbase` (its `SET_LBASE`; `dst` needs no `SET_SHAPE`). It is `computing` until the last word is written, then `ready`.
- **Errors:** `ERR_DESC` (2) for an invalid / never-loaded source, wrong pool or `dst == src`; `ERR_BOUNDS` (4) for different shapes or a result that does not fit the output buffer at `dst`'s `lbase`.

## Overlap protection

The hardware keeps regions apart only when that would corrupt data in flight; two idle descriptors may share space.

- A `VLOAD` / `VLOAD_PAIR` waits while its region overlaps the region the running compute is **reading** in that pool, and while its target descriptor is being computed.
- A `VSTORE` waits while its region overlaps the region the running compute is **writing**.
- A compute waits while its result region overlaps the region a store is still **draining**.

## Rules

- No R/W bit in the descriptor. Direction comes from the opcode and the DMA channel.
- The pool comes from the instruction, never from a `SET_*`: `VLOAD` has a pool field, `VLOAD_PAIR` is A then B, `VSTORE` is the result pool. The same descriptor id may be used in a different pool by a later instruction.
- Compute starts only from a compute instruction (there is no automatic `A + B` when both loads finish). The result is addressed by the `dst` descriptor, and `VSTORE dst` reads it from there.
- Load/store issue is non-blocking: the decoder writes the descriptor, hands the job to the DMA issue engine, and moves on.
- A compute instruction issues only when its A and B descriptors are `valid && ready` and its R descriptor is not `pending` or `busy`.
- `SET_DDR_*`, `SET_LBASE`, `SET_STRIDE` or `SET_SHAPE` on a descriptor clears its `ready`: the data no longer matches the descriptor.
- `WAIT` is needed only before the PS reads results or before a buffer is reused.
- A and B DMAs may finish in any order. Always use the per-descriptor `ready` bits.
- DRAM matrices must be stored row-padded to a multiple of 4 columns (8-byte rows), because the DMA moves whole 64-bit words.

## Example: `R = A + B` on 8 x 8 matrices

```
SET_DDR_HI/LO  d0 ; SET_LBASE d0, 0 ; SET_SHAPE d0, rows=8, cols=8     // 16 words in pool A at word 0
SET_DDR_HI/LO  d1 ; SET_LBASE d1, 0 ; SET_SHAPE d1, rows=8, cols=8     // 16 words in pool B at word 0
SET_DDR_HI/LO  d2 ; SET_LBASE d2, 0                                    // result at output word 0, store address only
VLOAD_PAIR d0, d1                 // d0 -> pool A, d1 -> pool B
VADD d2, d0, d1                   // waits for d0 and d1 to be ready, then runs in the background
VSTORE d2                         // waits until d2 is ready
WAIT d2 (mode 1)
```

## Example: matrix add and subtract with a partly used last word

A 6 x 10 matrix is 3 words per row (12 elements, the last 2 lanes are padding), 18 words in all.

```
SET_DDR d0 = A ; SET_LBASE d0, 0 ; SET_STRIDE d0, 0 ; SET_SHAPE d0, rows=6, cols=10
SET_DDR d1 = B ; SET_LBASE d1, 0 ; SET_STRIDE d1, 0 ; SET_SHAPE d1, rows=6, cols=10
SET_DDR d2 = R_add ; SET_LBASE d2, 0  ; SET_STRIDE d2, 0
SET_DDR d3 = R_sub ; SET_LBASE d3, 32 ; SET_STRIDE d3, 0
VLOAD_PAIR d0, d1
MADD d2, d0, d1                   // d2 = d0 + d1, row by row, padding lanes 0
MSUB d3, d0, d1                   // d3 = d0 - d1, runs after the MADD
VSTORE d2 ; VSTORE d3 ; WAIT d3 (mode 1)
```

## Example: add one 16 x 32-element tile of two big matrices

The big matrices have 64 words (256 elements) per row. The tile starts at row 10, word 20. Each tile row is 8 words.

```
SET_DDR d0 = A + 8 * (10*64 + 20) ; SET_LBASE d0, 0 ; SET_STRIDE d0, 64 ; SET_SHAPE d0, rows=16, cols=32
SET_DDR d1 = B + 8 * (10*64 + 20) ; SET_LBASE d1, 0 ; SET_STRIDE d1, 64 ; SET_SHAPE d1, rows=16, cols=32
SET_DDR d2 = R + 8 * (10*64 + 20) ; SET_LBASE d2, 0 ; SET_STRIDE d2, 64
VLOAD_PAIR d0, d1                 // 16 DMA transactions of 8 words per input
MADD d2, d0, d1
VSTORE d2                         // 16 DMA transactions of 8 words into the big result matrix
WAIT d2 (mode 1)
```

## Example: two operations packed in the same buffers

```
SET_* d0 (A, base 0, 4x8)    SET_* d1 (B, base 0, 4x8)
SET_* d3 (A, base 8, 4x8)    SET_* d4 (B, base 8, 4x8)      // 8 words each: d3 / d4 sit right behind d0 / d1
SET_* d2 (result, base 0)    SET_* d5 (result, base 8)
VLOAD_PAIR d0, d1 ; VLOAD_PAIR d3, d4
MADD d2, d0, d1   ; MSUB d5, d3, d4
VSTORE d2 ; VSTORE d5 ; WAIT d5 (mode 1)
```
