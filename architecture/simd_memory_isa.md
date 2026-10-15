# SIMD Processor ISA: Descriptor Config and Load/Store

32-bit instructions. `opcode[31:27]`, then fields from bit 26 downward.

## Opcode space (one shared 5-bit space)

| Range | Class |
|---|---|
| `00000`–`01101` | Compute |
| `10000`–`10110` | Descriptor config |
| `11000`–`11101` | Load / store |
| `01110`–`01111`, `10111`, `11110`–`11111` | Free |

## Descriptor contents

```
descriptor[i] = { ddr_base, rows, length,                      // set by SET_* instructions
                  pool, local_base,                            // written by hardware at issue
                  valid, pending, ready, busy, dirty, error }  // status, written by hardware
```

- 16 descriptors (4-bit `desc` handle, same width as the A/B/R fields in compute instructions). The descriptor id is the vector register name.
- Pools: `00` = Pool A, `01` = Pool B, `10` = Result pool. A pool is a BRAM (1024 x 64 bit) plus its DMA channel (Input A DMA, Input B DMA, Output DMA).
- The pool is **not** set by a `SET_*` instruction. It is implied by the instruction that uses the descriptor (see Load / store) and is written into the descriptor when the transfer is issued.
- `local_base` (word address in the pool) comes from the descriptor id: each pool is split into 4 slots of 256 words and `local_base = desc[1:0] * 256`. Two live descriptors that share `desc[1:0]` in the same pool overlap; the programmer must avoid that.
- A vector (`rows x length`) must fit a slot: at most 256 words.
- Status bits (`valid`, `pending`, `ready`, `busy`, `dirty`, `error`) are updated by hardware, not by `SET_*` instructions.

## Descriptor config instructions

| Instr | opcode | desc `[26:23]` | rsvd | value `[15:0]` |
|---|---|---|---|---|
| SET_DDR_HI | `10000` | desc | `[22:16]` | `ddr_base[31:16]` |
| SET_DDR_LO | `10001` | desc | `[22:16]` | `ddr_base[15:0]` |
| SET_SCALAR_HI | `10101` | desc | `[22:16]` | immediate `[31:16]` |
| SET_SCALAR_LO | `10110` | desc | `[22:16]` | immediate `[15:0]` |

`SET_SHAPE` sets rows and length with one instruction:

| Instr | opcode | desc `[26:23]` | rsvd `[22]` | rows `[21:11]` | length `[10:0]` |
|---|---|---|---|---|---|
| SET_SHAPE | `10100` | desc | 0 | rows (1 for a vector) | columns / vector length |

`rows x length` must be 1..256 (it is checked when the descriptor is used). `SET_SHAPE` also marks the descriptor `valid`.

`SET_LBASE`, `SET_VROWS` and `SET_VLENGTH` are removed (opcodes `10010`, `10011` are free; `10100` is now `SET_SHAPE`). `SET_SBASE_HI/LO` is removed. Scalars use the same descriptor and `SET_DDR`.

## Load / store instructions

| Instr | opcode | Fields | Meaning |
|---|---|---|---|
| VLOAD | `11000` | desc `[26:23]`, pool `[22:21]` (`00` = A, `01` = B), rsvd `[20:0]` | DMA from `ddr_base` into the given pool at `local_base` for `rows × length` words, on the DMA of that pool. Writes `pool` and `local_base` into the descriptor. Sets `pending`, then `ready` on completion. A result pool (`10`) here is an error. |
| VLOAD_PAIR | `11001` | descA `[26:23]`, descB `[22:19]`, rsvd `[18:0]` | Starts both input DMAs in the same cycle. `descA` is loaded into pool A and `descB` into pool B. |
| VSTORE | `11010` | desc `[26:23]`, rsvd `[22:0]` | Output DMA copies the result region to `ddr_base`. Waits for `dirty`, then clears it. The pool is always the result pool. |
| SLOAD | `11011` | desc `[26:23]`, rsvd `[22:0]` | Loads a scalar from `ddr_base` into the scalar register for `desc`. |
| SSTORE | `11100` | desc `[26:23]`, rsvd `[22:0]` | Writes the scalar back to `ddr_base`. |
| WAIT | `11101` | desc `[26:23]`, mode `[22]`, rsvd `[21:0]` | Stalls decode until `ready` (mode 0) or `!dirty && !pending` (mode 1) for `desc`. |

## Rules

- No R/W bit in the descriptor. Direction comes from the opcode and the DMA channel.
- The pool comes from the instruction, never from a `SET_*`: `VLOAD` has a pool field, `VLOAD_PAIR` is A then B, `VSTORE` is the result pool. The same descriptor id may be used in a different pool by a later instruction.
- Until a compute instruction with its own destination exists, the implicit `A + B` compute puts its result at the slot of the input-A descriptor, and `VSTORE` reads the result from there.
- Load/store issue is non-blocking: the decoder writes the descriptor, hands the job to the DMA issue engine, and moves on.
- A compute instruction issues only when its A and B descriptors are `valid && ready` and its R descriptor is not `busy`.
- A DMA load starts only when the target is `valid && !pending && !busy`.
- A descriptor can be freed or reused only when `!busy && !dirty && !pending`.
- `WAIT` is needed only before the PS reads results or before a buffer is reused.
- A and B DMAs may finish in any order. Always use the per-descriptor `ready` bits.

## Example: dot product `R = A · B`

```
SET_DDR_HI/LO  d0 ; SET_SHAPE d0 (rows, length)
SET_DDR_HI/LO  d1 ; SET_SHAPE d1 (rows, length)
SET_DDR_HI/LO  d2 ; SET_SHAPE d2 (rows, length)
VLOAD_PAIR d0, d1                 // d0 -> pool A, d1 -> pool B
DOT  d0, d1 -> d2          // stalls until d0 and d1 are ready
VSTORE d2
WAIT d2 (mode 1)
```
