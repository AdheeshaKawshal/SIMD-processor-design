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
descriptor[i] = { pool_sel, local_base, ddr_base, length, rows,
                  valid, pending, ready, busy, dirty, error }
```

- 16 descriptors (4-bit `desc` handle, same width as the A/B/R fields in compute instructions).
- `pool_sel`: `00` = Pool A, `01` = Pool B, `10` = Result pool. It selects the BRAM and the DMA channel (Input A DMA, Input B DMA, Output DMA).
- Status bits (`valid`, `pending`, `ready`, `busy`, `dirty`, `error`) are updated by hardware, not by `SET_*` instructions.

## Descriptor config instructions

| Instr | opcode | desc `[26:23]` | rsvd | value `[15:0]` |
|---|---|---|---|---|
| SET_DDR_HI | `10000` | desc | `[22:16]` | `ddr_base[31:16]` |
| SET_DDR_LO | `10001` | desc | `[22:16]` | `ddr_base[15:0]` |
| SET_LBASE | `10010` | desc | pool `[22:21]`, rsvd `[20:16]` | local offset in the pool |
| SET_VROWS | `10011` | desc | `[22:16]` | rows (1 for a vector) |
| SET_VLENGTH | `10100` | desc | `[22:16]` | columns / vector length |
| SET_SCALAR_HI | `10101` | desc | `[22:16]` | immediate `[31:16]` |
| SET_SCALAR_LO | `10110` | desc | `[22:16]` | immediate `[15:0]` |

`SET_SBASE_HI/LO` is removed. Scalars use the same descriptor and `SET_DDR`.

## Load / store instructions

| Instr | opcode | Fields | Meaning |
|---|---|---|---|
| VLOAD | `11000` | desc `[26:23]`, rsvd `[22:0]` | DMA from `ddr_base` into the pool at `local_base` for `rows × length` words, on the DMA for `pool_sel`. Sets `pending`, then `ready` on completion. |
| VLOAD_PAIR | `11001` | descA `[26:23]`, descB `[22:19]`, rsvd `[18:0]` | Starts both input DMAs in the same cycle. `descA` must be in pool A and `descB` in pool B. |
| VSTORE | `11010` | desc `[26:23]`, rsvd `[22:0]` | Output DMA copies the result region to `ddr_base`. Waits for `dirty`, then clears it. |
| SLOAD | `11011` | desc `[26:23]`, rsvd `[22:0]` | Loads a scalar from `ddr_base` into the scalar register for `desc`. |
| SSTORE | `11100` | desc `[26:23]`, rsvd `[22:0]` | Writes the scalar back to `ddr_base`. |
| WAIT | `11101` | desc `[26:23]`, mode `[22]`, rsvd `[21:0]` | Stalls decode until `ready` (mode 0) or `!dirty && !pending` (mode 1) for `desc`. |

## Rules

- No R/W bit in the descriptor. Direction comes from the opcode and the DMA channel.
- Load/store issue is non-blocking: the decoder writes the descriptor, hands the job to the DMA issue engine, and moves on.
- A compute instruction issues only when its A and B descriptors are `valid && ready` and its R descriptor is not `busy`.
- A DMA load starts only when the target is `valid && !pending && !busy`.
- A descriptor can be freed or reused only when `!busy && !dirty && !pending`.
- `WAIT` is needed only before the PS reads results or before a buffer is reused.
- A and B DMAs may finish in any order. Always use the per-descriptor `ready` bits.

## Example: dot product `R = A · B`

```
SET_DDR_HI/LO  d0 ; SET_LBASE d0 (pool A) ; SET_VLENGTH d0 ; SET_VROWS d0
SET_DDR_HI/LO  d1 ; SET_LBASE d1 (pool B) ; SET_VLENGTH d1 ; SET_VROWS d1
SET_LBASE d2 (pool R) ; SET_DDR_HI/LO d2
VLOAD_PAIR d0, d1
DOT  d0, d1 -> d2          // stalls until d0 and d1 are ready
VSTORE d2
WAIT d2 (mode 1)
```
