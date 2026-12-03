# SIMD processor: progress

Updated 2026-12-03. Zybo Z7-10. The PS writes a program and starts it; the PL runs it. Instruction details: [simd_memory_isa.md](simd_memory_isa.md).

Status: **board** = ran on the Zybo (2026-11-22), **passed** = simulation passed now, **tests exist** = in `simd_program_tb`, no passing run recorded yet.

## What it can do

**Data**: 16-bit signed elements (Q1.15, 48-bit accumulators, rounding), 4 lanes per 64-bit word.

**Shapes** (`SET_SHAPE d, rows, cols`; the hardware computes the size itself):

| Kind | Shape | Same instructions? |
|---|---|---|
| scalar | 1 x 1 | yes, `VADD` `VSUB` `VMUL` work on it |
| vector | 1 row | yes |
| matrix | many rows | yes (`M` forms, `MMUL`) |

**Padding**: every row is padded up to a multiple of 4 elements, so `cols` can be any number. `MADD` `MSUB` write 0 in the padding; `VDOT` and `MMUL` ignore it; `VADD` `VSUB` `VMUL` do not care.

**Instructions**

| Instruction | What it does | Status |
|---|---|---|
| `SET_DDR` `SET_LBASE` `SET_STRIDE` `SET_SHAPE` | describe a vector / matrix / scalar (DRAM address, buffer address, row pitch, shape) | board |
| `VLOAD` `VLOAD_PAIR` | DRAM to buffer A / B (strided tiles too) | board |
| `VSTORE` | result to DRAM (strided tiles too) | board |
| `WAIT` | wait until a descriptor is ready | board |
| `VADD` `VSUB` | `+` `-` on vectors or scalars | board |
| `MADD` `MSUB` | `+` `-` on matrices, zero padding | board |
| `VMUL` | element-wise multiply (vector or scalar) | tests exist |
| `VMUL.S` | scalar x vector / matrix | tests exist |
| `VDOT` | dot product, result is a scalar | tests exist |
| `MMUL` | matrix x matrix | tests exist |
| result into buffer A / B | next compute uses it without going to DRAM | tests exist |
| `JUMP target, 0` | jump | passed |
| `JUMP target, 1` | finish, raise DONE, wait for PS `GO`, jump (loop with the PS) | passed |

**Errors**: 1 illegal opcode, 2 bad descriptor, 3 DMA error, 4 bad size / shape, 5 jump or program length out of range.

## What it cannot do

- No saturation (wraps).
- No exact accumulation over K chunks: `MMUL` rounds each chunk to 16 bits. The program can still tile over K in software (`MMUL` per chunk, results kept in pool A / B, `MADD` to add them, strided `VSTORE`; `sw/test.c` test 15), but the sum of rounded chunks differs from one full-width sum by a few LSB.
- No transpose.
- No scalar immediates (a scalar is loaded from DRAM as a 1 x 1 descriptor).
- No conditional branch, no counted loop. A `JUMP`-wait loop stops only by reset.

## Done

- Decoder, AGU (descriptors, 3 DMAs), DFU, DPU (4 PEs).
- All instructions above.
- 48-bit accumulators, `FRAC_BITS` (Q1.15, Q8.8...), round half up.
- `JUMP` + `GO` handshake with the PS.
- Block diagrams (DPU, PE, controller, DFU).

## Testbenches

| File | State |
|---|---|
| `sim/decoder_jump_tb.sv` (decoder only, cycle-accurate) | passed |
| `sim/simd_jump_tb.sv` (full flow, JUMP / GO) | passed |
| `sim/simd_program_tb.sv` (everything else) | not run since the 48-bit / rounding change and the signal renames |

On the board: only `VADD`, `MADD` / `MSUB` and the strided tile have run. Everything newer is not on the board yet.

Firmware and viewer (written 2026-12-03, firmware syntax-checked only, not run on the board):
- `sw/test.c` prints every test in full (inputs, program words, hardware result, expected) as `@BLOCK` / `@ROW` / `@PROGRAM` / `@RESULT` lines. Test 15 = 64 x 64 `MMUL` in 16 x 16 tiles (3 setup programs, then 16 tile programs of 22 instructions; the processor holds only 32 instructions per program; K split in 4 chunks).
- `sw/simd_viewer.py` + `sw/simd_viewer.html`: local web page that reads the UART (or a saved log) and draws it, with a tile explorer for test 15. Start: `python sw/simd_viewer.py --port COM11`.

## To do

1. Run `simd_program_tb`.
2. Add directed rounding tests (`0x0001 * 0x4000`, negative half, `VDOT`, `MMUL`; also `ROUND_EN = 0`).
3. Add missing tests: 1 x 1 `MMUL`, strided `VSTORE`, overflow wrap.
4. `sw/test.c`: driver for the `GO` handshake; Q-format follows `FRAC_BITS`.
5. Update the diagrams (`ACC_W = 48`, `ROUND_EN`, `JUMP` / `GO`).
6. Rebuild the bitstream and run on the board.

## Not decided

- Saturation or wrap.
- Transpose: read the input element by element (smallest change, 1/4 speed) or a transposer unit (full speed, more hardware).
