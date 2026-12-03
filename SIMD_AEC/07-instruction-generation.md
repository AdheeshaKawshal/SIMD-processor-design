# Generating Instructions for the SIMD Processor (ARM side)

## Scope

This document explains how an application on the ARM (PS) produces the instruction
words the SIMD processor runs, loads them into the instruction memory, starts the
processor and checks the result. It covers the ARM side only.

Companion document: `08-memory-and-addresses-arm.md` (where the data lives and how the
addresses reach the instructions).

**What is real and what is planned.** The load, start and status parts below match the
current RTL (`rtl/decoder.sv`, `rtl/SIMD_wrapper.sv`) and `sw/test.c`. The compute
instructions (clear, MAC, accumulator store, repeat) are **not in the RTL yet**. Their
names here are placeholders, and the opcodes still have to be defined.

---

## 1. Two separate programs

| | ARM program | SIMD program |
|---|---|---|
| Written in | C | 32-bit instruction words |
| Made by | Compiler (GCC) and linker | The ARM program itself, at run time |
| Runs on | The ARM (PS) | The SIMD processor (PL) |
| Stored in | DDR (or on-chip memory) | The PL instruction memory, `0x800 + 4*i` |

The compiler never produces the SIMD instructions. The ARM program builds them by hand
(today with the `INSTR()` macro in `sw/test.c`) and copies them into the PL over AXI-Lite.
The ARM is the host, and the SIMD processor is an accelerator that runs a command list.

---

## 2. The whole flow

```
 static arrays A, B, C            (fixed addresses chosen by the linker)
        |
        v
 gen_matmul(A, B, C, M, K, N)  ->  prog[]        (generate)
        |
        v
 simd_load(prog, n)            ->  instruction memory in the PL (load)
        |
        v
 simd_start()                  ->  CTRL.START
        |
        v   (the PL runs on its own: DMA in, compute, DMA out)
 simd_wait()                   <-  STATUS / ERR_CODE            (wait and check)
        |
        v
 read C
```

---

## 3. `prog[]`

`prog[]` is an ordinary array in ARM memory that holds the instruction words:

```c
static uint32_t prog[32];     // up to 32 instructions, 32 bits each
```

- The name is arbitrary. The size 32 matches the 32 slots of the instruction memory.
- The processor never reads `prog[]` directly. It only exists on the PL side after
  `simd_load()` copies it over.
- It does not need to be `static` for the hardware (only the buffers the DMA touches do).
  `static` is still a good choice: it keeps the program for reloading and keeps 128 bytes
  off the stack.
- No special alignment is needed, because the words are copied one register write at a time.

### Instruction format

```
 31      27 26    23 22                         0
+----------+--------+----------------------------+
|  opcode  |  desc  |         operands           |
+----------+--------+----------------------------+
```

| Instruction | Opcode | Operand fields |
|---|---|---|
| `SET_DDR_HI` | `0x10` | `[15:0]` = upper 16 bits of the DDR address |
| `SET_DDR_LO` | `0x11` | `[15:0]` = lower 16 bits of the DDR address |
| `SET_SHAPE` | `0x14` | rows `[21:11]`, length in 64-bit words `[10:0]` |
| `VLOAD` | `0x18` | pool `[22:21]` |
| `VLOAD_PAIR` | `0x19` | desc A `[26:23]`, desc B `[22:19]` |
| `VSTORE` | `0x1A` | descriptor in `[26:23]` |
| `WAIT` | `0x1D` | mode bit `[22]` (0 = descriptor ready, 1 = idle) |

Anything else (compute, SLOAD/SSTORE, SET_SCALAR) currently raises `ERR_ILLEGAL_OP`.

---

## 4. The generator function

It turns "multiply these two matrices" into instruction words.

**Input:** the addresses of `A`, `B`, `C` (chosen by the linker) and the sizes M, K, N.
**Output:** the `prog[]` words and their count. It writes nothing to the hardware.

What it emits, in order:

1. **Describe the data.** For each of A, B and C: `SET_DDR_HI`, `SET_DDR_LO` (the array
   address split in two) and `SET_SHAPE` (rows, length in words).
2. **Load.** `VLOAD_PAIR` brings A and B into the PL banks.
3. **Compute.** Loops over the problem sizes and emits the compute instructions (see
   section 6). This is the only part that depends on M, K and N.
4. **Finish.** `VSTORE` for the result, then `WAIT`.
5. **Check limits.** Return an error if the program exceeds 32 words, if B does not fit a
   256-word slot, or if a dimension is not a multiple of 4.

Because M, K and N are variables, the list cannot be typed by hand. That is the reason a
function is needed.

---

## 5. The driver: generate, load, start, wait

Keep the pieces in one small driver (`simd_driver.h` / `.c`) that every application reuses.
It is a C source file, not a script, because it runs on the ARM and touches registers.

| Function | Job |
|---|---|
| `gen_matmul(...)` | Builds the instruction words into `prog[]` |
| `simd_load(prog, n)` | Writes the words to `0x800 + 4*i` and sets `INST_COUNT` (`0x88`) |
| `simd_start()` | Writes START (bit 0) to `CTRL` (`0x80`) |
| `simd_wait()` | Polls `STATUS`, returns ok or an error code |
| `simd_clear_error()` | Writes CLR_ERR (bit 3) to `CTRL` |

Generating and loading are kept separate on purpose:
- the generator can be tested on a PC, by printing the words, with no board;
- a program can be generated once and loaded or started many times (the AEC loop does this);
- only the load step depends on how the instruction memory is reached.

### Checking the status registers

`simd_wait()` reads `STATUS` (`0x84`) in a loop:

| Bit | Meaning |
|---|---|
| 0 | idle |
| 1 | busy |
| 2 | done |
| 3 | error |

On done it returns success. On error it reads `ERR_CODE` (`0x90`), clears the error and
returns the code:

| Code | Meaning |
|---|---|
| 1 | illegal opcode |
| 2 | invalid descriptor |
| 3 | DMA error |
| 4 | transfer size zero or too large |
| 5 | `INST_COUNT` larger than the instruction memory |

Add a timeout to the wait loop, and print `PC` (`0x8C`) on timeout, because it shows which
instruction the processor stopped at.

---

## 6. Example: matrix multiply (row-major A and B)

`C[M x N] = A[M x K] * B[K x N]`, with 4 PEs and no transpose.

**Idea.** One element of A is broadcast to all PEs, and one 64-bit word of B (4 neighbouring
columns) is split across them. Each PE keeps its own running sum, so no PE needs data from
another PE.

```
C[i][j..j+3] = sum over k of  A[i][k] (broadcast)  x  B[k][j..j+3] (one word)
```

**Descriptors.**

| Descriptor | Matrix | `rows` | `length` (words) |
|---|---|---|---|
| d0 | A | M | K/4 |
| d1 | B | K | N/4 |
| d2 | C | M | N/4 |

**Instruction sequence** (compute names are placeholders):

```
SET_DDR_HI/LO, SET_SHAPE   d0 = A
SET_DDR_HI/LO, SET_SHAPE   d1 = B
SET_DDR_HI/LO, SET_SHAPE   d2 = C
VLOAD_PAIR  d0, d1
  for each output row i:
     ACC_CLR
     MAC x K          (broadcast A[i][k], take B row k)
     ACC_STORE        (the 4 accumulators become row i of C)
VSTORE      d2
WAIT
```

**Cost.** About K cycles per output word, `M*N*K/4` in total.

**Layout alternatives.** With B stored column-major, each element of C is a dot product of
two contiguous vectors (row of A, column of B). If B arrives row-major, the broadcast mode
above needs no transpose at all, and it is the recommended choice.

---

## 7. Open problems before the generator can be finished

1. **Compute opcodes are undefined.** The clear, MAC, accumulator-store and repeat
   instructions need opcodes and an encoding.
2. **Only 32 instruction slots.** An unrolled matmul needs about `M*K` MAC steps. Two ways out:
   - add a **repeat** to the hardware: a MAC with a count K that steps the A element and
     the B row itself, so one output row costs about a dozen instructions (recommended);
   - keep the hardware and run **one row per run**: the generator makes a short program, and
     the ARM patches the address instructions and re-runs it M times (extra start/wait per row).
3. **Slot size.** B must satisfy `K*N/4 <= 256` words. Larger matrices need tiling by the
   generator.
4. **No stride in the descriptor.** Tiles of a row-major matrix are not contiguous in DDR, so
   a tile needs one descriptor per row, or a new `stride` field.

---

## 8. In-C generator or a separate script?

| | Generator in the ARM C code (recommended) | Separate script (Python or C) |
|---|---|---|
| Addresses | Read directly from the linker-placed arrays | Only works for fixed `#define` addresses |
| Sizes | Pass M, K, N in the call | Regenerate when they change |
| Output | `prog[]` at run time | A file such as `prog.h` |

A separate script is still useful for checking and debugging: a Python model can compare the
instruction stream against NumPy, and a disassembler can turn a `prog[]` dump back into
readable names. Plain C also compiles on a PC, so the generator can be tested there first.

---

## 9. Summary

1. The SIMD instructions are not compiled. A generator function on the ARM builds them.
2. Generate and load are separate steps. Start and wait come after.
3. Completion and errors are read from `STATUS` and `ERR_CODE`.
4. The compute opcodes and a repeat mechanism have to be defined before matmul works.
