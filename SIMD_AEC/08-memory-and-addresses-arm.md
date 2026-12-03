# Memory and Addresses on the ARM Side

## Scope

This document explains where the data of an application lives in DDR, who decides the
addresses, and how those addresses get into the SIMD instructions. It covers the ARM side
only (bare-metal Vitis standalone on the Zynq-7000).

Companion document: `07-instruction-generation.md` (the generator, loader and status checks).

---

## 1. Big picture

```
 ARM (PS) ---- writes A, B in ----> DDR <---- DMA reads A, B ---- SIMD processor (PL)
          <--- reads C from ------      <---- DMA writes C -----
```

- DDR is shared by the ARM and the PL, and data moves only through DDR.
- The ARM decides the layout. The hardware only follows the addresses and sizes it is given in
  the descriptors (`SET_DDR_HI/LO`, `SET_SHAPE`).
- The hardware does not check them. A wrong address silently reads or writes whatever is there.

---

## 2. Static arrays and the linker

### 2.1 Static arrays

```c
static int16_t A[M*K] __attribute__((aligned(64)));
static int16_t B[K*N] __attribute__((aligned(64)));
static int16_t C[M*N] __attribute__((aligned(64)));
```

A static (or global) array gets **one fixed address for the whole run**. Writing to it again
replaces the old values in the same place. There is no history and no second copy. This is
what the DMA needs: the address given to the PL stays valid while the PL works.

### 2.2 Who chooses the address: the linker

```
main.c  --compiler--> main.o  --+
dma.c   --compiler--> dma.o   --+--> linker --> program.elf --> loaded on the ARM
libraries (Xilinx drivers) -----+        ^
                                         |
                                  linker script (lscript.ld)
```

- **Compiler.** Turns each `.c` file into an object file. It does not know final addresses, so
  where the code uses `A` it leaves a blank placeholder plus a note ("fill in the address of A").
- **Linker.** Runs after the compiler and sees all the pieces. It lays everything out following
  the linker script, chooses every address, and fills in the blanks.
- **Linker script (`lscript.ld`).** Describes the memory: where DDR is, which sections go where
  (code, data, stack, heap) and their sizes.

The compiler and linker are the same tools run in two steps. Vitis performs both when you press
Build. The result can be seen in the map file (add `-Wl,-Map=out.map` to the link options).

### 2.3 Same name in two files

| Declaration | Same name in two files | Result |
|---|---|---|
| local variable | allowed | separate (stack) |
| `static` global | allowed | separate, two addresses |
| plain (non-static) global in both | not allowed | linker error "multiple definition" |
| global in one, `extern` in the other | allowed | one shared variable |

`static` at file level means "private to this file". A non-static global is visible to other
files through `extern`. Make buffers `static` unless several files must share them.

### 2.4 Static, stack and heap

| | Static / global | Stack (local) | Heap (`malloc`) |
|---|---|---|---|
| Address chosen | Linker, at build time | Run time, automatic | Run time, by `malloc` |
| Lifetime | Whole run | Until the function returns | Until `free` |
| Size | Fixed at build time | Small (set in linker script) | Chosen at run time |
| Safe for DMA | Yes | No (memory reused after return) | Yes, if kept allocated |

- The linker script reserves the stack and heap regions (`_STACK_SIZE`, `_HEAP_SIZE`). It does
  not place individual locals or `malloc` blocks.
- A large local array can overflow the small stack and corrupt neighbouring data silently.
- `static` inside a function makes that array fixed-address like a global.
- Reserved does not mean protected: any code or DMA with the address can overwrite it, and
  out-of-range writes (`A[L]`) corrupt the next object. Keep the descriptor sizes within the
  array sizes.

---

## 3. Getting an address in C

```c
uint32_t a = (uint32_t)A;          // address of the first element, as a plain number
uint32_t a = (uint32_t)&A[0];      // the same, written out
uint32_t a2 = (uint32_t)&A[2];     // address of slot 2 (start + 4 bytes for int16_t)
```

| Expression | Meaning |
|---|---|
| `A` (array name) | the address where the array starts (array-to-pointer decay) |
| `&A[i]` | the address of slot `i` |
| `A[i]` | the **data** in slot `i` |
| `int16_t *p` | a pointer: a variable that holds an address |
| `*p` | the data at that address |
| `(uint32_t)` | a cast: reads the pointer as a plain 32-bit number |

Rules of thumb:
- To **put an address in an instruction**, use a number (`uint32_t`), no star.
- To **read or write data through an address**, use a pointer and `*p` or `p[i]`.
- `uint32_t *a = (uint32_t)A;` is a type mismatch. Use `uint32_t *a = (uint32_t *)A;` if you want
  a pointer.
- `volatile` is for hardware registers (`*(volatile uint32_t *)0x40000080`), so the compiler
  performs every read and write. `Xil_In32/Xil_Out32` already use it. It is not for the DMA
  buffers; use the cache calls for those.

---

## 4. From address to instruction

The linker picks the address at build time. The generator builds the instruction words at run
time, after that address exists.

```
build time:  linker picks A = 0x00105A40, patches it into the ARM code
run time:    a = (uint32_t)A                       -> 0x00105A40
             prog[0] = INSTR(SET_DDR_HI, 0, a >> 16)       -> 0x0010
             prog[1] = INSTR(SET_DDR_LO, 0, a & 0xFFFF)    -> 0x5A40
             copied into the PL instruction memory
```

A `const` instruction table cannot do this with a linker-placed array: the compiler and linker
can place a whole address, but cannot shift or mask it into two halves in an initializer. So
`prog[]` is filled by code at run time. A constant table works only with a fixed `#define`
address (as `sw/test.c` does with `A_ADDR 0x10000000u`). With a fixed address you must make sure
nothing else uses that range; linker-placed arrays guarantee that for you.

---

## 5. Virtual versus physical addresses

The hardware needs **physical** addresses.

**Bare metal (Vitis standalone), which is what this project uses:**
- The C pointer is the physical address. Virtual equals physical (identity mapping).
- The MMU is on, but only to control memory attributes. On the Cortex-A9 the data cache works
  only with the MMU enabled, because the cache attributes live in the translation table. The
  startup code builds a 1:1 table and marks DDR as cacheable, and the PL register range as device
  memory.
- There is one program that owns the whole machine, and the linker already places everything, so
  there is no need to translate addresses.

**Linux on the ARM (not used here):**
- Pointers are virtual, and the kernel can place or move pages anywhere. `(uint32_t)A` is not what
  the DMA needs, and a `malloc` buffer may not be physically contiguous.
- Use a physically contiguous buffer and its real address: a reserved region through `/dev/mem`,
  `udmabuf`, a CMA allocation, or PYNQ's `allocate(...).physical_address`.

| Situation | Address passed to `SET_DDR_*` |
|---|---|
| Bare metal | The C pointer, `(uint32_t)A` |
| Linux | The physical address from the allocator, never the pointer |

Because the generator takes the addresses as arguments, moving to Linux later only changes where
the addresses come from.

---

## 6. Data layout in DDR

### 6.1 Element format and packing

- Elements are Q1.15 `int16_t`: the integer value divided by 32768, so 0.5 is stored as 16384.
  Convert real values with `(int16_t)(x * 32768)` (clamp to -32768..32767).
- One 64-bit word holds 4 elements, one per PE lane. The lane order is assumed to be lane k at
  bits `[16k+15:16k]`, but this has not been checked against the RTL.
- Each matrix starts 8-byte aligned (64 is better, one cache line) and its width is padded with
  zeros to a multiple of 4.

### 6.2 Row-major and column-major

For a matrix with `R` rows and `Cc` columns:

```c
A[r * Cc + c]      // row-major:    each row contiguous
A[c * R  + r]      // column-major: each column contiguous
```

Any layout is possible, because DDR does not care. The layout decides which elements share a
64-bit word and which vectors are contiguous (what the DMA can fetch in one block).

| Mode | A | B |
|---|---|---|
| Dot product per output element | row-major | column-major (column j contiguous) |
| Broadcast A, 4 columns of B per word | row-major | row-major |

- A column-major matrix is the same bytes as the row-major version of its transpose. Treating
  column-major data as row-major gives the transposed matrix with no error.
- **If upstream data is row-major,** use the broadcast mode: no transpose is needed. Transposing B
  costs `K*N` copies on the ARM once, which is small if B is reused, but significant for a single
  small multiply.
- Row-major is the default for C, C++, NumPy, PyTorch, TensorFlow, ONNX, images and CSV.
  Column-major is used by MATLAB, Fortran, Julia, R, BLAS/LAPACK and Eigen. Check the producer
  (and any row padding / channel order such as CHW versus HWC) with a small known test.

### 6.3 Element address formulas (row-major, `W` columns)

```
element (r, c)   at   base + 2 * (r*W + c)  bytes          lane = c mod 4
word index of (r, c)  =  r*(W/4) + c/4
```

For the matmul descriptors: A is `M` rows of `K/4` words, B is `K` rows of `N/4` words, C is `M`
rows of `N/4` words.

---

## 7. Cache coherence

The DMA reads and writes DDR directly. The ARM cache can hold different copies.

| When | Do |
|---|---|
| After the ARM fills `A` and `B`, before START | Flush: `Xil_DCacheFlushRange` |
| Before reading `C` after done | Invalidate: `Xil_DCacheInvalidateRange` |
| Before START, for `C` | Flush too, so no dirty line of `C` is written back over the result |

- Do not flush the result range after the run, because that writes stale cached lines over the
  results.
- Do not write to `A`/`B` while the PL is loading them, and do not read `C` before STATUS says
  done. `WAIT` in the SIMD program makes "done" mean the data is already in DDR.
- If the producer of the input is hardware that writes DDR directly, invalidate before reading it.
  If the ARM writes data that the next stage reads by DMA, flush after writing.
- A non-cacheable region avoids the cache calls but is slower.

---

## 8. Getting results back to the C program

```
ARM sets descriptor d2 = &C  (before the run)
PL computes -> result memory -> VSTORE -> output DMA -> DDR at &C
ARM waits for done, invalidates the cache, reads C[]
```

The ARM learns the run is finished only by polling `STATUS` (there is no interrupt output in the
RTL yet).

---

## 9. Where the values for A and B come from

Once the values are in the arrays in DDR, the rest of the flow is identical, whatever the source.

| Source | How the ARM gets it |
|---|---|
| Written in code | Typed in, or generated by a loop |
| Built into the program | A Python script converts a file to a C header (`data.h`), then `memcpy` or direct initializer. Also writes the expected result for checking. |
| SD card | Read at run time with FatFs |
| From the PC | Sent over UART or Ethernet into the array |
| External device | Through its driver (for AEC, audio samples from the Zybo codec via I2S; `x` and `d` signals) |

### Data from an upstream pipeline stage

The ARM becomes a middle stage:

```
upstream -> [input buffer in DDR] -> ARM: prepare, run SIMD, collect -> [output buffer] -> downstream
```

1. Wait until the upstream stage signals "buffer full" (interrupt, flag or driver call).
2. Take the buffer; invalidate the cache if the producer was hardware writing DDR.
3. Reshape and convert: Q1.15 scaling, layout, padding; for a CNN layer, im2col so the
   convolution becomes a matrix multiply.
4. Flush, point the SIMD program at the buffers, start, wait.
5. Invalidate, read the result, post-process (activation, pooling), hand it on.
6. Repeat.

Use two buffers (ping-pong) so the producer fills one while the ARM processes the other. Each
buffer is still a fixed address. In a CNN, the output buffer of layer N is the input buffer of
layer N+1, and weights are loaded once at start-up.

### The AEC case

`w`, `xwin` and `part` are static arrays with fixed addresses. The program is loaded once, and each
sample only rewrites the contents, shifts the window, flushes, sets START and reads the partial
sums. The address instructions do not change.

---

## 10. Scratchpad memory (optional speed-up)

A scratchpad is a small fast on-chip memory managed by software, with no hardware replacement and
no coherence problems. On the Zynq the PS has 256 KB of on-chip memory (OCM) that can be used this
way, and the PL can also use block RAM (the SIMD banks already behave like scratchpads). Moving a
small hot buffer such as the AEC window to OCM needs only a linker change. Verify in the Zynq TRM
that the PL's DMA ports can reach OCM before relying on it.

---

## 11. Checklist

- [ ] Buffers are `static`, aligned (8 minimum, 64 preferred), and big enough for the descriptor sizes.
- [ ] Widths padded to a multiple of 4; values scaled to Q1.15 and clamped.
- [ ] Layout matches the mode (row-major for the broadcast matmul).
- [ ] Addresses taken as `(uint32_t)array` and split into `SET_DDR_HI/LO` at run time.
- [ ] Cache flushed before START and invalidated before reading the result.
- [ ] Buffers untouched while the PL is running.
- [ ] Status polled, with a timeout, and `ERR_CODE` checked.
