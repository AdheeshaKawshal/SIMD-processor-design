# sw_app: software for the 16-PE SIMD processor

Bare-metal C for the Zybo Z7-10 (ARM Cortex-A9).

| File | Contents |
|---|---|
| `accel.h` | Library declarations, instruction builders, hardware limits |
| `driver.c` | Register access: load a program, start, wait, `GO`, errors |
| `ops.c` | Program building and one-call operations (`simd_vadd`, `simd_mmul`, ...) |
| `benchmark.c` | Application 1: times every operation against the ARM |
| `tiling.c` | Application 3: operations on data larger than the local buffers, cut into tiles |
| `aec/` | Application 2: acoustic echo canceller with test audio, two versions of the processor program and measured results, see [aec/README.md](aec/README.md) |

Contents of `aec/`:

| File | Contents |
|---|---|
| `aec_main.c` | The board application |
| `dtd.c`, `dtd.h` | Double-talk detector |
| `make_test_data.py` | Makes the echo and microphone audio |
| `prepare_audio.py` | Makes the input file for the board |
| `show_results.py` | Makes the output audio and the graph |
| `data/far_end.wav` | Far-end reference |
| `data/echo.wav` | Echo of the far end |
| `data/near_end.wav` | Near-end speech |
| `data/microphone.wav` | Echo, near-end speech and noise |
| `run/audio_in.bin` | Input to the board |
| `run/audio_out.bin` | Output from the board |
| `run/cancelled.wav` | Echo-cancelled audio |
| `run/aec_result.png` | Result graph |

## Requirements

- Vivado / Vitis 2024.2
- A hardware platform (`.xsa`, with bitstream) built from the current 16-lane RTL
- For transpose (`MTRANS`): a bitstream built from RTL that includes it.
  On an older bitstream the transpose rows stop with processor error code 1 (illegal opcode)
- A serial terminal at **115200 baud**

## Set up Vitis (once)

1. Create a **platform component** from the `.xsa` (standalone, `ps7_cortexa9_0`) and build it.
2. Create an **empty application** on that platform for each program. Each has its own `main()`, so do not mix them.

| Application | Files to add to its `src` folder |
|---|---|
| `bench_app` | `accel.h`, `driver.c`, `ops.c`, `benchmark.c` |
| `tile_app` | `accel.h`, `driver.c`, `ops.c`, `tiling.c` |
| `aec_app` | `accel.h`, `driver.c`, `ops.c`, `aec/aec_main.c`, `aec/dtd.c`, `aec/dtd.h` |

3. Set compiler optimisation to **None (-O0)** and build.

Vitis uses its own copies of the files. After changing a file here, copy it again and rebuild.

## Run the benchmark

1. Connect the board and open the serial terminal.
2. Run `bench_app` with FPGA programming enabled.
3. The table prints these columns (times in ns):

| Column | Meaning |
|---|---|
| ARM | Plain C on the Cortex-A9, caches on |
| SIMD run | `START` to `DONE` |
| SIMD total | Cache flush, program write, run and cache invalidate |
| speed-up | ARM / SIMD total |
| check | `ok` when the hardware result equals the ARM result |

It ends with `ALL CHECKS PASSED`. Sizes are set at the top of `benchmark.c`.

`MTRANS` is measured from 4 x 4 to 128 x 128. Its check also requires the padding of the result to be 0.

## Run the tiling application

Run `tile_app` like the benchmark. The 256 x 256 case takes a while on the ARM alone.

| Operation | Sizes | How it is tiled |
|---|---|---|
| VADD | 32K, 64K, 128K elements | Blocks of 16384 elements (one full buffer) |
| VDOT | 32K, 64K, 128K elements | One dot product per block, partial results added by the ARM |
| MMUL | 128 x 128, 256 x 256 | 64 x 64 result tiles, loaded with `SET_STRIDE`; for 256, partial tiles are merged with `MADD` |

| Column | Meaning |
|---|---|
| ARM | Plain C, no tiling, rounding once (us) |
| SIMD | The whole tiled operation with cache handling (us) |
| max diff | Largest difference from rounding once, in LSB: partial results are rounded separately |
| check | `ok` when the result equals an ARM reference that rounds in the same places |

The library functions do not tile by themselves; the tiling is done in `tiling.c`.

## Using the library

- `simd_mtrans(a, r, rows, cols)`: `r` (cols x rows) becomes the transpose of `a`. Source and result must each fit
  one buffer, with their own row padding.

- DDR arrays must be aligned to 32 bytes: `__attribute__((aligned(32)))`.
- Every matrix row is padded to a multiple of 16 elements: `SIMD_PITCH(cols)`.
- An operand must fit one local buffer (1024 words of 16 elements).
- Vectors longer than 2047 elements must be a multiple of 1024.
- The one-call functions handle the cache. If you build programs yourself, flush the inputs before `START` and
  invalidate the result before reading it.
