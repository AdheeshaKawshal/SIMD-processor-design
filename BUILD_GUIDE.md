# Build and run guide

A SIMD processor in the programmable logic (PL) of a Zynq-7000 (`xc7z010clg400-1`), driven by the ARM (PS)
through an instruction memory. Three AXI DMAs move the data between DDR and two input buffers and one output
buffer. Elements are 16-bit Q1.15, 16 per 256-bit word. Operations: `VADD VSUB MADD MSUB VMUL VMUL.S VDOT MMUL MTRANS`.

Everything needed to rebuild the hardware, simulate it and run the software is in this folder.

## What is in the folder

| Path | Contents |
|---|---|
| `SIMD_system_wrapper.xsa` | **Ready-made hardware platform with the bitstream** (updated, built from the current `rtl/`). Use it to skip steps 1 and 2 and go straight to Vitis (step 4) |
| `ADS_report.pdf` | Project report |
| `build_project.tcl` | **One script that builds the whole Vivado project** (RTL, block RAMs, block design, wrapper, simulation sources) |
| `simd_projectv2.tcl` | The block design `SIMD_system` (read by `build_project.tcl`, do not run it by itself) |
| `rtl/` | The design (SystemVerilog / Verilog). `rtl/create_ips.tcl` creates the four block RAM IPs |
| `sim/` | Testbenches: `simd_program_tb.sv`, `agu_tb.sv`, `dpu_corner_tb.sv`, `simd_jump_tb.sv`, `decoder_tb.sv`, `decoder_jump_tb.sv` |
| `firmware/` | Bare-metal C for the ARM (Vitis): the library (`accel.h`, `driver.c`, `ops.c`), the two applications `benchmark.c` and `tiling.c`, and `aec/` (the echo canceller application with its PC scripts and test audio) |

```
SIMD_package/
  README.md
  BUILD_GUIDE.md
  figures/
  ADS_report.pdf
  SIMD_system_wrapper.xsa
  build_project.tcl
  simd_projectv2.tcl
  rtl/        AGU.sv  DFU.sv  DPU.sv  dpu_pe.sv  dpu_controller.sv  desc_table.sv  decoder.sv
              memory_design.sv  stream_upsizer.sv  stream_downsizer.sv  host_interface.sv
              axil_dma_cfg_master.sv  SIMD_wrapper.sv  SIMD_top.v  create_ips.tcl
  sim/        simd_program_tb.sv  agu_tb.sv  dpu_corner_tb.sv  simd_jump_tb.sv
              decoder_tb.sv  decoder_jump_tb.sv
  firmware/   README.md  accel.h  driver.c  ops.c  benchmark.c  tiling.c
    aec/      README.md  aec_main.c  dtd.c  dtd.h  prepare_audio.py  make_test_data.py
              show_results.py  m.txt
      data/   far_end.wav  microphone.wav  echo.wav  near_end.wav
      run/    audio_in.bin  audio_out.bin  cancelled.wav  aec_result.png  (created by the scripts)
```

## Requirements

- Vivado and Vitis **2024.2**. Tested on this version only (Vivado 2024.2 and Vitis 2024.2). `build_project.tcl` only prints a warning on another version and carries on, but the IPs it uses are pinned to 2024.2 versions (processing_system7 5.5, axi_dma 7.1, smartconnect 1.0, blk_mem_gen 8.4), so other versions are not supported
- Zybo Z7-10 board, USB cable (JTAG and serial), serial terminal at **115200 baud**
- Python 3 with `numpy`, `scipy`, `matplotlib` (only for the echo canceller audio)

---

## 1. Build the hardware project

Open a command prompt (Vivado on the path) and run, from any folder:

```
vivado -mode batch -source <package>/build_project.tcl
```

`<package>` is this folder. The project is created in `<package>/vivado_proj/`. To put it somewhere else:

```
vivado -mode batch -source <package>/build_project.tcl -tclargs C:/some/folder
```

Or in the Vivado Tcl console: `source <package>/build_project.tcl`.

What the script does:

1. creates the project `SIMD_processor` for `xc7z010clg400-1` (Zybo board part if its files are installed)
2. adds `rtl/*.sv` and `rtl/*.v`
3. runs `rtl/create_ips.tcl`: `blk_mem_gen_0` (input buffer A), `_1` (output buffer), `_2` (input buffer B) and
   `_3` (instruction memory). The IP names are fixed, the RTL instantiates them by name
4. builds the block design `SIMD_system` (Zynq PS, three AXI DMAs, SmartConnects, `SIMD_top`, reset)
5. makes the HDL wrapper `SIMD_system_wrapper` and sets it as the top module
6. adds `sim/*.sv` to the simulation set (top: `simd_program_tb`)

When it prints `build_project: done`, the project is ready: `vivado_proj/SIMD_processor.xpr`.

The script generates the IP output products and the block design but does **not** run synthesis or implementation, so it is quick (a few minutes, mostly the IP generation; not measured). Synthesis, implementation and the bitstream (section 2) are the long part and take the longest of all the steps.

## 2. Generate the bitstream and the hardware platform (XSA)

**You can skip steps 1 and 2** if you only want to run the software: `SIMD_system_wrapper.xsa` in this folder is the updated, ready-made platform. It contains the bitstream (`SIMD_system_wrapper_v20.bit`), the Zynq initialisation files (`ps7_init.*`) and the hardware description (`.hwh`), and it is what Vitis needs to create the platform and program the FPGA. Rebuild it yourself (below) only after you change anything in `rtl/` or the block design, because the XSA does not follow those changes.

In the GUI: **Generate Bitstream**, then **File > Export > Export Hardware** (include bitstream). Or in batch:

```
vivado -mode batch -source make_bitstream.tcl
```

with a file `make_bitstream.tcl` containing:

```tcl
open_project <package>/vivado_proj/SIMD_processor.xpr
launch_runs impl_1 -to_step write_bitstream -jobs 8
wait_on_run impl_1
write_hw_platform -fixed -include_bit -force <package>/SIMD_system_wrapper.xsa
```

The XSA is the input of Vitis (step 4).

## 3. Simulate (optional, no board needed)

In the project, choose the testbench as the simulation top and run it. In the Tcl console:

```tcl
set_property top agu_tb [get_filesets sim_1]
launch_simulation
run all
```

| Testbench | Tests | Pass message |
|---|---|---|
| `simd_program_tb` | The whole wrapper with behavioural DMA models. Every instruction. By default (`SMOKE = 1` near the top) each operation runs **once** (scalar, vector, matrix cases) for a quick overview. Set `SMOKE = 0` for the full regression list with random stalls, tiles, write-back and error programs | `*** TEST PASSED` |
| `agu_tb` | The AGU with the real descriptor table: footprint unit, loads, strided transfers, stores, busy channels, errors, `flags_clr` | `*** AGU TEST PASSED` |
| `dpu_corner_tb` | The DPU datapath alone (`DPU.sv`, `dpu_pe.sv`, `dpu_controller.sv`; no BRAM models), driven like the DFU drives it, with corner cases the system tests cannot reach: lane wrap-around of add / subtract, rounding at the exact half points, the 48-bit accumulators and adder tree (checked against a 64-bit reference), bubbles in the middle of an accumulation, matmul words of K = 1, 15, 16, 17 ... steps back to back, transpose gather, operation changes from one cycle to the next. Runs 6 configurations (16 / 4 / 2 / 1 PEs, Q1.15 / Q8.8 / ..., rounding on / off); the first is the hardware build. `+seed=<n>` changes the random numbers | `*** TEST PASSED: 6 DPU configurations ***` |
| `simd_jump_tb`, `decoder_tb`, `decoder_jump_tb` | Decoder and `JUMP` / `WAIT` loops | see each file |

Failures print `ERROR: ...` lines and the run ends with a `FAILED` line.

## 4. Build the software (Vitis)

1. Create a **platform** from `SIMD_system_wrapper.xsa` (the one in this folder, or the one you exported in step 2; standalone, `ps7_cortexa9_0`) and build it.
2. Create an **empty application** on that platform for each program. Each has its own `main()`, so do not mix them:

| Application | Files to add (all under `firmware/`) |
|---|---|
| `bench_app` | `accel.h`, `driver.c`, `ops.c`, `benchmark.c` |
| `tile_app` | `accel.h`, `driver.c`, `ops.c`, `tiling.c` |
| `aec_app` | `accel.h`, `driver.c`, `ops.c`, `aec/aec_main.c`, `aec/dtd.c`, `aec/dtd.h` |

3. Set the compiler optimisation to **None (-O0)** and build. Vitis uses its own copies of the files: copy again
   after any change.

More detail: `firmware/README.md`.

## 5. Run on the board

Connect the board, open the serial terminal (115200 baud), then run the application from Vitis **with FPGA
programming enabled**.

- `bench_app`: times every operation against the ARM and checks the result. Ends with `ALL CHECKS PASSED`.
- `tile_app`: operations larger than the local buffers, cut into tiles.

**Program the FPGA again before every run of `aec_app`:** its processor program is a loop that never ends.

## 6. Acoustic echo canceller (`aec_app`)

The audio is processed twice (ARM alone, ARM + SIMD processor), the outputs are compared sample by sample, and
the times are printed. The board has no file system, so the audio goes in and out of DDR over JTAG. The
double-talk detector runs on the ARM; the filter runs in the processor.

**1. PC terminal**, in `firmware/aec/` (creates `run/audio_in.bin`):

```
python prepare_audio.py                       version 2: e and g on the ARM (default, faster)
python prepare_audio.py --eg-on-simd          version 1: e and g in the processor
python prepare_audio.py --taps 256 --mu 0.02  other filter lengths (a multiple of 16, at most 1024)
```

**2. Vitis:** run `aec_app` with FPGA programming enabled. The serial terminal asks for the audio.

**3. XSCT console**, when it asks:

```tcl
connect
targets -set -filter {name =~ "*Cortex-A9*#0"}
stop
dow -data {<package>/firmware/aec/run/audio_in.bin} 0x10000000
con
```

**4. Serial terminal:** press any key. Wait for `FINISHED`; the line before must be `PASS` and
`outputs that differ 0`.

**5. XSCT console**, read the result back (`240000` is for 60 s; the program prints the exact command):

```tcl
stop
mrd -bin -file {<package>/firmware/aec/run/audio_out.bin} 0x12000000 240000
```

**6. PC terminal**, in `firmware/aec/`:

```
python show_results.py
```

Listen to `run/microphone.wav` (with echo), then `run/cancelled.wav`. The graph is `run/aec_result.png`.

The time per sample must stay under 125000 ns (real time at 8 kHz).
