# 16-PE SIMD Processor on Zynq-7000

A configurable SIMD processor in the FPGA fabric of a Zybo Z7-10 (`xc7z010clg400-1`). The ARM writes a short
program, and the processor moves the data from DDR, computes on 16 elements per clock cycle and writes the result
back.

[Project report](ADS_report.pdf) · [Build and run guide](BUILD_GUIDE.md) · [Software](firmware/README.md) ·
[Echo canceller](firmware/aec/README.md)

## At a glance

| | |
|---|---|
| Processing elements | 16, one DSP slice each |
| Data | 16-bit fixed point (Q1.15 by default), 48-bit accumulators |
| Operations | `VADD` `VSUB` `VMUL` `VMUL.S` `VDOT` `MADD` `MSUB` `MMUL` `MTRANS` |
| Buffers | Two input and one output, 1024 words of 256 bits each |
| Data transfer | Three AXI DMAs, controlled by the processor |
| Program | 32-bit instructions, up to 512 |
| Clocks | PL 50 MHz, ARM 650 MHz |

## Architecture

![Micro-architecture of the SIMD processor](figures/microarchitecture.png)

| Block | Role |
|---|---|
| Host interface | AXI4-Lite registers and instruction memory |
| Decoder | Fetches the instructions and hands out the work |
| Descriptor table | Address, shape and status of each operand |
| AGU | Programs the DMAs |
| DFU | Reads the buffers and checks that the data is ready |
| DPU | 16 processing elements |

### Processing element

<p align="center">
  <img src="figures/dpu_pe.png" alt="Processing element" width="500">
</p>
## Instruction set

![Opcode map](figures/isa_opcodes.png)

<details>
<summary><b>Instruction formats and descriptors</b></summary>

![Instruction formats](figures/isa_formats.png)

![Descriptor format](figures/desc_format.png)

</details>

<details>
<summary><b>Host interface, registers and decoder states</b></summary>

![Host interface](figures/csr_architecture.png)

![Control and status registers](figures/csr_registers.png)

![Decoder state machine](figures/decoder_fsm.png)

</details>

## Performance

Speed-up over the ARM Cortex-A9. Values above the dashed line mean the processor is faster.

![Speed-up over the ARM](figures/benchmark_speedup.png)

Small operations are faster on the ARM, because setting up the transfers costs more than the computation saves.

### Data larger than the buffers

Large operations are cut into tiles by the software.

![Tiled matrix multiplication](figures/tiling.png)

## Application: acoustic echo cancellation

An adaptive LMS filter removes the echo of the far-end voice from the microphone signal, with a double-talk
detector on the ARM.

![Echo canceller result](firmware/aec/run/aec_result.png)

| Filter weights | 64 | 256 | 1024 |
|---|---|---|---|
| Speed-up over the ARM alone | 1.11 | 2.10 | 3.54 |

Listen: [microphone with echo](firmware/aec/data/microphone.wav) ·
[after cancellation](firmware/aec/run/cancelled.wav)

## Quick start

1. Create a Vitis platform from `SIMD_system_wrapper.xsa` (hardware and bitstream are ready).
2. Make an application with `accel.h`, `driver.c`, `ops.c` and `benchmark.c` from `firmware/`, optimisation `-O0`.
3. Run it on the board and open a serial terminal at 115200 baud.

To rebuild the hardware or run the simulations, follow the [build and run guide](BUILD_GUIDE.md).

## Repository

| Folder | Contents |
|---|---|
| `rtl/` | SystemVerilog design |
| `sim/` | Testbenches |
| `firmware/` | ARM library, benchmark, tiling and echo canceller |
| `figures/` | Images used in this README |

## Team

EN4021, University of Moratuwa

| Member | Contribution |
|---|---|
| Anuradha D.M.B.P. | Data Fetching Unit, memory subsystem |
| Attanayake A.Y. | Data Processing Unit |
| Dharmadhasa M.A.A.K. | Memory subsystem, software drivers, echo cancellation application |
| Dineshara M.C. | Host interface, instruction decoder, software drivers, testing application |

All members worked on the micro-architecture design and testing.
