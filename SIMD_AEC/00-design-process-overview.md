# Design Process Overview — Configurable SIMD Processor Array (4 PEs)

## Project context

This design targets the ADS Project 2026 specification: a configurable, FPGA-based
SIMD processor array coupled to an ARM application processor on a Zynq-style SoC,
evaluated across architecture (30%: parameterization, scalability, throughput
optimisation such as pipelining, throughput vs. resource utilisation), RTL
implementation (25%), verification (15%), and SoC design + demo (30%, split into C
drivers, DMA initialisation/streaming, and a working demo). The project window is
1.5 months with a 4–5 person team.

## Current focus: satisfy the project requirements first

The design is currently being settled against the **project requirements** (the
scalar/vector/matrix operation table, the ≥2 PE array, PS coupling, DMA through main
memory, instruction loading over OCM/AXI-GP, completion/exception interrupts), **not
against a specific application**. LMS acoustic echo cancellation remains the intended
demonstration application, and its documents (`01-application-and-algorithm.md`, the
Python reference models in `AEC/`) are kept, but no architecture decision below is
justified by AEC alone. Application-specific features (`WUPD`, `SHIFT`, the
double-talk detector) are carried as optional extras and will be revisited when the
demo application is fixed.

## Methodology: discussion-first, bottom-up design

```
Requirements  →  Required Operations  →  PE / array  →  ISA  →  Code generator  →  Instruction memory
```

Each stage is settled through discussion before the next, and every decision states
*why*, not just *what*. The PE is kept "just a simple ALU with an accumulator"; anything
above that is pushed to the program and the ARM-side code generator.

## High-level architecture summary

```
        Main Memory (DDR)
              │
    ┌─────────┴──────────┐
    │   Application       │   ← ARM Cortex-A9 (PS side)
    │   Processor (PS)    │
    └─────────┬───────────┘
        AXI-Lite (CSR regs, instruction memory, config regs)
              │
┌─────────────┴─────────────────────────────────────────────────┐
│                     SIMD Processor (PL)                         │
│                                                                   │
│  Instruction Memory → Fetch (PC) → Decoder                       │
│                                  │                                │
│  Config regs ↔ Address Generation Unit (AGU)   SIMD Controller    │
│                   │      │      │                  │  (op, mask)   │
│        Input A DMA  Input B DMA  Output DMA    PE Controller     │
│              │           │            ▲              │            │
│        Memory bank A  Memory bank B  Result memory   │            │
│              └─ Data Fetch Unit ─┘        ▲           │            │
│              Vector A bus / Vector B bus  │           │            │
│                 PE0  PE1  PE2  PE3 ──OUTPUT──┘                  │
│            └ fixed Ext-out→Ext-in wires + 1 mux (reduction) ┘    │
│                                                                   │
│  Interrupt line → PS (completion / exception)                     │
└───────────────────────────────────────────────────────────────────┘
```

Key points of the current architecture:

- **4 PEs** (`PE_COUNT` is a parameter), each a simple ALU (ADD/SUB/MUL) with a 48-bit
  accumulator. 4 was chosen to match the data path: one 64-bit AXI-HP port delivers 4
  Q1.15 elements per cycle, so 4 PEs consume one port per operand; more PEs would sit
  idle on streamed kernels (reasoning in `04-pe-design-local-accumulate.md`).
- **Local accumulation**: a dot product accumulates inside each PE with no cross-PE
  traffic; only at the end are the 4 accumulators summed by the PEs themselves through a
  2-step tree over fixed wires and one mux. **No adder tree.**
- **Streaming data movement**: instructions (`VLOAD`, `VSTORE`, `SLOAD`, `SSTORE`) drive
  an AGU and DMA controllers that move vectors/scalars between DDR and small per-PE
  local memories.
- **Control plane**: AXI-Lite CSRs (`START`, `START_PC`, `PROG_LEN`, `STATUS`, …) and
  instruction memory; a completion/exception interrupt back to the PS.

This satisfies the project's mandatory structural requirements directly: ≥2 PEs (4
provided, `PE_COUNT` parameterised), coupling to the ARM application processor, data
movement via DMA through main memory, instruction loading via the PS-facing control
path, and an interrupt line for completion/exception signalling.

## Decisions so far (and what is still open)

Settled:

- Design against the project requirements first; the LMS application is deferred.
- `PE_COUNT = 4` (parameter), local accumulation, reduction through the PEs' own ALUs, no
  adder tree; cross product excluded.
- 32-bit instruction word; control/status registers as drawn.
- Matrix multiply first version: software-transposed B, every C element a dot product of
  two contiguous rows; strided transpose kept in the hardware; tiling throughout.
- Double-buffered dual-port BRAM banks; DMA transfers sized by bank capacity, not by PE
  count.

Direction, not yet specified: controller-side loop engine so one command covers a whole
vector or row sweep (`05-isa-design-local-accumulate.md`, "Loops and program length").

Open: bank depth and organisation, scalar-broadcast addressing, `SSTORE`/`SHIFT`/
`PE_EXPORT` semantics, 48→16-bit narrowing policy, reduction pipeline depth, AXI-HP port
arrangement, and the diagrams that no longer match (`PE_Array_Architecture.png`,
`ISA_Compute.png`).

## Document index

| File | Contents |
|---|---|
| `01-application-and-algorithm.md` | Demonstration application (single-mic LMS AEC), LMS derivation, double-talk argument. Written for a 4-PE, 256-tap design; currently **deferred** |
| `02-required-operations.md` | How each project-required operation is realised on this architecture |
| `03-numeric-format.md` | Q1.15 storage, 48-bit accumulator, guard-bit budget, DSP48E1 alignment |
| `04-pe-design-local-accumulate.md` | **(current default)** PE, 4-PE array, local accumulation, reduction tree through the PEs |
| `05-isa-design-local-accumulate.md` | **(current default)** 32-bit instruction format, opcode table, sequences, CSRs |
| `06-top-level-architecture.md` | SoC-level integration: AGU, DMA, banks, CSRs, interconnect, spec compliance mapping |
| `04-pe-design-with-adder-tree.md` / `05-isa-design-with-adder-tree.md` | Superseded alternative: dedicated adder tree, 4 PEs |
| `04-pe-design-no-adder-tree.md` / `05-isa-design-no-adder-tree.md` | Superseded alternative: reduction interleaved with accumulation, 4 PEs, `a_sel`/`b_sel` feedback |

## PE/ISA design: three documented variants

All three cover the same operations; they differ in how the cross-PE reduction (dot
product) is implemented.

| Variant | Reduction | Extra hardware | Cost of a dot product of `N` elements |
|---|---|---|---|
| **4 PEs, local accumulate (current)** | PEs accumulate locally; one `DOT_RED` sums the 4 accumulators in a 2-step tree over fixed wires | 3 fixed wires, 1 mux, a small step counter | `ceil(N/4)` instructions + one fixed ≈5-cycle reduction |
| 4 PEs, adder tree | Combinational tree after the array, sums every pass | adder tree + running sum in Result memory | `ceil(N/4)` instructions, no reduction stall |
| 4 PEs, no adder tree (earlier form) | Register feedback network, reduction as ordinary `ADD` instructions | `a_sel`/`b_sel` muxes | `ceil(N/4) + 2` instructions |

All three now have the same lane count, so the comparison is purely about the reduction.
The current choice trades a small fixed per-dot-product latency (≈5 cycles) for the
smallest hardware cost and the best scaling in `PE_COUNT` (one extra step per doubling),
and it keeps the PE to the minimal structure of `images/PE_Architecture.png`. The
adder-tree variant is faster per dot product by those few cycles and costs an adder tree
plus Result-memory accumulation traffic every pass.
