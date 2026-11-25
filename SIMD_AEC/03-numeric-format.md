# Numeric Format and Bit Widths

## Decision

| Element | Width | Format |
|---|---|---|
| `x[n]`, `d[n]`, `w_i`, `e[n]` (memory-resident data) | 16-bit | Q1.15 |
| `µ` | 16-bit | Q1.15, or a power-of-two shift constant |
| ALU internal datapath | 48-bit | fixed-point, sized for worst-case accumulation |

## What Q1.15 means

Q1.15 is a fixed-point format: 1 sign bit + 15 fractional bits, 16 bits total, with
**zero integer bits**. A raw signed 16-bit integer `N` represents the real value
`N / 2^15`, which restricts the representable range to `[-1.0, +1.0)`. This is exactly
the convention already used by standard 16-bit PCM audio samples, so audio data can be
used directly as Q1.15 values with no conversion step — the reason this format was
chosen over an arbitrary fixed-point scheme.

## Why the datapath must widen internally

Multiplying two Q1.15 numbers adds their fractional bit counts:

```
Q1.15 × Q1.15 → Q2.30   (16 + 16 = 32 bits)
```

This is a mathematical consequence of fixed-point multiplication, not a design choice.
Accumulating many such products (up to 256, one per filter tap) then requires extra
**guard bits** on top of the 32-bit product so the running sum cannot overflow. The
standard rule is:

```
guard bits = ceil(log2(N))     for N accumulated terms
```

For `N = 256`: `ceil(log2(256)) = 8` guard bits, giving a minimum accumulator width of
`32 + 8 = 40` bits. This matches, and is validated by, real DSP hardware convention: TI's
TMS320C54x/C55x DSP families use a 40-bit accumulator for exactly this reason.

## Why the ALU is built at 48 bits, not 40, on this FPGA

Xilinx FPGAs (including the Zynq-7000 used here) implement multiply-accumulate in
dedicated **DSP48E1** hardware slices, each with a fixed native shape: a 25×18-bit
multiplier feeding a **48-bit** adder/accumulator. Since 48 ≥ 40, the native slice
already has more headroom than the theoretical minimum requires — building a custom
40-bit adder alongside it would only add extra logic to artificially narrow a width the
hardware already provides for free. Declaring the ALU's accumulator register as 48-bit
lets Vivado's synthesis tool map the whole multiply-accumulate operation onto a single
DSP48E1 slice automatically (behavioral RTL such as `acc <= acc + a*b;` is enough — no
manual primitive instantiation is needed unless a later timing-closure issue demands
it).

This also means the datapath uses **one width for the one ALU** per PE: 16-bit values
are sign-extended to 48 bits on the way in from memory, and 48-bit results are narrowed
back to 16-bit Q1.15 on the way out. This is true in every PE-design variant — see
`04-pe-design-local-accumulate.md` (current default) for why the PE keeps a single
generic ALU plus an accumulator rather than separate multiply/add units.

This 48-bit width is also where reduction happens in every variant, just in different
hardware. In the **current default** (`04-pe-design-local-accumulate.md`) the
per-PE accumulator, the `Ext out`/`Ext in` reduction wires and both `IN A`/`IN B`
registers are 48 bits wide; in the superseded variants it was the adder tree plus the
Result-Memory accumulator slot (`04-pe-design-with-adder-tree.md`) or the per-PE
`acc_reg` (`04-pe-design-no-adder-tree.md`). In every case each intermediate value of a
dot-product or weight-update sequence stays at full 48-bit precision, and narrowing back
to 16-bit Q1.15 only happens once, on the final store to Result Memory.

## Accumulator sizing in the current design

With local accumulation, each of the `P = 4` PEs sums `ceil(N/P)` products, and the
reduction then adds the `P` partial sums — so the accumulator ultimately holds a sum of
`N` Q2.30 products, exactly as in any other variant. The guard-bit rule is unchanged:
`ceil(log2 N)` guard bits on top of the 32-bit product. The 48-bit accumulator provides
**16 guard bits**, so the worst-case (full-scale) sum cannot overflow for
**`N ≤ 2^16 = 65,536` terms**. That bounds the dot-product length the datapath supports
without saturation handling, far above the 60-element bank capacity and any tiled
vector the demo is expected to use.

The 16-bit `IN A`/`IN B` operands are sign-extended into 48-bit registers, because the
reduction feeds full 48-bit accumulator values back in through `IN A`; the multiplier
itself still uses only the low 16 bits of each operand, so it stays 16×16 and maps to one
DSP48E1.

## Open item

The exact rounding/narrowing policy when writing a 48-bit ALU result back to 16-bit
Q1.15 memory (plain truncation vs. round-to-nearest vs. saturating arithmetic on
overflow) has not yet been finalized.

## References used to validate this decision

- TI SPRA063, *Acoustic Echo Cancellation: Algorithms and Implementation on the
  TMS320C8x* — Q-format and resource precedent for real AEC DSP hardware.
- AMD/Xilinx UG953, *7 Series FPGA and Zynq-7000 SoC Libraries Guide* — DSP48E1
  primitive definition (25×18 multiplier, 48-bit P port).
