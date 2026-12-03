# 10 - AEC Loop: Operations, Data Flow and What the Hardware Must Provide

Summary of the single-microphone AEC (plain LMS) as it runs on the SIMD processor plus the ARM. This is about the
**final hardware** we want, not what the current `main` branch implements (which only has add and subtract).

Source algorithm: `AEC/aec_single_mic_sim.py` (float) and `AEC/aec_single_mic_sim_fixedpoint.py` (Q1.15).
Background: `01-application-and-algorithm.md`, `02-required-operations.md`, `03-numeric-format.md`.

---

## 1. The algorithm per sample

N taps (256 in the float script, 32 in the fixed-point script).

| Step | Operation | Kind |
|---|---|---|
| 1 | shift the history and insert the new `x[n]` | data movement only (a ring buffer avoids the shift) |
| 2 | `y = sum( w[i] * x_hist[i] )` | vector dot product (multiply, then sum to one scalar) |
| 3 | `e = d - y` | scalar subtract |
| 4a | `g = mu * e` | scalar multiply |
| 4b | `w = w + g * x_hist` | scalar x vector plus vector, one fused multiply-add per element |

Step 4 runs only when the double-talk detector has not frozen adaptation.

There are no matrix operations in AEC. Matrix work comes from the general-purpose goal.

### What `e[n]` is

`e[n] = d[n] - y[n]` is both the **cancelled output** (stored and sent on) and the **error** used for the weight update.
It is one value used twice, not two computations.

### What `g` is

`g = mu * e` is the error scaled by the step size, one scalar per sample. The update for each tap is
`w[i] += mu * e * x[i]`; the factor `mu * e` is the same for every tap, so it is computed once as `g`. This saves one
multiply per tap (256 per sample) and turns the update into a single fused scalar-times-vector-plus-vector operation.

---

## 2. Who does what

| Where | Work |
|---|---|
| **SIMD** | dot product, `e = d - y`, `g = mu * e`, fused weight update |
| **ARM** | double-talk detector and the `freeze` flag, feeding samples in and taking the output out, start and stop |

The scalar steps 3 and 4a are cheap. They can run on the SIMD with a one-element vector, or on the ARM, which reads `y`
anyway. This is a choice to make later. The dot product and the weight update are the heavy parts, because each runs
over all N taps.

### Double-talk detector (ARM)

Per sample:

1. Take the new `x[n]` and `d[n]`, which are already in DDR from upstream.
2. Window maximum of `|x|` over the last 200 samples.
3. Check `|d[n]| > T * max`.
4. Hangover counter: set to 600 on a trigger, otherwise count down. `freeze = counter > 0`.
5. Write the result to a flag bit in a control register, and tell the SIMD a new sample is ready.

Reasons it stays on the ARM: it is all scalar work, the ARM already has `x` and `d`, and it needs no filter output, so
it adds no hardware. The detector depends only on `x` and `d`, so it runs **in parallel with the dot product** and is ready
before the update step needs the flag. Budget: 125 microseconds per sample at 8 kHz.

---

## 3. What to load once, load every sample, and store

| Item | Load | Store |
|---|---|---|
| Weights `w` | **once** at start (zeros or a saved set), then kept in local memory and updated in place | once at the end, or now and then |
| `mu` | **once**, into a scalar register | never |
| History buffer | once (zeros), then it fills as samples arrive | never |
| `x[n]` | **every sample**, 1 element | never |
| `d[n]` | **every sample**, 1 element | never |
| `e[n]` | never | **every sample**, 1 element (the only per-sample store) |
| `y`, `g` | never | never (stay inside as scalars) |

Per sample: 2 elements in, 1 element out.

### Do the weights need to be stored in DDR?

Not during normal running; they stay in local memory. DDR is used only for:

| Use | When |
|---|---|
| Initial load | once at start (zeros, or a saved set) |
| Saving | at the end, or now and then, so the ARM keeps the learned filter |
| Inspection | the ARM reads them to check convergence (tap mismatch) |

If the hardware cannot write a result back into the buffer it reads from, the weights must round-trip through DDR every
sample (about 3 x 512 B = 1.5 KB per sample at N = 256, about 12 MB/s at 8 kHz). The bandwidth is small; the cost would
be latency and instruction overhead.

### The history needs no shifting

Keep the input samples in a ring buffer (in DDR or local memory). The window `x[n], x[n-1], ...` is then a base address
that advances by one element per sample, so no data moves.

---

## 4. The loop

```
wait for sample_ready
load x[n] into the history, load d[n]
y = DOT(w, history)
e = d - y
store e[n]
g = mu * e
if not freeze:  w = w + g * history
jump to the top
```

The same instructions repeat every sample, so an unconditional jump at the end works and also removes the
32-instruction-memory concern. It needs four things to work properly:

1. **Addresses change every sample.** The new `x[n]`, `d[n]` and the output `e[n]` sit at the next position each time.
   Options: auto-increment on the load and store address, or a small fixed window in DDR that the ARM rotates data
   through, or the ARM rewriting the address instructions each sample (works, costs one write per sample).
2. **The loop must wait for a sample.** Samples arrive every 125 microseconds. Without a wait step the loop spins on
   stale data (a wait on an ARM-set flag, or the ARM starting the program once per sample).
3. **The freeze needs a skip.** A pure unconditional branch cannot skip the update. Options: conditional skip on a flag
   the ARM writes, two loop bodies, or the ARM stopping and restarting.
4. **The weights must be updated in place** so "load once" holds.

---

## 5. What the final hardware must provide

| Need | Why |
|---|---|
| Dot product, fused scalar multiply-add, scalar multiply and subtract | the arithmetic above |
| A jump back to the top | the same instructions repeat every sample |
| Addresses that advance each iteration (auto-increment or a ring buffer) | new `x[n]`, `d[n]`, `e[n]` positions |
| A wait-for-event instruction | the loop waits for each new sample |
| A conditional skip on an ARM-written flag | skip the weight update when frozen |
| Two flag bits in the control registers (`sample_ready`, `freeze`) | the ARM writes them over AXI-Lite |
| A scalar register for `mu` | loaded once |
| Results written back into a resident buffer | weights stay local |
| Narrowing control (shift, rounding, saturate) with a wide accumulator (48-bit) | keeps Q1.15 accuracy |

### Precision point for `g`

`g` is small. With `mu = 0.02` and a small `e`, the product can be smaller than one Q1.15 step (2^-15); narrowing it to
16 bits rounds it to zero and the weights stop updating. The fixed-point script calls this the quantization-limited
misadjustment (the "naive" variant). Keep `g` at higher precision, or narrow once after the multiply-add instead of on `g`.

---

## 6. Operation set for the final hardware (AEC plus the general-purpose goal)

| Group | Operations |
|---|---|
| Element-wise | ADD, SUB, MUL (narrowed to Q1.15), scalar MUL (scalar broadcast), scalar MAC (`A + s * B`), MIN, MAX, ABS, arithmetic shift |
| Dot product and reductions | DOT (wide accumulate, one scalar out), SUM, MAX-reduce |
| Matrix | tile multiply (wide inner-dimension accumulate); accumulation across tiles in software |
| Data movement | LOAD and STORE with shape, base and stride (also gives transpose and tiles), scalar load and store, broadcast, delay-line advance or circular addressing |
| Configuration | shape, stride, local base, scalar value, output mode (shift, rounding, saturate or wrap) |

Minimum for the first version covering the spec and AEC: ADD, SUB, MUL, scalar MUL, scalar MAC, DOT, strided
LOAD/STORE and the output mode. Tile multiply, MIN/MAX/ABS and the other reductions can come after.

---

## 7. Open points

- Tap count: 256 in the float script, 32 in the fixed-point script, and about 64 mentioned as enough in doc `01`.
- Detector threshold `T = 1.4` leaves only about 2% margin above the pure-echo peak (1.371x); doc `01` lists it as open.
- Doc `02` describes an older ISA (4 PEs, `DOT_CLR`/`DOT_ACC`/`DOT_RED`) and needs updating to match the final design.
- Whether scalar steps 3 and 4a run on the SIMD or on the ARM.
- How loops, auto-increment addressing, the wait step and the conditional skip are encoded in the ISA.
