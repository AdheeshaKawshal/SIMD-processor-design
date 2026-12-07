# BRAM Port Width and Lane Count Sizing

How wide the BRAM read port (and so how many lanes) should be, given a 64-bit input DMA.
Vector ops and matrix ops behave differently, so the design point depends on the matrix size.

## 1. Assumptions

| Item | Value |
|---|---|
| Element width W | 16 bits (`LANE_W`) |
| Input DMA width | 64 bits, one DMA per operand (A and B load in parallel) |
| DMA rate | 64 / 16 = **4 elements/cycle per operand** |
| BRAM read port width P | L x 16 bits, where L = lanes |
| Compute | 1 MAC per lane per cycle (1 DSP48 per lane) |
| Matrix | n x n times n x n, so MACs = n^3, words per operand = n^2 |
| Vector | length N, MACs = N, words per operand = N |
| Comparison basis | equal data per operand, N = n^2 |

## 2. Models

### Vector ops (VADD, VMUL, VDOT)

- Each element is used once (no reuse), and the op is elementwise, so it streams.
- Load overlaps compute: **T = N/4** for L >= 4, and T = N/L for L < 4.
- Balanced lane count: **L = 4**. A 64-bit port is enough.
- Lanes above 4 give no speedup. Utilisation = 4/L.

### Matrix ops (MMUL)

- C = A x B. Every output needs a full row of A and a full column of B, so B must be fully loaded before any row of C finishes. Load and compute cannot overlap inside one operation.
- A and B load in parallel through separate DMAs, so load = n^2/4 cycles.
- Compute = n^3/L cycles.
- **T(L) = n^2/4 + n^3/L**
- Balance point (compute = load): **L = 4n**. The port is then 64n bits.
- Speedup over L = 4 at the balance point: **(n+1)/2**. The limit as L goes to infinity is 1 + n.
- Reuse = n per loaded element, so the array can consume n times more per cycle than the DMA supplies.
- Rectangular A(MxK) x B(KxN): reuse = MN/(M+N), and balanced L = 4MN/(M+N).
- Write-back of C goes through the output DMA and overlaps compute, because rows of C finish one at a time.

### Lane utilisation

Utilisation = MACs / (L x T).

## 3. Cycles by lane count (same data size)

The bold entry is the balance point. For vectors it is L = 4. For matrices it is L = 4n.

| Data per operand | Op | MACs | L=4 | L=8 | L=16 | L=32 | L=64 | L=128 |
|---|---|---|---|---|---|---|---|---|
| 64 words | Vector N=64 | 64 | **16** | 16 | 16 | 16 | 16 | 16 |
| 64 words | Matrix n=8 | 512 | 144 | 80 | 48 | **32** | 24 | - |
| 256 words | Vector N=256 | 256 | **64** | 64 | 64 | 64 | 64 | 64 |
| 256 words | Matrix n=16 | 4096 | 1088 | 576 | 320 | 192 | **128** | 96 |
| 1024 words | Vector N=1024 | 1024 | **256** | 256 | 256 | 256 | 256 | 256 |
| 1024 words | Matrix n=32 | 32768 | 8448 | - | 2304 | 1280 | 768 | **512** |

Worked example, n = 16, L = 32: T = 256/4 + 4096/32 = 64 + 128 = 192 cycles.

## 4. Speedup over L = 4 and utilisation

| L | DSPs | Port | BRAM36 (64 b each) | Vector speedup | Vector util | Matrix n=8 | n=16 | n=32 | Matrix util (n=8 / 16 / 32) |
|---|---|---|---|---|---|---|---|---|---|
| 4 | 4 | 64 b | 1 | 1x | 100% | 1x | 1x | 1x | 89 / 94 / 97% |
| 8 | 8 | 128 b | 2 | 1x | 50% | 1.8x | 1.9x | - | 80 / 89 / - % |
| 16 | 16 | 256 b | 4 | 1x | 25% | 3.0x | 3.4x | 3.7x | 67 / 80 / 89% |
| 32 | 32 | 512 b | 8 | 1x | 12.5% | 4.5x | 5.7x | 6.6x | 50 / 67 / 80% |
| 64 | 64 | 1024 b | 16 | 1x | 6% | 6.0x | 8.5x | 11.0x | - / 50 / 67% |
| 128 | 128 | 2048 b | 32 | 1x | 3% | - | 11.3x | 16.5x | - / - / 50% |

## 5. Sizing criterion: compute time <= load time

Load is the fixed cost (set by the DMA). The lanes are sized so compute never takes longer than load.

- Load = n^2/4 cycles, compute = n^3/L cycles, ratio compute/load = 4n/L.
- Compute <= load requires **L >= 4n**, so port P = 64n bits.
- Vectors: compute N/L <= load N/4 requires L >= 4, which L = 4n already satisfies.

### 5.1 Balanced configuration per matrix size (L = 4n)

| n | L = 4n | Port = 16L | BRAM36 | DSPs | Load | Compute | Total | Load % | Compute % | Fits |
|---|---|---|---|---|---|---|---|---|---|---|
| 4 | 16 | 256 b | 4 | 16 | 4 | 4 | 8 | 50% | 50% | Z7010 |
| 8 | 32 | 512 b | 8 | 32 | 16 | 16 | 32 | 50% | 50% | Z7010 |
| 16 | 64 | 1024 b | 16 | 64 | 64 | 64 | 128 | 50% | 50% | Z7010 |
| 32 | 128 | 2048 b | 32 | 128 | 256 | 256 | 512 | 50% | 50% | Z7020 only |
| 64 | 256 | 4096 b | 64 | 256 | 1024 | 1024 | 2048 | 50% | 50% | exceeds Z7020 (220 DSPs) |

Time is in cycles. Load and compute are serial, so total = load + compute.

### 5.2 Time split by lane count (matrix)

Compute % above 50% means compute exceeds load, so the lane count is too small.

| n | L | Load | Compute | Total | Load % | Compute % | Compute <= load |
|---|---|---|---|---|---|---|---|
| 4 | 4 | 4 | 16 | 20 | 20% | 80% | no |
| 4 | 8 | 4 | 8 | 12 | 33% | 67% | no |
| 4 | 16 | 4 | 4 | 8 | 50% | 50% | yes |
| 8 | 4 | 16 | 128 | 144 | 11% | 89% | no |
| 8 | 8 | 16 | 64 | 80 | 20% | 80% | no |
| 8 | 16 | 16 | 32 | 48 | 33% | 67% | no |
| 8 | 32 | 16 | 16 | 32 | 50% | 50% | yes |
| 16 | 4 | 64 | 1024 | 1088 | 6% | 94% | no |
| 16 | 8 | 64 | 512 | 576 | 11% | 89% | no |
| 16 | 16 | 64 | 256 | 320 | 20% | 80% | no |
| 16 | 32 | 64 | 128 | 192 | 33% | 67% | no |
| 16 | 64 | 64 | 64 | 128 | 50% | 50% | yes |
| 32 | 16 | 256 | 2048 | 2304 | 11% | 89% | no |
| 32 | 32 | 256 | 1024 | 1280 | 20% | 80% | no |
| 32 | 64 | 256 | 512 | 768 | 33% | 67% | no |
| 32 | 128 | 256 | 256 | 512 | 50% | 50% | yes |

### 5.3 Time split for vector ops

Vector ops stream, so load and compute overlap and total = load.

| N | Load | Compute at L=4 | L=16 | L=64 | Total | Compute hidden under load |
|---|---|---|---|---|---|---|
| 64 | 16 | 16 | 4 | 1 | 16 | yes (L >= 4) |
| 256 | 64 | 64 | 16 | 4 | 64 | yes (L >= 4) |
| 1024 | 256 | 256 | 64 | 16 | 256 | yes (L >= 4) |

For vectors, compute is 100% of load at L = 4, and a larger L only shortens compute that is already hidden.

## 6. Hardware limits (Zybo Z7)

- A BRAM36 in simple-dual-port mode is 64 data bits wide, so the BRAM count is ceil(P / 64).
- DSP count equals L (one DSP48 per 16-bit MAC).
  - Z7010 has 80 DSPs, so L is at most 64.
  - Z7020 has 220 DSPs.
- Capacity is not the limit. A 32x32 matrix at 16 bits is 2 KB.

## 7. Findings

1. Vector speed does not depend on lane count. It is capped at 4 elements/cycle per DMA.
2. Matrix compute shrinks as 1/L until it equals load at L = 4n. Below that point compute dominates the total (for n = 32 at L = 16, compute is 89% of the time).
3. Wider lanes never slow vector ops. They only cost area (DSPs and BRAM ports). The decision is matrix size versus area budget.
4. Port width and lane count are tied: P = 16 x LANES, with one parameter for both. With a wider port, a vector op still receives only 4 elements/cycle from the DMA, so the port refills at that rate and vector cycles stay the same. The extra lanes simply sit under-used (utilisation 4/L).
5. High lane utilisation is not a sizing goal. A small array is always busy when it is the bottleneck. The goal is compute <= load.

## 8. Design point

Rule: **L = 4 x (largest matrix side n to run with compute <= load)**, port width = 16 x L bits.

| Target n | L | Port | DSPs | Load | Compute | Fits |
|---|---|---|---|---|---|---|
| Vector only | 4 | 64 b | 4 | N/4 | N/4 | any |
| 4 | 16 | 256 b | 16 | 4 | 4 | Z7010 |
| 8 | 32 | 512 b | 32 | 16 | 16 | Z7010 |
| 16 | 64 | 1024 b | 64 | 64 | 64 | Z7010 (largest balanced size) |
| 32 | 128 | 2048 b | 128 | 256 | 256 | Z7020 only |

- Z7010 (80 DSPs): largest balanced size is n = 16 (L = 64).
- Z7020 (220 DSPs): largest balanced power-of-two size is n = 32 (L = 128).
- For n larger than L/4, compute exceeds load. Tiling does not fix this: total compute is n^3/L whatever the tile size, and tiling can only add reloads. The only ways to restore compute <= load are more lanes or accepting a compute-bound op (see section 10 for the routing and BRAM cost of more lanes).

Keep `LANES` parametrised. BRAM port width = 16 x `LANES`, and the same `LANES` applies to vector and matrix ops. There is no separate vector mode.

## 9. Time allocation, all PEs used for both vectors and matrices

Here every op uses all L PEs, and load and compute are serial for both (data is loaded into BRAM first, then the DPU consumes a port-width word per cycle). This puts vectors and matrices on the same footing.

### 9.1 Formulas

| Op | Load | Compute | Load % of total | Compute % of total |
|---|---|---|---|---|
| Vector, length N | N/4 | N/L | L/(L+4) | 4/(L+4) |
| Matrix, n x n | n^2/4 | n^3/L | L/(L+4n) | 4n/(L+4n) |

- The vector split does not depend on N. Only the cycle counts scale with N.
- The matrix split depends on n. Load and compute are equal at L = 4n, while for a vector they are equal at L = 4.
- Percentages use exact (unrounded) cycle counts.

### 9.2 Compute % of total time (load % = 100 minus this)

| Op / size | L=4 | L=8 | L=16 | L=32 | L=64 | L=128 |
|---|---|---|---|---|---|---|
| Vector, any N | 50% | 33% | 20% | 11% | 6% | 3% |
| Matrix n=4 | 80% | 67% | 50% | 33% | 20% | 11% |
| Matrix n=8 | 89% | 80% | 67% | 50% | 33% | 20% |
| Matrix n=16 | 94% | 89% | 80% | 67% | 50% | 33% |
| Matrix n=32 | 97% | 94% | 89% | 80% | 67% | 50% |

Cells at 50% are the balance point (compute = load). Above 50% the PEs are too few and compute dominates. Below 50% the DMA load dominates and extra PEs are mostly idle.

### 9.3 Cycles (load + compute = total)

| Op / size | Load | L=4 | L=8 | L=16 | L=32 | L=64 | L=128 |
|---|---|---|---|---|---|---|---|
| Vector N=64 | 16 | 16+16=32 | 16+8=24 | 16+4=20 | 16+2=18 | 16+1=17 | 16+0.5=16.5 |
| Vector N=256 | 64 | 64+64=128 | 64+32=96 | 64+16=80 | 64+8=72 | 64+4=68 | 64+2=66 |
| Vector N=1024 | 256 | 256+256=512 | 256+128=384 | 256+64=320 | 256+32=288 | 256+16=272 | 256+8=264 |
| Matrix n=4 | 4 | 4+16=20 | 4+8=12 | 4+4=8 | 4+2=6 | 4+1=5 | 4+0.5=4.5 |
| Matrix n=8 | 16 | 16+128=144 | 16+64=80 | 16+32=48 | 16+16=32 | 16+8=24 | 16+4=20 |
| Matrix n=16 | 64 | 64+1024=1088 | 64+512=576 | 64+256=320 | 64+128=192 | 64+64=128 | 64+32=96 |
| Matrix n=32 | 256 | 256+8192=8448 | 256+4096=4352 | 256+2048=2304 | 256+1024=1280 | 256+512=768 | 256+256=512 |

Fractional cycles (below one) would be rounded up to 1 in hardware.

### 9.4 Total-time gain from adding PEs (relative to L = 4)

| Op / size | L=8 | L=16 | L=32 | L=64 | L=128 | Limit as L grows |
|---|---|---|---|---|---|---|
| Vector, any N | 1.33x | 1.60x | 1.78x | 1.88x | 1.94x | 2x |
| Matrix n=8 | 1.8x | 3.0x | 4.5x | 6.0x | 7.2x | 9x |
| Matrix n=16 | 1.9x | 3.4x | 5.7x | 8.5x | 11.3x | 17x |
| Matrix n=32 | 1.9x | 3.7x | 6.6x | 11.0x | 16.5x | 33x |

### 9.5 Findings

1. A vector is a 50/50 split at L = 4. Beyond that the DMA load dominates (80% load at L = 16, 97% at L = 128), and total time can improve by at most 2x, since the load time can't shrink.
2. A matrix is compute-bound until L = 4n. For n = 32, L = 16 gives 89% compute, and the 50/50 point needs L = 128.
3. The balance point scales with problem shape: L = 4 for vectors, L = 4n for matrices. Vector size does not move it. Matrix size does.
4. Using all PEs on vectors is allowed, but past L = 4 each doubling of PEs gains under 1.3x. Past L = 4n for a matrix it gains little too, and the PEs sit idle for most of the total time.
5. If vector load and compute overlap (streaming), vector total time is just the load time N/4 for any L >= 4, and the compute share in 9.2 is hidden.

## 10. Routing congestion and BRAM cost of wide ports

A wider port needs wider data buses, more BRAM blocks in parallel, and a longer reduction tree. These are estimates from structure, not Vivado results. Check them in the utilisation and congestion reports.

### 10.1 Structural cost by lane count

| L | Port | Operand bus into PEs (A + B) | BRAM36 per buffer | BRAM36 for A+B (single / double buffered) | DSPs | VDOT reduction tree depth | Routing risk |
|---|---|---|---|---|---|---|---|
| 4 | 64 b | 128 b | 1 | 2 / 4 | 4 | 2 | very low |
| 16 | 256 b | 512 b | 4 | 8 / 16 | 16 | 4 | low |
| 32 | 512 b | 1024 b | 8 | 16 / 32 | 32 | 5 | low to moderate |
| 64 | 1024 b | 2048 b | 16 | 32 / 64 | 64 | 6 | moderate to high |
| 128 | 2048 b | 4096 b | 32 | 64 / 128 | 128 | 7 | high |

- BRAM36 per buffer = 16L / 64 = L/4, because a BRAM36 is 64 bits wide in simple-dual-port mode.
- Z7010 has 60 BRAM36 and 80 DSPs. Z7020 has 140 BRAM36 and 220 DSPs.
- L = 64 with double-buffered A and B needs 64 BRAM36, which exceeds the Z7010's 60, before counting the output buffer.
- The width forces the BRAM count, not the capacity. A 16x16 matrix is 512 bytes, but L = 64 spreads it across 16 BRAM36, so each block is nearly empty.
- Congestion sources at high L:
  - the 2048-bit and 4096-bit operand buses, each bit needing its own route;
  - address and enable fanout from the AGU to every parallel BRAM;
  - DSP48 columns, with 64 or more DSPs spanning several columns far from the BRAM columns;
  - a deeper VDOT reduction tree, which adds pipeline stages and latency.
- Mitigations: pipeline registers on the operand buses and the address fanout, and registering the tree stages. These add latency but not congestion.

### 10.2 Is L = 16 feasible, and what does it cost?

L = 16 is easy to implement: a 256-bit port, 4 BRAM36 per buffer, 16 DSPs, and a 4-level reduction tree. It should route and meet timing with little effort on either Zybo Z7 part.

The cost is that it only meets compute <= load for n = 4:

| Op | Load | Compute at L=16 | Compute % | Total at L=16 | Total if balanced (L=4n) | Slowdown vs balanced |
|---|---|---|---|---|---|---|
| Vector (any N) | N/4 | N/16 | 20% | 1.25 x load | 2 x load at L=4 (the balance point) | none, L=16 is already faster than L=4 |
| Matrix n=4 | 4 | 4 | 50% | 8 | 8 | 1.0x |
| Matrix n=8 | 16 | 32 | 67% | 48 | 32 | 1.5x |
| Matrix n=16 | 64 | 256 | 80% | 320 | 128 | 2.5x |
| Matrix n=32 | 256 | 2048 | 89% | 2304 | 512 | 4.5x |

Choosing between lane counts:

| L | Meets compute <= load for | Routing / BRAM | Verdict |
|---|---|---|---|
| 16 | n <= 4 | easy | feasible, but 1.5x to 4.5x slower than balanced for n = 8 to 32 |
| 32 | n <= 8 | 16 BRAM36 (single buffer), still comfortable | balanced for n = 8, moderate cost |
| 64 | n <= 16 | 32 BRAM36 single, 64 double (over the Z7010's 60) | balanced for n = 16, high cost and congestion risk on Z7010 |
| 128 | n <= 32 | 64 to 128 BRAM36, 128 DSPs | Z7020 only, high congestion risk |

Conclusion:
- If the workload is vectors and matrices up to n = 8, L = 16 to 32 is the practical range.
- L = 16 meets the criterion only for n = 4, but it is the easiest to route.
- If n = 16 or larger must meet compute <= load, you have to pay the routing and BRAM cost of L = 64 or more. The alternative is to accept that those ops are compute-bound and run slower than the DMA allows.
- Ping-pong buffers across back-to-back ops hide the load time but not the compute time. A compute-bound op stays compute-bound.

## 11. Caveats

- Ideal figures. They ignore pipeline fill, descriptor and FSM overhead, and any write-back tail.
- When L > n, several rows of C are computed per cycle. That needs the matching A elements and B row chunks read in parallel.
