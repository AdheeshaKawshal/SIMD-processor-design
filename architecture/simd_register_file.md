# SIMD Processor: AXI-Lite Register File and Memory Map

32-bit AXI4-Lite slave. All accesses are 32-bit word accesses, with byte addresses and the word index in `addr[N:2]`.

> The CSR contents below are a proposal. Adjust the fields to match what your RTL actually uses.

## 0. What the RTL implements today (rtl/SIMD_wrapper.sv)

The processor CSRs are at `0x80`.. (not `0x00`..), the instruction memory at `0x800 + 4*i`. The sections below are the older proposal; where they differ, this table is the real one.

| Offset | Name | Access | Bits |
|---|---|---|---|
| `0x80` | PROC_CTRL | W (self-clearing) | 0 START, **1 GO**, 3 CLR_ERR |
| `0x84` | PROC_STATUS | R | 0 IDLE, 1 BUSY, 2 DONE, 3 ERROR |
| `0x88` | PROC_INST_COUNT | R/W | number of valid instructions |
| `0x8C` | PROC_PC | R | current program counter |
| `0x90` | PROC_ERR_CODE | R | 1 illegal opcode, 2 bad descriptor, 3 DMA error, 4 bad size / shape, 5 program length or JUMP target out of range |

- **GO** releases a `JUMP target, 1` (wait bit set). While such a jump waits, `BUSY = 1` and `DONE = 1`; the PS reads its results, writes new input and writes GO. GO is sticky until a waiting jump consumes it, is ignored while the processor is idle, and clears DONE on the same clock edge as the write. Details: [simd_memory_isa.md](simd_memory_isa.md), section "Control: JUMP and the PS handshake".
- `START` while `BUSY` is ignored; the instruction memory is write-protected while `BUSY`. A program that ends normally gives `DONE = 1`, `BUSY = 0`.

## 1. Current layout

| Word index | Byte offset | Size | Contents |
|---|---|---|---|
| 0–9 | `0x000`–`0x024` | 10 × 32-bit | CSR registers |
| 10–521 | `0x028`–`0x824` | 512 × 32-bit | Instruction memory (512 instructions) |

Instruction `i` is at byte address `0x028 + 4*i`, so a 9-bit PC covers all 512 entries.

## 2. Recommended layout (aligned, simpler decode)

The current instruction window starts at `0x028`, which is not a power-of-two boundary, so the decoder needs an adder or comparators. Moving it to an aligned base lets one address bit select the block.

| Byte range | Block | Decode |
|---|---|---|
| `0x000`–`0x7FF` | CSR block (10 used, rest reserved) | `addr[11] == 0` |
| `0x800`–`0xFFF` | Instruction memory (512 × 32-bit = 2 KB) | `addr[11] == 1` |

- Instruction `i` is at `0x800 + 4*i`, so `i = addr[10:2]`.
- CSR index is `addr[5:2]` (valid 0–9). Reads of reserved CSR words return 0. Writes to them are ignored.
- The reserved CSR space leaves room for more CSRs without moving the instruction window.

## 3. CSR map

| Word | Offset | Name | Access | Description |
|---|---|---|---|---|
| 0 | `0x00` | CTRL | R/W | Control bits |
| 1 | `0x04` | STATUS | R | Processor state |
| 2 | `0x08` | INT_EN | R/W | Interrupt enables |
| 3 | `0x0C` | INT_STATUS | R / W1C | Pending interrupts, write 1 to clear |
| 4 | `0x10` | INST_COUNT | R/W | Number of instructions loaded (end PC) |
| 5 | `0x14` | PC | R | Current program counter |
| 6 | `0x18` | ERR_CODE | R | Error code of the first error |
| 7 | `0x1C` | DMA_STATUS | R | Per-DMA channel state |
| 8 | `0x20` | CYCLE_COUNT | R | Cycles from start to done (performance counter) |
| 9 | `0x24` | VERSION / SCRATCH | R / R/W | Read-only version in `[31:16]`, scratch in `[15:0]` for bus tests |

### CTRL (0x00)

| Bits | Name | Description |
|---|---|---|
| 0 | START | Write 1 to begin execution at PC 0. Self-clears. |
| 1 | SOFT_RESET | Write 1 to reset the PC, descriptor status bits, and DMA state. Self-clears. |
| 2 | HALT | 1 = stop issuing instructions. Finished DMA transfers still complete. |
| 3 | CLR_ERR | Write 1 to clear ERR_CODE and the error status bits. Self-clears. |
| 31:4 | rsvd | Write 0 |

### STATUS (0x04)

| Bits | Name | Description |
|---|---|---|
| 0 | IDLE | 1 = no program running |
| 1 | BUSY | 1 = executing |
| 2 | DONE | Set when the last instruction completes. Cleared on the next START. |
| 3 | ERROR | 1 = an error was recorded (see ERR_CODE) |
| 4 | HALTED | 1 = stopped by HALT |
| 31:5 | rsvd | Reads 0 |

### INT_EN / INT_STATUS (0x08 / 0x0C)

| Bit | Name | Description |
|---|---|---|
| 0 | DONE_IRQ | Program finished |
| 1 | ERR_IRQ | Error raised |
| 2 | DMA_DONE_IRQ | A DMA transfer completed (optional) |
| 31:3 | rsvd | Reads 0 |

The interrupt output is `|(INT_STATUS & INT_EN)`. Clear a bit by writing 1 to it in INT_STATUS.

### INST_COUNT (0x10) and PC (0x14)

- `INST_COUNT`: software writes the number of valid instructions before START. Execution ends when PC reaches this value. Width is 10 bits (0–512).
- `PC`: read-only, useful for debug. Width is 9 bits.

### ERR_CODE (0x18)

| Value | Meaning |
|---|---|
| 0 | No error |
| 1 | Illegal opcode |
| 2 | Descriptor misuse (invalid or busy descriptor used) |
| 3 | DMA error response |
| 4 | Bounds fault (local address outside the pool) |
| 5 | Instruction memory overrun (INST_COUNT above 512) |

Only the first error is latched. It holds until CLR_ERR.

### DMA_STATUS (0x1C)

| Bits | Name |
|---|---|
| 0 / 1 / 2 | Input A DMA: BUSY / DONE / ERROR |
| 4 / 5 / 6 | Input B DMA: BUSY / DONE / ERROR |
| 8 / 9 / 10 | Output DMA: BUSY / DONE / ERROR |
| others | rsvd, reads 0 |

## 4. Instruction memory

- 512 entries of 32 bits, written by the PS over AXI-lite and read by the instruction fetch unit.
- A true dual-port BRAM works well: port A for AXI-lite writes, port B for instruction fetch.
- Writes are allowed only when `IDLE`. A write while `BUSY` is ignored and sets ERR_CODE 5 (or a dedicated code).
- Reads return the stored instruction, which is useful for readback verification.
- Instruction fetch latency depends on the BRAM output register. Use 2 cycles if the output register is enabled, and account for it in the fetch pipeline.

## 5. Software sequence

```
1. Poll STATUS.IDLE == 1
2. Write instructions to 0x800 + 4*i   (or 0x028 + 4*i in the current layout)
3. Write INST_COUNT
4. Write INT_EN
5. Write CTRL.START = 1
6. Wait for the interrupt (or poll STATUS.DONE)
7. Check STATUS.ERROR; if set, read ERR_CODE
8. Clear INT_STATUS by writing 1s
9. Read CYCLE_COUNT for timing
```

## 6. AXI-lite behavior notes

- Both AW and W must be accepted before the write takes effect. Respond with `BRESP = OKAY` for valid addresses and `SLVERR` for addresses outside the map.
- Honor `WSTRB` for CSR writes. For the instruction memory, require `WSTRB = 4'hF` or write whole words.
- Reads of self-clearing bits return 0 once the action has happened.
- A write to START while `BUSY` is ignored.
- Allow back-to-back writes to instruction memory without waiting for execution state, as long as `IDLE`.

## 7. Not memory-mapped

The descriptor file is written by `SET_*` instructions, not through AXI-lite. If you want to debug it, add an optional read-only window later (for example 16 descriptors × 4 words), but it isn't required.
