/*
 * Layer 1: the part that talks to the hardware (registers and instruction memory).
 * Nothing here builds instructions.
 */
#include "accel.h"
#include "xil_io.h"
#include "xil_printf.h"

/* Address map of the host interface (rtl/host_interface.sv). Offsets are from the base address. */
#define SIMD_REG         0x40000000u     /* base address of S_AXI of SIMD_top */
#define SIMD_CTRL        0x80            /* bit0 START, bit1 GO, bit3 CLR_ERR */
#define SIMD_STATUS      0x84            /* bit0 idle, bit1 busy, bit2 done, bit3 error */
#define SIMD_INST_COUNT  0x88
#define SIMD_ERR_CODE    0x90
#define SIMD_INSTR_BASE  0x800

/* Bits of the status register that the driver tests. */
#define ST_BUSY          0x2u
#define ST_DONE          0x4u
#define ST_ERROR         0x8u

/* all register access goes through these two, so porting (or a PC model) changes only them */
#define REG_W(o, v)  Xil_Out32(SIMD_REG + (o), (v))
#define REG_R(o)     Xil_In32(SIMD_REG + (o))

/* Copies the program into the instruction memory, one 32-bit write per instruction, then writes the
 * number of instructions. Nothing runs yet.
 */
int simd_load_program(const simd_prog_t *p)
{
    if (p == 0 || p->n == 0 || p->n > SIMD_MAX_INSTR) return SIMD_ERR_ARG;
    if (simd_busy()) return SIMD_ERR_BUSY;          /* instruction memory writes would be ignored */

    for (u32 i = 0; i < p->n; i++)
        REG_W(SIMD_INSTR_BASE + 4 * i, p->w[i]);
    REG_W(SIMD_INST_COUNT, p->n);
    return SIMD_OK;
}

/* START (bit 0): the processor begins at instruction 0. The bit is a pulse, so nothing has to clear it. */
void simd_start(void)
{
    REG_W(SIMD_CTRL, 1);
}

/* GO (bit 1): lets a JUMP that is waiting for the ARM continue. */
void simd_go(void)
{
    REG_W(SIMD_CTRL, 0x2);
}

/* 1 while a program is running or waiting in a JUMP. */
int simd_busy(void)
{
    return (REG_R(SIMD_STATUS) & ST_BUSY) != 0;
}

/* Reads the status register again and again (polling) until the processor reports an error or DONE.
 * max_polls limits the number of reads, so a hung processor cannot freeze the application.
 */
int simd_wait(u32 max_polls)
{
    u32 st = 0;

    for (u32 i = 0; i < max_polls; i++) {
        st = REG_R(SIMD_STATUS);
        if (st & ST_ERROR) return SIMD_ERR_HW;
        if (st & ST_DONE)  return SIMD_OK;
    }
    return SIMD_ERR_TIMEOUT;
}

/* Error code of the last failed program (see the table in rtl/host_interface.sv). */
u32 simd_get_error(void)
{
    return REG_R(SIMD_ERR_CODE);
}

/* CLR_ERR (bit 3). */
void simd_clear_error(void)
{
    REG_W(SIMD_CTRL, 0x8);
}

/* The usual sequence for a program that runs once: load, start, wait. A hardware error is printed
 * and cleared so that the next program can run.
 */
int simd_run(const simd_prog_t *p)
{
    int rc = simd_load_program(p);
    if (rc) return rc;

    simd_start();
    rc = simd_wait(10000000u);
    if (rc == SIMD_ERR_HW) {
        xil_printf("SIMD: processor error, code %d\r\n", (int)simd_get_error());
        simd_clear_error();
    }
    return rc;
}
