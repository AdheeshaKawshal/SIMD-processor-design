/*
 * Layer 1: the part that talks to the hardware (registers and instruction memory).
 * Nothing here builds instructions.
 */
#include "accel.h"
#include "xil_io.h"
#include "xil_printf.h"

#define SIMD_REG         0x40000000u     /* base address of S_AXI of SIMD_top */
#define SIMD_CTRL        0x80            /* bit0 START, bit1 GO, bit3 CLR_ERR */
#define SIMD_STATUS      0x84            /* bit0 idle, bit1 busy, bit2 done, bit3 error */
#define SIMD_INST_COUNT  0x88
#define SIMD_ERR_CODE    0x90
#define SIMD_INSTR_BASE  0x800

#define ST_BUSY          0x2u
#define ST_DONE          0x4u
#define ST_ERROR         0x8u

/* all register access goes through these two, so porting (or a PC model) changes only them */
#define REG_W(o, v)  Xil_Out32(SIMD_REG + (o), (v))
#define REG_R(o)     Xil_In32(SIMD_REG + (o))

int simd_load_program(const simd_prog_t *p)
{
    if (p == 0 || p->n == 0 || p->n > SIMD_MAX_INSTR) return SIMD_ERR_ARG;
    if (simd_busy()) return SIMD_ERR_BUSY;          /* instruction memory writes would be ignored */

    for (u32 i = 0; i < p->n; i++)
        REG_W(SIMD_INSTR_BASE + 4 * i, p->w[i]);
    REG_W(SIMD_INST_COUNT, p->n);
    return SIMD_OK;
}

void simd_start(void)
{
    REG_W(SIMD_CTRL, 1);
}

void simd_go(void)
{
    REG_W(SIMD_CTRL, 0x2);
}

int simd_busy(void)
{
    return (REG_R(SIMD_STATUS) & ST_BUSY) != 0;
}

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

u32 simd_get_error(void)
{
    return REG_R(SIMD_ERR_CODE);
}

void simd_clear_error(void)
{
    REG_W(SIMD_CTRL, 0x8);
}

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
