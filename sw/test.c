/*
 * SIMD processor test (Zybo Z7 / Zynq-7000).
 *
 * Writes small programs (raw instruction words built from opcodes) into the instruction
 * memory, runs them, and prints the input vectors / matrices and the hardware results as
 * readable tables. Every result is checked against a software reference.
 *
 *   1. vector add     VADD   R = A + B                      8 words = 128 elements, flat walk
 *   2. matrix add/sub MADD / MSUB  R = A +/- B              6 x 40 matrix, row by row
 *                     the last word of every row is only partly used (40 columns = 2.5 words,
 *                     padded to 48); the matrix ops write 0 into the padding lanes
 *   3. strided tile   MADD on a 4 x 32 tile of an 8 x 256-element matrix in DDR
 *                     (SET_STRIDE: one DMA transaction per tile row), the rest of the result
 *                     matrix has to stay untouched
 *   4. VSUB           vector subtract, 16-bit wrap-around corners
 *   5. VMUL           element-wise product in Q1.15 ((a * b) >> 15), corner values
 *   6. VMUL.S         scalar x vector (srcA is a 1 x 1 scalar), scalar lane garbage ignored
 *   7. VDOT           dot product: 64, 5 (masked padding), 1 and 255 elements
 *   8. MMUL           matrix multiply: square, K = 1, odd K and N, vector x matrix, matrix x column
 *   9. write-back     results written into pool A / B (SET_LBASE pool field) and used by the next MMUL
 *  10. high descriptor ids (d10..d15) and the accumulators restarting between two VDOTs
 *  11. error codes    bad programs must stop with the expected code (also a JUMP target beyond the program)
 *  12. JUMP + GO      the PS handshake: JUMP <next>,wait ends a round with DONE (BUSY stays 1); the PS reads
 *                     the result, writes new input and sets PROC_CTRL.GO; the program goes on (3 rounds)
 *  13. GO rules       a GO written right after START is remembered (the first wait passes by itself); a GO
 *                     written while the processor is idle is ignored (the next wait does stop and raise DONE)
 *  14. JUMP loop      backward jump + wait: the same round runs again and again, once per GO. Needs a reset
 *                     to stop (there is no CSR for it), so it runs last
 *  15. tiled 64x64    C = A x B for 64 x 64 matrices in 16 x 16 tiles: per C tile 4 MMULs over the K chunks, the
 *                     partial results stay in pool A / B and are summed with MADD, then one strided VSTORE.
 *                     The descriptors are set once (3 short programs), every tile program is 22 instructions
 *                     (the processor holds 32). Runs after test 11 (before the JUMP tests, test 14 never ends).
 *
 * Output format: every test prints ALL of its inputs, the program it runs, the hardware result and the
 * expected result in full (not only when something is wrong). Lines that start with '@' are for the
 * viewer (sw/simd_viewer.py), see "output format" below; other lines are comments for people.
 *
 * Reading the printout without the viewer
 *   - a block is "@BLOCK role rows cols pad title" followed by "@ROW" lines with the values as 4-digit hex
 *     (rows x (cols + pad) values); pad = padding lanes at the end of every row (inputs: garbage on
 *     purpose, matrix results: must be 0000)
 *   - "@RESULT PASS|FAIL wrong checked name" closes a case
 *
 * Data model: an element is 16 bits (unsigned, wrap-around), a 256-bit word (32 bytes) holds 16 of them
 * (sixteen processing elements, one per lane). A matrix is stored row-major, every row padded
 * to a multiple of 16 elements, so a row of `cols` elements takes ceil(cols / 16) words.
 *
 * Instruction format (5-bit id field, 16 descriptors in the table, ids 16..31 raise error 2):
 *   [31:27] opcode | [26:22] descriptor | [21:0] operands
 *   compute: dst [26:22], srcA [21:17], srcB [16:12], bit 11 = srcA is a scalar (VMUL.S)
 *   SET_LBASE: bits [17:16] = where a compute writes this descriptor's result:
 *              0 output buffer (VSTORE reads it there), 1 pool A, 2 pool B (not storable)
 *
 * The pool of a loaded descriptor is not set by any SET_* instruction: VLOAD_PAIR loads its first descriptor
 * into pool A and its second into pool B, VSTORE uses the output buffer. Every descriptor
 * is placed in its buffer by SET_LBASE (BRAM word address, the size comes from SET_SHAPE).
 * The hardware derives the footprint (words = rows * ceil(cols / 16)). The buffers are
 * 1024 words deep. Descriptors keep their fields between programs, so every program
 * sets everything it relies on (also SET_STRIDE, 0 = contiguous).
 */
#include "xil_io.h"
#include "xil_cache.h"
#include "xil_printf.h"
#include "xil_types.h"

#define REG             0x40000000u     /* base address of S_AXI of SIMD_top */
#define PROC_CTRL       0x80            /* bit0 START, bit1 GO, bit3 CLR_ERR (all self-clearing) */
#define PROC_STATUS     0x84            /* bit0 idle, bit1 busy, bit2 done, bit3 error */
#define CTRL_START      0x1u
#define CTRL_GO         0x2u            /* releases a JUMP with the wait bit; sticky until consumed, ignored while idle */
#define ST_BUSY         0x2u
#define ST_DONE         0x4u
#define ST_ERR          0x8u
#define PROC_INST_COUNT 0x88
#define PROC_ERR_CODE   0x90
#define INSTR_BASE      0x800

/* opcodes */
#define VADD            0x00u           /* dst [26:22], srcA [21:17], srcB [16:12]: flat vector op (5-bit id field, 16 descriptors) */
#define VSUB            0x01u
#define MADD            0x02u           /* same fields: matrix op, row by row, padding lanes = 0 */
#define MSUB            0x03u
#define MMUL            0x04u           /* matrix multiply C = A x B (A is M x K, B is K x N, C is M x N) */
#define VMUL            0x05u           /* element-wise product in Q1.15: (a * b) >> 15, 16 bits kept */
#define VDOT            0x06u           /* dot product: one 16-bit result in lane 0 of the result word */
#define MTRANS          0x07u           /* dst = srcA transposed (cols x rows), srcA in pool A, the srcB field is unused */
#define VLOAD           0x18u
#define SET_DDR_HI      0x10u
#define SET_DDR_LO      0x11u
#define SET_LBASE       0x12u           /* BRAM word address of the descriptor */
#define SET_STRIDE      0x13u           /* DDR row pitch in 256-bit words (32 bytes), 0 = contiguous */
#define SET_SHAPE       0x14u           /* rows [21:11], cols [10:0] in 16-bit elements */
#define VLOAD_PAIR      0x19u
#define VSTORE          0x1Au
#define WAIT            0x1Du
#define JUMP_OP         0x1Eu           /* pc = target [9:0]; bit 26 = wait: finish, raise DONE, wait for GO, then jump */

#define W(o, v)  Xil_Out32(REG + (o), (v))
#define R(o)     Xil_In32(REG + (o))

/* instruction builders */
#define INSTR(op, d, x)   (((u32)(op) << 27) | ((u32)(d) << 22) | (u32)(x))
#define DDR_HI(d, a)      INSTR(SET_DDR_HI, d, (u32)(a) >> 16)
#define DDR_LO(d, a)      INSTR(SET_DDR_LO, d, (u32)(a) & 0xFFFFu)
#define LBASE(d, base)    INSTR(SET_LBASE, d, base)
#define STRIDE(d, words)  INSTR(SET_STRIDE, d, words)
#define SHAPE(d, rows, cols) INSTR(SET_SHAPE, d, ((u32)(rows) << 11) | (u32)(cols))
#define LOAD_PAIR(a, b)   (((u32)VLOAD_PAIR << 27) | ((u32)(a) << 22) | ((u32)(b) << 17))
#define COMP(op, dst, a, b) (((u32)(op) << 27) | ((u32)(dst) << 22) | ((u32)(a) << 17) | ((u32)(b) << 12))
#define STORE(d)          INSTR(VSTORE, d, 0)
#define WAIT_IDLE(d)      (((u32)WAIT << 27) | ((u32)(d) << 22) | (1u << 21))
#define JUMP(target, wait) (((u32)JUMP_OP << 27) | ((u32)(wait) << 26) | (u32)(target))   /* target: instruction index */
#define COMP_S(op, dst, a, b) (COMP(op, dst, a, b) | (1u << 11))          /* VMUL.S: srcA is a 1 x 1 scalar */
#define LBASE_P(d, base, pool) INSTR(SET_LBASE, d, ((u32)(pool) << 16) | (u32)(base))   /* pool: 0 output buffer, 1 A, 2 B */
#define VLOAD_D(d, pool)  INSTR(VLOAD, d, (u32)(pool) << 20)              /* pool: 0 = A, 1 = B */

#define LANES           16              /* 16-bit elements per 256-bit word */
#define WORD_BYTES      32              /* bytes per word = DMA length unit */
#define PITCH(c)        ((((c) + LANES - 1) / LANES) * LANES)   /* padded row length in elements */

/* DDR buffers */
#define A_ADDR          0x10000000u     /* test 1: vectors */
#define B_ADDR          0x10100000u
#define R_ADDR          0x11000000u
#define MA_ADDR         0x12000000u     /* test 2: matrices */
#define MB_ADDR         0x12100000u
#define MR_ADDR         0x13000000u     /* MADD result */
#define MS_ADDR         0x13100000u     /* MSUB result */
#define TA_ADDR         0x14000000u     /* test 3: big matrices */
#define TB_ADDR         0x14100000u
#define TR_ADDR         0x15000000u

static int failures = 0;

/* ================================================================== printing helpers */

/* the bare minimum of xil_printf is used (%s %c %d), so this also works with the small printf */

static void put_num(u32 v, int width)            /* unsigned decimal, right aligned */
{
    char buf[12];
    int n = 0;

    if (v == 0) buf[n++] = '0';
    while (v) { buf[n++] = (char)('0' + v % 10); v /= 10; }
    for (int i = n; i < width; i++) xil_printf(" ");
    while (n) xil_printf("%c", buf[--n]);
}

static void put_hex4(u32 v)                      /* 4 hex digits */
{
    static const char hex[] = "0123456789abcdef";
    for (int s = 12; s >= 0; s -= 4) xil_printf("%c", hex[(v >> s) & 0xF]);
}

static void rule(char c)
{
    xil_printf("\r\n");
    for (int i = 0; i < 78; i++) xil_printf("%c", c);
    xil_printf("\r\n");
}

static void banner(const char *title)
{
    xil_printf("@TEST %s\r\n", title);                           /* first: the lines below belong to this test */
    rule('=');
    xil_printf(" %s", title);
    rule('=');
}

/* ---- output format (read by sw/simd_viewer.py) -------------------------------------------------
 * A line that starts with '@' is data for the viewer; every other line is only for people.
 *   @TEST <title>                               a new test
 *   @BLOCK <role> <rows> <cols> <pad> <title>   a vector (rows = 1) or a matrix
 *   @ROW <hex> <hex> ...                        its values, 4 hex digits each, rows * (cols + pad) in all
 *                                               (a block may be split over several @ROW lines)
 *   @PROGRAM <n>, then n lines @I <hex8>        the instruction words of the program that is run
 *   @RESULT <PASS|FAIL> <wrong> <checked> <name>  closes a case: everything printed since the last @RESULT
 *                                               (inputs, program, hardware result, expected) belongs to it
 *   @TILING <rows> <cols> <k> <tile>            test 15: the blocks of the next case are tiled matrices
 * role: in (input), hw (hardware output), exp (software reference), mid (an intermediate result that is
 *       never read back), exact (reference with one rounding at the end, test 15)
 */
static void put_hex8(u32 v)
{
    put_hex4(v >> 16);
    put_hex4(v & 0xFFFFu);
}

static void put_values(const volatile u16 *p, int n)             /* one @ROW line */
{
    xil_printf("@ROW");
    for (int i = 0; i < n; i++) {
        xil_printf(" ");
        put_hex4(p[i]);
    }
    xil_printf("\r\n");
}

/* a vector of n elements, 16 per @ROW line */
static void print_vector(const char *role, const char *title, const volatile u16 *v, int n)
{
    xil_printf("@BLOCK %s 1 %d 0 %s\r\n", role, n, title);
    for (int base = 0; base < n; base += 16)
        put_values(v + base, (n - base < 16) ? n - base : 16);
}

/* a rows x cols matrix stored with a row pitch of `pcols` elements; the pcols - cols padding lanes at the end of
 * every row are printed too (inputs: garbage on purpose, matrix results: must be 0) */
static void print_matrix(const char *role, const char *title, const volatile u16 *m, int rows, int cols, int pcols)
{
    xil_printf("@BLOCK %s %d %d %d %s\r\n", role, rows, cols, pcols - cols, title);
    for (int r = 0; r < rows; r++)
        put_values(m + r * pcols, pcols);
}

/* number of elements of hw that differ from exp */
static int diff16(const volatile u16 *hw, const u16 *exp, int n)
{
    int bad = 0;

    for (int i = 0; i < n; i++)
        bad += (hw[i] != exp[i]);
    return bad;
}

/* closes a case: PASS when bad == 0 */
static void verdict(const char *name, int bad, int checked)
{
    xil_printf("@RESULT %s %d %d %s\r\n", bad ? "FAIL" : "PASS", bad, checked, name);
    failures += bad;
}

/* the program that is about to run */
static void print_prog(const u32 *prog, int count)
{
    xil_printf("@PROGRAM %d\r\n", count);
    for (int i = 0; i < count; i++) {
        xil_printf("@I ");
        put_hex8(prog[i]);
        xil_printf("\r\n");
    }
}

/* write a program, start it, wait for DONE; returns 0 when it finished without error, otherwise the
 * processor's error code (1 opcode, 2 descriptor, 3 DMA, 4 size, 5 count), or 99 on a timeout */
static int run_raw(const u32 *prog, int count)
{
    print_prog(prog, count);
    for (int i = 0; i < count; i++)
        W(INSTR_BASE + 4 * i, prog[i]);
    W(PROC_INST_COUNT, count);
    W(PROC_CTRL, 1);

    u32 st = 0;
    for (u32 t = 0; t < 100000000u; t++) {
        st = R(PROC_STATUS);
        if (st & 0xC) break;                           /* DONE or ERROR */
    }
    if (!(st & 0xC)) return 99;                        /* never finished */

    if (st & 0x8) {
        int code = (int)R(PROC_ERR_CODE);
        W(PROC_CTRL, 0x8);                             /* CLR_ERR */
        return code ? code : 98;
    }
    return 0;
}

/* the same, printing the outcome; returns 0 when it finished without error */
static int run_program(const u32 *prog, int count)
{
    int err = run_raw(prog, count);

    if (err) {
        xil_printf("@RESULT FAIL 0 0 processor error code %d (1 opcode, 2 descriptor, 3 DMA, 4 size, 5 count, 99 timeout)\r\n", err);
        return -1;
    }
    xil_printf(" program of %d instructions finished\r\n", count);
    return 0;
}

/* ================================================================== 1. vector add */
#define N               8               /* number of 256-bit words, 1..1024 */
#define NE              (N * LANES)         /* elements */

static void test_vector(void)
{
    volatile u16 *a = (u16 *)A_ADDR;
    volatile u16 *b = (u16 *)B_ADDR;
    volatile u16 *r = (u16 *)R_ADDR;
    u16 exp[NE];

    banner("TEST 1: vector add  VADD  R = A + B");
    xil_printf(" %d words = %d elements, flat walk, A -> pool A, B -> pool B, R at output word 0\r\n", N, NE);
    xil_printf(" program: SET_* d0 (A), d1 (B), d2 (R) | VLOAD_PAIR d0,d1 | VADD d2,d0,d1 | VSTORE d2 | WAIT d2\r\n");

    /* the program: d0 = A, d1 = B, d2 = result */
    const u32 prog[] = {
        DDR_HI(0, A_ADDR), DDR_LO(0, A_ADDR), LBASE(0, 0), STRIDE(0, 0), SHAPE(0, 1, NE),
        DDR_HI(1, B_ADDR), DDR_LO(1, B_ADDR), LBASE(1, 0), STRIDE(1, 0), SHAPE(1, 1, NE),
        DDR_HI(2, R_ADDR), DDR_LO(2, R_ADDR), LBASE(2, 0), STRIDE(2, 0),   /* result: shape comes from the compute */
        LOAD_PAIR(0, 1),                                  /* d0 -> pool A, d1 -> pool B */
        COMP(VADD, 2, 0, 1),                              /* d2 = d0 + d1, starts once both are loaded */
        STORE(2),                                         /* store result (d2) */
        WAIT_IDLE(2),                                     /* wait for the store to finish */
    };

    for (int e = 0; e < NE; e++) {
        a[e] = (u16)e;
        b[e] = (u16)(100 + 3 * e);
        r[e] = 0xBEEF;                                    /* untouched marker */
        exp[e] = (u16)(a[e] + b[e]);
    }
    Xil_DCacheFlushRange(A_ADDR, NE * 2);
    Xil_DCacheFlushRange(B_ADDR, NE * 2);
    Xil_DCacheFlushRange(R_ADDR, NE * 2);

    print_vector("in", "Input A", a, NE);
    print_vector("in", "Input B", b, NE);

    if (run_program(prog, sizeof(prog) / sizeof(prog[0]))) { failures++; return; }

    Xil_DCacheInvalidateRange(R_ADDR, NE * 2);
    print_vector("hw", "Output R = A + B (hardware)", r, NE);
    print_vector("exp", "Expected R = A + B", exp, NE);
    verdict("test 1", diff16(r, exp, NE), NE);
}

/* ================================================================== 2. matrix add / sub */
#define MR_ROWS         6
#define MR_COLS         40              /* 2.5 words per row: the last word of a row is half used */
#define MR_PCOLS        PITCH(MR_COLS)  /* padded to a multiple of 16 elements = 3 words per row (48) */
#define MR_WORDS        (MR_ROWS * MR_PCOLS / LANES)
#define MR_BYTES        (MR_WORDS * WORD_BYTES)

static void test_matrix(void)
{
    volatile u16 *a  = (u16 *)MA_ADDR;
    volatile u16 *b  = (u16 *)MB_ADDR;
    volatile u16 *ra = (u16 *)MR_ADDR;
    volatile u16 *rs = (u16 *)MS_ADDR;
    u16 ea[MR_ROWS * MR_PCOLS];
    u16 es[MR_ROWS * MR_PCOLS];

    banner("TEST 2: matrix add / subtract  MADD, MSUB  (row by row)");
    xil_printf(" %d x %d matrices: %d columns = 2.5 words, rows padded to %d elements (3 words), %d words in all\r\n",
               MR_ROWS, MR_COLS, MR_COLS, MR_PCOLS, MR_WORDS);
    xil_printf(" the %d padding lanes of every row hold garbage in the inputs; the results must have 0000 there\r\n", MR_PCOLS - MR_COLS);
    xil_printf(" program: SET_* d0 (A), d1 (B), d2 (A+B), d3 (A-B) | VLOAD_PAIR d0,d1 | MADD d2,d0,d1 | MSUB d3,d0,d1\r\n");
    xil_printf("          | VSTORE d2 | VSTORE d3 | WAIT d3\r\n");

    /* d0 = A (pool A word 0), d1 = B (pool B word 0), d2 = A + B (output word 0), d3 = A - B (output word 32) */
    const u32 prog[] = {
        DDR_HI(0, MA_ADDR), DDR_LO(0, MA_ADDR), LBASE(0, 0), STRIDE(0, 0), SHAPE(0, MR_ROWS, MR_COLS),
        DDR_HI(1, MB_ADDR), DDR_LO(1, MB_ADDR), LBASE(1, 0), STRIDE(1, 0), SHAPE(1, MR_ROWS, MR_COLS),
        DDR_HI(2, MR_ADDR), DDR_LO(2, MR_ADDR), LBASE(2, 0),  STRIDE(2, 0),
        DDR_HI(3, MS_ADDR), DDR_LO(3, MS_ADDR), LBASE(3, 32), STRIDE(3, 0),
        LOAD_PAIR(0, 1),
        COMP(MADD, 2, 0, 1),                              /* d2 = d0 + d1, row by row */
        COMP(MSUB, 3, 0, 1),                              /* d3 = d0 - d1, runs after the MADD */
        STORE(2),
        STORE(3),
        WAIT_IDLE(3),
    };

    for (int r = 0; r < MR_ROWS; r++)
        for (int c = 0; c < MR_PCOLS; c++) {
            int i = r * MR_PCOLS + c;
            a[i]  = (c < MR_COLS) ? (u16)(r * 100 + c)      : 0xAAAA;   /* padding lanes hold garbage */
            b[i]  = (c < MR_COLS) ? (u16)(c * 7 + r + 1000) : 0x5555;
            ra[i] = 0xBEEF;                                              /* untouched marker */
            rs[i] = 0xBEEF;
            ea[i] = (c < MR_COLS) ? (u16)(a[i] + b[i]) : 0;              /* padding = 0 */
            es[i] = (c < MR_COLS) ? (u16)(a[i] - b[i]) : 0;
        }
    Xil_DCacheFlushRange(MA_ADDR, MR_BYTES);
    Xil_DCacheFlushRange(MB_ADDR, MR_BYTES);
    Xil_DCacheFlushRange(MR_ADDR, MR_BYTES);
    Xil_DCacheFlushRange(MS_ADDR, MR_BYTES);

    print_matrix("in", "Input A", a, MR_ROWS, MR_COLS, MR_PCOLS);
    print_matrix("in", "Input B", b, MR_ROWS, MR_COLS, MR_PCOLS);

    if (run_program(prog, sizeof(prog) / sizeof(prog[0]))) { failures++; return; }

    Xil_DCacheInvalidateRange(MR_ADDR, MR_BYTES);
    Xil_DCacheInvalidateRange(MS_ADDR, MR_BYTES);

    print_matrix("hw", "Output MADD: R = A + B (hardware)", ra, MR_ROWS, MR_COLS, MR_PCOLS);
    print_matrix("exp", "Expected A + B", ea, MR_ROWS, MR_COLS, MR_PCOLS);
    verdict("test 2 (MADD)", diff16(ra, ea, MR_ROWS * MR_PCOLS), MR_ROWS * MR_PCOLS);
    print_matrix("hw", "Output MSUB: R = A - B (hardware, 16-bit wrap-around)", rs, MR_ROWS, MR_COLS, MR_PCOLS);
    print_matrix("exp", "Expected A - B", es, MR_ROWS, MR_COLS, MR_PCOLS);
    verdict("test 2 (MSUB)", diff16(rs, es, MR_ROWS * MR_PCOLS), MR_ROWS * MR_PCOLS);
}

/* ================================================================== 3. strided tile */
#define BIG_ROWS        8
#define BIG_PW          16              /* big-matrix row pitch in 256-bit words */
#define BIG_PE          (BIG_PW * LANES) /* ... in 16-bit elements */
#define BIG_BYTES       (BIG_ROWS * BIG_PW * WORD_BYTES)
#define T_R0            2               /* tile position: row 2, word 4 (= element 64) */
#define T_C0W           4
#define T_ROWS          4
#define T_COLS          (2 * LANES)     /* 2 words per tile row */
#define T_ADDR_OFF      ((u32)WORD_BYTES * (T_R0 * BIG_PW + T_C0W))      /* byte offset of the tile's first word */

static void test_tile(void)
{
    volatile u16 *a = (u16 *)TA_ADDR;
    volatile u16 *b = (u16 *)TB_ADDR;
    volatile u16 *r = (u16 *)TR_ADDR;
    u16 ta[T_ROWS * T_COLS], tb[T_ROWS * T_COLS], tr[T_ROWS * T_COLS], te[T_ROWS * T_COLS];

    banner("TEST 3: tile of a bigger matrix  SET_STRIDE + MADD");
    xil_printf(" big matrices: %d rows x %d elements (%d words per row = the DMA row pitch)\r\n", BIG_ROWS, BIG_PE, BIG_PW);
    xil_printf(" tile: %d rows x %d elements at big-matrix row %d, element column %d (word %d)\r\n",
               T_ROWS, T_COLS, T_R0, T_C0W * LANES, T_C0W);
    xil_printf(" the load / store is one DMA transaction per tile row (%d words each);\r\n", T_COLS / LANES);
    xil_printf(" everything outside the tile in the result matrix has to stay 0\r\n");
    xil_printf(" program: SET_* with SET_STRIDE %d on d0 (A), d1 (B), d2 (R) | VLOAD_PAIR | MADD d2,d0,d1 | VSTORE d2\r\n", BIG_PW);

    const u32 prog[] = {
        DDR_HI(0, TA_ADDR + T_ADDR_OFF), DDR_LO(0, TA_ADDR + T_ADDR_OFF), LBASE(0, 0), STRIDE(0, BIG_PW), SHAPE(0, T_ROWS, T_COLS),
        DDR_HI(1, TB_ADDR + T_ADDR_OFF), DDR_LO(1, TB_ADDR + T_ADDR_OFF), LBASE(1, 0), STRIDE(1, BIG_PW), SHAPE(1, T_ROWS, T_COLS),
        DDR_HI(2, TR_ADDR + T_ADDR_OFF), DDR_LO(2, TR_ADDR + T_ADDR_OFF), LBASE(2, 0), STRIDE(2, BIG_PW),
        LOAD_PAIR(0, 1),                                  /* 4 DMA transactions of 2 words per input */
        COMP(MADD, 2, 0, 1),
        STORE(2),                                         /* 4 DMA transactions of 2 words into the big matrix */
        WAIT_IDLE(2),
    };

    for (int i = 0; i < BIG_ROWS * BIG_PE; i++) {
        a[i] = (u16)(i + 1);
        b[i] = (u16)(3 * i + 7);
        r[i] = 0;
    }
    Xil_DCacheFlushRange(TA_ADDR, BIG_BYTES);
    Xil_DCacheFlushRange(TB_ADDR, BIG_BYTES);
    Xil_DCacheFlushRange(TR_ADDR, BIG_BYTES);

    /* the tile as the program sees it: rows of the big matrices, T_COLS elements each */
    for (int row = 0; row < T_ROWS; row++)
        for (int c = 0; c < T_COLS; c++) {
            int i = (T_R0 + row) * BIG_PE + T_C0W * LANES + c;
            ta[row * T_COLS + c] = a[i];
            tb[row * T_COLS + c] = b[i];
            te[row * T_COLS + c] = (u16)(a[i] + b[i]);
        }
    print_matrix("in", "Input A tile (read from the big matrix with stride)", ta, T_ROWS, T_COLS, T_COLS);
    print_matrix("in", "Input B tile (read from the big matrix with stride)", tb, T_ROWS, T_COLS, T_COLS);

    if (run_program(prog, sizeof(prog) / sizeof(prog[0]))) { failures++; return; }

    Xil_DCacheInvalidateRange(TR_ADDR, BIG_BYTES);

    for (int row = 0; row < T_ROWS; row++)
        for (int c = 0; c < T_COLS; c++)
            tr[row * T_COLS + c] = r[(T_R0 + row) * BIG_PE + T_C0W * LANES + c];

    print_matrix("hw", "Output tile (written into the big result matrix)", tr, T_ROWS, T_COLS, T_COLS);
    print_matrix("exp", "Expected tile A + B", te, T_ROWS, T_COLS, T_COLS);
    print_matrix("hw", "Whole big result matrix (hardware): only the tile may be non-zero", r, BIG_ROWS, BIG_PE, BIG_PE);

    /* the whole result matrix, one character per 256-bit word:
     *   T tile word, correct    . untouched word, correct    X wrong value in the word */
    int bad = 0;
    xil_printf("\r\n Big result matrix, one character per 256-bit word (T = tile word, . = untouched, X = wrong)\r\n");
    xil_printf("          word: ");
    for (int w = 0; w < BIG_PW; w++) xil_printf("%c", (char)('0' + w % 10));
    xil_printf("\r\n");
    for (int row = 0; row < BIG_ROWS; row++) {
        xil_printf("         row ");
        put_num(row, 2);
        xil_printf(": ");
        for (int w = 0; w < BIG_PW; w++) {
            int in_tile = (row >= T_R0 && row < T_R0 + T_ROWS) && (w >= T_C0W && w < T_C0W + T_COLS / LANES);
            int wrong = 0;
            for (int l = 0; l < LANES; l++) {
                int i = row * BIG_PE + w * LANES + l;
                u16 want = in_tile ? (u16)(a[i] + b[i]) : 0;           /* outside the tile: untouched */
                if (r[i] != want) { wrong++; bad++; }
            }
            xil_printf("%c", wrong ? 'X' : (in_tile ? 'T' : '.'));
        }
        xil_printf("\r\n");
    }
    verdict("test 3", bad, BIG_ROWS * BIG_PE);
}

/* ================================================================== helpers for tests 4..11 */
#define X_A             0x16000000u     /* inputs */
#define X_B             0x16100000u
#define X_E             0x16200000u     /* third operand (E / F of the write-back test) */
#define X_R1            0x17000000u     /* results */
#define X_R2            0x17100000u
#define X_R3            0x17200000u

#define F_SCALAR_A      1               /* srcA is a 1 x 1 scalar (VMUL.S) */

static u32 gprog[40];                   /* the program under construction: the processor holds only 32 instructions
                                         * (INSTRUCTION_COUNT in SIMD_top.v); a longer program stops with error 5 */
static int glen;

static void emit(u32 w) { gprog[glen++] = w; }

/* a source descriptor: DRAM address, BRAM placement, shape; its result pool field is 0 */
static void p_mat_s(int d, u32 ddr, int rows, int cols, int base, int stride)    /* stride: DDR row pitch in words */
{
    emit(DDR_HI(d, ddr));
    emit(DDR_LO(d, ddr));
    emit(LBASE_P(d, base, 0));
    emit(STRIDE(d, stride));
    emit(SHAPE(d, rows, cols));
}

static void p_mat(int d, u32 ddr, int rows, int cols, int base)
{
    p_mat_s(d, ddr, rows, cols, base, 0);
}

/* a result descriptor: its shape comes from the compute. pool: 0 output buffer, 1 pool A, 2 pool B */
static void p_dst_s(int d, u32 ddr, int base, int pool, int stride)
{
    emit(DDR_HI(d, ddr));
    emit(DDR_LO(d, ddr));
    emit(LBASE_P(d, base, pool));
    emit(STRIDE(d, stride));
}

static void p_dst(int d, u32 ddr, int base, int pool)
{
    p_dst_s(d, ddr, base, pool, 0);
}

static u32 rng_state = 0x2545F491u;

static u16 rnd16(void)                  /* xorshift32 */
{
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 17;
    rng_state ^= rng_state << 5;
    return (u16)(rng_state >> 8);
}

/* Q1.15 product: signed 16 x 16 -> 32 bits, add 0.5 (0x4000), the low 15 bits dropped, 16 bits kept
 * (round half up, no saturation); matches DPU FRAC_BITS = 15, ROUND_EN = 1 */
static u16 narrow_q15(long long sum)
{
    return (u16)((sum + 0x4000LL) >> 15);   /* arithmetic shift of a signed value */
}

static u16 mulq(u16 a, u16 b)
{
    return narrow_q15((long long)(s16)a * (long long)(s16)b);
}

/* dot product: 48-bit accumulator in the hardware (a 64-bit sum here never overflows), then the same narrowing */
static u16 dot_ref(const u16 *a, const u16 *b, int n)
{
    long long sum = 0;

    for (int i = 0; i < n; i++)
        sum += (long long)(s16)a[i] * (long long)(s16)b[i];
    return narrow_q15(sum);
}

/* C = A x B for an m x k matrix (row pitch pa) and a k x n matrix (row pitch pb); the result has the pitch pb,
 * its padding columns are 0 */
static void ref_mmul(const volatile u16 *a, int pa, const volatile u16 *b, int pb, int m, int k, int n, u16 *e)
{
    for (int i = 0; i < m; i++)
        for (int c = 0; c < pb; c++) {
            long long sum = 0;
            if (c < n)
                for (int kk = 0; kk < k; kk++)
                    sum += (long long)(s16)a[i * pa + kk] * (long long)(s16)b[kk * pb + c];
            e[i * pb + c] = (c < n) ? narrow_q15(sum) : 0;
        }
}

static void case_result(const char *name, int bad, int n)
{
    verdict(name, bad, n);
}

/* compare n elements, print the first few differences in hex, return the number of differences */
static int compare16(const volatile u16 *hw, const u16 *exp, int n)
{
    int bad = 0;

    for (int i = 0; i < n; i++)
        if (hw[i] != exp[i]) {
            if (bad < 6) {
                xil_printf("     element %d: hardware ", i);
                put_hex4(hw[i]);
                xil_printf(", expected ");
                put_hex4(exp[i]);
                xil_printf("\r\n");
            }
            bad++;
        }
    return bad;
}

/* the 4 elements after a result must still hold the marker the test wrote there */
static int guard_bad(const volatile u16 *r, int n)
{
    int bad = 0;

    for (int i = n; i < n + 4; i++)
        if (r[i] != 0xBEEF) bad++;
    if (bad) xil_printf("     the write DMA wrote past the end of the result (%d words)\r\n", bad);
    return bad;
}

static void settle(void)                /* let the DMAs of an aborted program finish */
{
    for (volatile u32 i = 0; i < 4000000u; i++) { }
}

/* runs gprog; returns 0 when it finished without error */
static int run_case(const char *name)
{
    int err = run_raw(gprog, glen);

    if (err) {
        xil_printf("@RESULT FAIL 0 0 %s: processor error code %d\r\n", name, err);
        failures++;
        return -1;
    }
    return 0;
}

/* one compute on vectors: d0 = A, d1 = B, d2 = op(A, B), stored to X_R1.
 * A and B have n_in elements (A is one scalar with F_SCALAR_A); n_out elements of the result are compared.
 * The padding lanes of the last input word and the unused lanes of a scalar word hold garbage on purpose. */
static void vec_case(const char *name, u32 op, int flags, const u16 *a, const u16 *b, int n_in,
                     const u16 *exp, int n_out)
{
    volatile u16 *pa = (u16 *)X_A;
    volatile u16 *pb = (u16 *)X_B;
    volatile u16 *pr = (u16 *)X_R1;
    int scalar  = flags & F_SCALAR_A;
    int words   = (n_in + LANES - 1) / LANES;

    for (int i = 0; i < words * LANES; i++) {
        pb[i] = (i < n_in) ? b[i] : 0x7FFF;
        if (!scalar) pa[i] = (i < n_in) ? a[i] : 0x7FFF;
    }
    if (scalar)
        for (int i = 0; i < LANES; i++) pa[i] = (i == 0) ? a[0] : 0xAAAA;
    for (int i = 0; i < n_out + 4; i++) pr[i] = 0xBEEF;
    Xil_DCacheFlushRange(X_A, words * WORD_BYTES);
    Xil_DCacheFlushRange(X_B, words * WORD_BYTES);
    Xil_DCacheFlushRange(X_R1, (n_out + 4) * 2);

    glen = 0;
    p_mat(0, X_A, 1, scalar ? 1 : n_in, 0);
    p_mat(1, X_B, 1, n_in, 0);
    p_dst(2, X_R1, 0, 0);
    emit(LOAD_PAIR(0, 1));
    emit(scalar ? COMP_S(op, 2, 0, 1) : COMP(op, 2, 0, 1));
    emit(STORE(2));
    emit(WAIT_IDLE(2));
    print_vector("in", scalar ? "Input A (scalar)" : "Input A", a, scalar ? 1 : n_in);
    print_vector("in", "Input B", b, n_in);
    if (run_case(name)) return;

    Xil_DCacheInvalidateRange(X_R1, (n_out + 4) * 2);
    print_vector("hw", "Output (hardware)", pr, n_out);
    print_vector("exp", "Expected", exp, n_out);
    int bad = compare16(pr, exp, n_out) + guard_bad(pr, n_out);
    case_result(name, bad, n_out);
}

/* VDOT: the result is one word, the dot product in lane 0 and 0 in the other 15 lanes */
static void dot_case(const char *name, const u16 *a, const u16 *b, int n)
{
    u16 exp[LANES];

    exp[0] = dot_ref(a, b, n);
    for (int i = 1; i < LANES; i++) exp[i] = 0;
    vec_case(name, VDOT, 0, a, b, n, exp, LANES);
}

/* C = A x B for random m x k and k x n matrices; the padding columns of the result have to be 0 */
static void mmul_case(const char *name, int m, int k, int n)
{
    volatile u16 *a = (u16 *)X_A;
    volatile u16 *b = (u16 *)X_B;
    volatile u16 *r = (u16 *)X_R1;
    static u16 e[32 * 32];
    int pa = PITCH(k);                      /* row pitches in elements: rows are padded to whole words */
    int pb = PITCH(n);

    for (int i = 0; i < m; i++)
        for (int j = 0; j < pa; j++) a[i * pa + j] = (j < k) ? (u16)(rnd16() & 0x1FFF) : 0x5555;   /* 0..8191 (0.25): positive, results below 32767 */
    for (int i = 0; i < k; i++)
        for (int j = 0; j < pb; j++) b[i * pb + j] = (j < n) ? (u16)(rnd16() & 0x1FFF) : 0xAAAA;
    for (int i = 0; i < m * pb + 4; i++) r[i] = 0xBEEF;
    Xil_DCacheFlushRange(X_A, m * pa * 2);
    Xil_DCacheFlushRange(X_B, k * pb * 2);
    Xil_DCacheFlushRange(X_R1, (m * pb + 4) * 2);
    ref_mmul(a, pa, b, pb, m, k, n, e);

    xil_printf("\r\n  ---- %s ----\r\n", name);

    glen = 0;
    p_mat(0, X_A, m, k, 0);
    p_mat(1, X_B, k, n, 0);
    p_dst(2, X_R1, 0, 0);
    emit(LOAD_PAIR(0, 1));
    emit(COMP(MMUL, 2, 0, 1));
    emit(STORE(2));
    emit(WAIT_IDLE(2));
    print_matrix("in", "Input A", a, m, k, pa);
    print_matrix("in", "Input B", b, k, n, pb);
    if (run_case(name)) return;

    Xil_DCacheInvalidateRange(X_R1, (m * pb + 4) * 2);
    print_matrix("hw", "Output C = A x B (hardware)", r, m, n, pb);
    print_matrix("exp", "Expected C = A x B", e, m, n, pb);
    int bad = compare16(r, e, m * pb) + guard_bad(r, m * pb);
    case_result(name, bad, m * pb);
}

/* B = A^T for a random m x n matrix: B is n x m, its rows are padded to whole words, the padding is 0 */
static void trans_case(const char *name, int m, int n)
{
    volatile u16 *a = (u16 *)X_A;
    volatile u16 *r = (u16 *)X_R1;
    static u16 e[48 * 48];
    int pa = PITCH(n);                      /* source row pitch */
    int pr = PITCH(m);                      /* result row pitch */

    for (int i = 0; i < m; i++)
        for (int j = 0; j < pa; j++) a[i * pa + j] = (j < n) ? rnd16() : 0x5555;
    for (int i = 0; i < n * pr + 4; i++) r[i] = 0xBEEF;
    Xil_DCacheFlushRange(X_A, m * pa * 2);
    Xil_DCacheFlushRange(X_R1, (n * pr + 4) * 2);
    for (int c = 0; c < n; c++)
        for (int j = 0; j < pr; j++) e[c * pr + j] = (j < m) ? a[j * pa + c] : 0;

    xil_printf("\r\n  ---- %s ----\r\n", name);

    glen = 0;
    p_mat(0, X_A, m, n, 0);
    p_dst(2, X_R1, 0, 0);
    emit(VLOAD_D(0, 0));                    /* d0 -> pool A */
    emit(COMP(MTRANS, 2, 0, 0));
    emit(STORE(2));
    emit(WAIT_IDLE(2));
    print_matrix("in", "Input A", a, m, n, pa);
    if (run_case(name)) return;

    Xil_DCacheInvalidateRange(X_R1, (n * pr + 4) * 2);
    print_matrix("hw", "Output B = A^T (hardware)", r, n, m, pr);
    print_matrix("exp", "Expected B = A^T", e, n, m, pr);
    int bad = compare16(r, e, n * pr) + guard_bad(r, n * pr);
    case_result(name, bad, n * pr);
}

/* ================================================================== 8b. MTRANS */
static void test_transpose(void)
{
    banner("TEST 8b: transpose  MTRANS  (B = A^T, one element per cycle, padding of B must be 0)");
    trans_case("1x1", 1, 1);
    trans_case("4x4", 4, 4);
    trans_case("row vector 1x20 -> column 20x1", 1, 20);
    trans_case("column vector 20x1 -> row 1x20", 20, 1);
    trans_case("3x5 (neither a multiple of 16)", 3, 5);
    trans_case("16x16 (exactly one block and one word)", 16, 16);
    trans_case("17x17 (one element into the 2nd block and word)", 17, 17);
    trans_case("20x40 (several blocks, the last one partial)", 20, 40);
    trans_case("40x20", 40, 20);
    trans_case("32x32", 32, 32);
}

/* ================================================================== 4. VSUB */
static void test_vsub(void)
{
    u16 a[32], b[32], e[32];
    static const u16 ca[8] = {0x0000, 0x0001, 0x8000, 0xFFFF, 0x7FFF, 0x0000, 100, 0x1234};
    static const u16 cb[8] = {0x0001, 0xFFFF, 0x0001, 0xFFFF, 0xFFFF, 0x0000, 200, 0x1234};

    banner("TEST 4: vector subtract  VSUB  (16-bit wrap-around corners)");
    for (int i = 0; i < 32; i++) {
        a[i] = (i < 8) ? ca[i] : rnd16();
        b[i] = (i < 8) ? cb[i] : rnd16();
        e[i] = (u16)(a[i] - b[i]);
    }
    vec_case("VSUB: 8 corner pairs + 24 random elements", VSUB, 0, a, b, 32, e, 32);
}

/* ================================================================== 5. VMUL */
static void test_vmul(void)
{
    u16 a[32], b[32], e[32];
    /* 0.5*0.25, -0.5*0.25, -1*-1 (wraps), max*max, x*0, 0*x, -1*max, -1*-1 in 16-bit steps */
    static const u16 ca[8] = {0x4000, 0xC000, 0x8000, 0x7FFF, 0x0000, 0x1234, 0x8000, 0xFFFF};
    static const u16 cb[8] = {0x2000, 0x2000, 0x8000, 0x7FFF, 0x1234, 0x0000, 0x7FFF, 0xFFFF};

    banner("TEST 5: element-wise multiply  VMUL  (Q1.15: (a * b) >> 15)");
    for (int i = 0; i < 32; i++) {
        a[i] = (i < 8) ? ca[i] : rnd16();
        b[i] = (i < 8) ? cb[i] : rnd16();
        e[i] = mulq(a[i], b[i]);
    }
    if (e[0] != 0x1000 || e[1] != 0xF000 || e[2] != 0x8000 || e[3] != 0x7FFE) {
        xil_printf("@RESULT FAIL 0 0 the software reference itself is wrong on the known values\r\n");
        failures++;
    }
    vec_case("VMUL: 8 corner pairs + 24 random elements", VMUL, 0, a, b, 32, e, 32);
}

/* ================================================================== 6. VMUL.S */
static void test_vmul_s(void)
{
    u16 s[1], b[16], e[16];
    static const u16 cb[6] = {0x2000, 0xC000, 0x8000, 0x7FFF, 0x0000, 0x0001};

    banner("TEST 6: scalar x vector  VMUL.S  (srcA is a 1 x 1 scalar)");
    for (int i = 0; i < 16; i++) b[i] = (i < 6) ? cb[i] : rnd16();

    s[0] = 0x4000;                                              /* 0.5 */
    for (int i = 0; i < 16; i++) e[i] = mulq(s[0], b[i]);
    vec_case("VMUL.S: scalar 0.5 x 16 elements", VMUL, F_SCALAR_A, s, b, 16, e, 16);

    s[0] = 0x8000;                                              /* -1.0 */
    for (int i = 0; i < 16; i++) e[i] = mulq(s[0], b[i]);
    vec_case("VMUL.S: scalar -1.0 x 16 elements", VMUL, F_SCALAR_A, s, b, 16, e, 16);
}

/* ================================================================== 7. VDOT */
static void test_vdot(void)
{
    u16 a[256], b[256];
    static const u16 a5[5] = {0x4000, 0x2000, 0xC000, 0x1000, 0x7FFF};
    static const u16 b5[5] = {0x2000, 0x2000, 0x4000, 0x0001, 0x7FFF};

    banner("TEST 7: dot product  VDOT  (one 16-bit result in lane 0)");

    for (int i = 0; i < 64; i++) { a[i] = rnd16(); b[i] = rnd16(); }
    dot_case("VDOT: 64 elements (4 words)", a, b, 64);

    dot_case("VDOT: 5 elements, the padding lanes of the word hold 0x7FFF and must not count", a5, b5, 5);

    a[0] = 0x4000; b[0] = 0x2000;
    dot_case("VDOT: 1 element (0.5 * 0.25 = 0x1000)", a, b, 1);

    for (int i = 0; i < 255; i++) { a[i] = rnd16(); b[i] = rnd16(); }
    dot_case("VDOT: 255 elements (16 words, the last one holds 15 elements)", a, b, 255);
}

/* ================================================================== 8. MMUL */
static void test_mmul(void)
{
    banner("TEST 8: matrix multiply  MMUL  (C = A x B, random data, padding columns of C must be 0)");
    mmul_case("4x4 times 4x4", 4, 4, 4);
    mmul_case("1x1 times 1x1", 1, 1, 1);
    mmul_case("K = 1: 5x1 times 1x9 (outer product)", 5, 1, 9);
    mmul_case("K and N not multiples of 16: 3x5 times 5x7", 3, 5, 7);
    mmul_case("vector x matrix: 1x5 times 5x6", 1, 5, 6);
    mmul_case("matrix x column: 6x3 times 3x1", 6, 3, 1);
    mmul_case("8x8 times 8x8", 8, 8, 8);
    mmul_case("K and N cross a word: 5x20 times 20x24", 5, 20, 24);
    mmul_case("16x16 times 16x16 (exactly one word per row)", 16, 16, 16);
    mmul_case("17x17 times 17x17 (one element into the 2nd word)", 17, 17, 17);
}

/* ================================================================== 9. result written into pool A / B */
/* C1 = A x B is written into input buffer A (to_b = 0) or B (to_b = 1) instead of the output buffer, then
 *   to_b = 0:  C2 = C1 x E     (E is n x p, loaded into pool B)
 *   to_b = 1:  C2 = F x C1     (F is p x m, loaded into pool A)
 * and C2 is stored. C1 is never stored (it is not in the output buffer). A is m x k, B is k x n. */
static void wb_case(const char *name, int to_b, int m, int k, int n, int p)
{
    volatile u16 *a = (u16 *)X_A;
    volatile u16 *b = (u16 *)X_B;
    volatile u16 *x = (u16 *)X_E;
    volatile u16 *r = (u16 *)X_R1;
    static u16 c1[32 * 32], e2[32 * 32];
    int pk = PITCH(k), pn = PITCH(n), pp = PITCH(p), pm = PITCH(m);
    int xr = to_b ? p : n;                      /* rows / row pitch of the third operand */
    int xp = to_b ? pm : pp;
    int nout = to_b ? p * pn : m * pp;

    for (int i = 0; i < m; i++)  for (int j = 0; j < pk; j++) a[i * pk + j] = (j < k) ? rnd16() : 0x5555;
    for (int i = 0; i < k; i++)  for (int j = 0; j < pn; j++) b[i * pn + j] = (j < n) ? rnd16() : 0xAAAA;
    for (int i = 0; i < xr; i++) for (int j = 0; j < xp; j++)
        x[i * xp + j] = (j < (to_b ? m : p)) ? rnd16() : 0x5555;
    for (int i = 0; i < nout + 4; i++) r[i] = 0xBEEF;
    Xil_DCacheFlushRange(X_A, m * pk * 2);
    Xil_DCacheFlushRange(X_B, k * pn * 2);
    Xil_DCacheFlushRange(X_E, xr * xp * 2);
    Xil_DCacheFlushRange(X_R1, (nout + 4) * 2);

    ref_mmul(a, pk, b, pn, m, k, n, c1);                         /* C1: m x n, pitch pn */
    if (to_b) ref_mmul(x, pm, c1, pn, p, m, n, e2);              /* F x C1: p x n, pitch pn */
    else      ref_mmul(c1, pn, x, pp, m, n, p, e2);              /* C1 x E: m x p, pitch pp */

    glen = 0;
    p_mat(0, X_A, m, k, 0);                                      /* A: pool A word 0 */
    p_mat(1, X_B, k, n, 0);                                      /* B: pool B word 0 */
    if (to_b) p_mat(4, X_E, p, m, 512);                          /* F: pool A word 512 */
    else      p_mat(4, X_E, n, p, 512);                          /* E: pool B word 512 */
    p_dst(2, X_R2, 700, to_b ? 2 : 1);                           /* C1: word 700 of pool B / pool A (never stored) */
    p_dst(3, X_R1, 0, 0);                                        /* C2: output buffer */
    emit(LOAD_PAIR(0, 1));
    emit(VLOAD_D(4, to_b ? 0 : 1));
    emit(COMP(MMUL, 2, 0, 1));                                   /* C1 = A x B, goes into the pool */
    emit(to_b ? COMP(MMUL, 3, 4, 2) : COMP(MMUL, 3, 2, 4));      /* C2 reads C1 from the pool */
    emit(STORE(3));
    emit(WAIT_IDLE(3));
    print_matrix("in", "Input A", a, m, k, pk);
    print_matrix("in", "Input B", b, k, n, pn);
    print_matrix("in", to_b ? "Input F (loaded into pool A)" : "Input E (loaded into pool B)", x, xr, to_b ? m : p, xp);
    print_matrix("mid", "C1 = A x B expected (kept in the pool, never read back)", c1, m, n, pn);
    if (run_case(name)) return;

    Xil_DCacheInvalidateRange(X_R1, (nout + 4) * 2);
    {
        int rrows = to_b ? p : m;                                /* C2: p x n (pitch pn) or m x p (pitch pp) */
        int rcols = to_b ? n : p;
        int rpit  = to_b ? pn : pp;
        print_matrix("hw", "Output C2 (hardware)", r, rrows, rcols, rpit);
        print_matrix("exp", "Expected C2", e2, rrows, rcols, rpit);
    }
    int bad = compare16(r, e2, nout) + guard_bad(r, nout);
    case_result(name, bad, nout);
}

static void test_writeback(void)
{
    banner("TEST 9: results written into pool A / B  (SET_LBASE pool field) and used by the next MMUL");
    wb_case("(A x B) x E, C1 into pool A: 5x6 . 6x7 . 7x9", 0, 5, 6, 7, 9);
    wb_case("F x (A x B), C1 into pool B: 3x4 . 4x5 . 5x6", 1, 4, 5, 6, 3);
}

/* ================================================================== 10. high ids d10..d15, two VDOTs */
static void test_high_ids(void)
{
    volatile u16 *r1 = (u16 *)X_R1;
    volatile u16 *r2 = (u16 *)X_R2;
    volatile u16 *r3 = (u16 *)X_R3;
    volatile u16 *pa = (u16 *)X_A;
    volatile u16 *pb = (u16 *)X_B;
    u16 a[LANES], b[LANES], eadd[LANES], edot[LANES];

    banner("TEST 10: the highest descriptors d10..d15, two VDOTs one after the other");
    for (int i = 0; i < 16; i++) {
        a[i] = rnd16();
        b[i] = rnd16();
        eadd[i] = (u16)(a[i] + b[i]);
        pa[i] = a[i];
        pb[i] = b[i];
    }
    edot[0] = dot_ref(a, b, 16);
    for (int i = 1; i < LANES; i++) edot[i] = 0;
    for (int i = 0; i < LANES + 4; i++) r1[i] = 0xBEEF;          /* result + guard marker */
    for (int i = 0; i < LANES + 4; i++) { r2[i] = 0xBEEF; r3[i] = 0xBEEF; }
    Xil_DCacheFlushRange(X_A, 32);
    Xil_DCacheFlushRange(X_B, 32);
    Xil_DCacheFlushRange(X_R1, 64);
    Xil_DCacheFlushRange(X_R2, 64);
    Xil_DCacheFlushRange(X_R3, 64);

    glen = 0;
    p_mat(10, X_A, 1, 16, 0);                                    /* d10 = A (pool A), d11 = B (pool B) */
    p_mat(11, X_B, 1, 16, 0);
    p_dst(15, X_R1, 0, 0);                                       /* d15 = A + B, d13 = A . B, d12 = A . B again */
    p_dst(13, X_R2, 20, 0);
    p_dst(12, X_R3, 40, 0);
    emit(LOAD_PAIR(10, 11));
    emit(COMP(VADD, 15, 10, 11));
    emit(COMP(VDOT, 13, 10, 11));
    emit(COMP(VDOT, 12, 10, 11));                                /* the accumulators must restart: same sum again */
    emit(STORE(15));
    emit(STORE(13));
    emit(STORE(12));
    emit(WAIT_IDLE(12));
    print_vector("in", "Input d10 (A)", a, 16);
    print_vector("in", "Input d11 (B)", b, 16);
    if (run_case("descriptors d10..d15")) return;

    Xil_DCacheInvalidateRange(X_R1, 64);
    Xil_DCacheInvalidateRange(X_R2, 64);
    Xil_DCacheInvalidateRange(X_R3, 64);
    print_vector("hw", "d15 = d10 + d11 (hardware)", r1, 16);
    print_vector("exp", "Expected d10 + d11", eadd, 16);
    case_result("d15 = d10 + d11 (VADD)", compare16(r1, eadd, 16) + guard_bad(r1, 16), 16);
    print_vector("hw", "d13 = d10 . d11 (hardware)", r2, LANES);
    print_vector("exp", "Expected dot product", edot, LANES);
    case_result("d13 = d10 . d11 (VDOT)", compare16(r2, edot, LANES) + guard_bad(r2, LANES), LANES);
    print_vector("hw", "d12 = d10 . d11, second VDOT (hardware)", r3, LANES);
    print_vector("exp", "Expected dot product", edot, LANES);
    case_result("d12 = d10 . d11 (second VDOT)", compare16(r3, edot, LANES) + guard_bad(r3, LANES), LANES);
}

/* ================================================================== 11. error codes */
static void err_case(const char *name, int expected)
{
    int err = run_raw(gprog, glen);

    if (err == expected) {
        xil_printf("@RESULT PASS 0 0 %s: error code %d as expected\r\n", name, err);
    } else {
        xil_printf("@RESULT FAIL 0 0 %s: error code %d, expected %d\r\n", name, err, expected);
        failures++;
    }
    settle();
}

static void test_errors(void)
{
    banner("TEST 11: bad programs must stop with the right error code  (1 opcode, 2 descriptor, 4 size)");

    glen = 0;                                                    /* K of A (8) is not the row count of B (4) */
    p_mat(0, X_A, 4, 8, 0);
    p_mat(1, X_B, 4, 4, 0);
    p_dst(2, X_R1, 0, 0);
    emit(LOAD_PAIR(0, 1));
    emit(COMP(MMUL, 2, 0, 1));
    err_case("MMUL with cols(A) different from rows(B)", 4);

    glen = 0;                                                    /* the result sits in pool A only, nothing to store */
    p_mat(0, X_A, 1, 32, 0);
    p_mat(1, X_B, 1, 32, 0);
    p_dst(2, X_R1, 100, 1);
    emit(LOAD_PAIR(0, 1));
    emit(COMP(VADD, 2, 0, 1));
    emit(STORE(2));
    err_case("VSTORE of a result that was written only into pool A", 2);

    glen = 0;
    emit(LBASE_P(2, 0, 3));                                      /* there is no pool 3 */
    err_case("SET_LBASE with destination pool 3", 1);

    glen = 0;
    emit(VLOAD_D(9, 0));                                         /* d9 is never configured by any test */
    err_case("VLOAD of an unconfigured descriptor d9", 2);

    glen = 0;
    emit(VLOAD_D(16, 0));                                        /* the table has 16 descriptors: id 16 is rejected */
    err_case("descriptor id 16 is beyond the 16-entry table", 2);

    glen = 0;
    emit(COMP(VADD, 2, 0, 17));                                  /* srcB id 17 */
    err_case("compute with srcB id 17 is beyond the table", 2);

    glen = 0;
    emit(0x08u << 27);                                           /* reserved opcode 01000 */
    err_case("reserved opcode 01000", 1);

    glen = 0;
    emit(JUMP(5, 0));                                            /* a 1-instruction program: target 5 is outside it */
    err_case("JUMP target beyond the program", 5);

    glen = 0;
    emit(JUMP(1, 1));                                            /* the wait bit does not change the check */
    err_case("JUMP (wait) target beyond the program", 5);
}

/* ================================================================== 12..14. JUMP and the GO handshake */
/* One round = VLOAD_PAIR, VADD, VSTORE on 64 elements (4 words), the same descriptors every round. The PS puts new
 * random input into DDR before every round and clears the result region to a marker, so a stale DONE or a stale
 * result shows up as a wrong value. */
#define J_NE            64

static u16 j_exp[J_NE];

static void j_new_round(void)                   /* PS side: new input in DDR, result region cleared */
{
    volatile u16 *a = (u16 *)X_A;
    volatile u16 *b = (u16 *)X_B;
    volatile u16 *r = (u16 *)X_R1;

    for (int i = 0; i < J_NE; i++) {
        a[i] = rnd16();
        b[i] = rnd16();
        j_exp[i] = (u16)(a[i] + b[i]);
    }
    for (int i = 0; i < J_NE + 4; i++) r[i] = 0xBEEF;
    Xil_DCacheFlushRange(X_A, J_NE * 2);
    Xil_DCacheFlushRange(X_B, J_NE * 2);
    Xil_DCacheFlushRange(X_R1, (J_NE + 4) * 2);
    print_vector("in", "Input A", a, J_NE);
    print_vector("in", "Input B", b, J_NE);
}

static void j_setup(void)                       /* descriptors, set once: d0 = A, d1 = B, d2 = result */
{
    glen = 0;
    p_mat(0, X_A, 1, J_NE, 0);
    p_mat(1, X_B, 1, J_NE, 0);
    p_dst(2, X_R1, 0, 0);
}

static void j_body(void)                        /* one round */
{
    emit(LOAD_PAIR(0, 1));
    emit(COMP(VADD, 2, 0, 1));
    emit(STORE(2));
}

static void j_load(void)                        /* write gprog into the instruction memory (START is separate) */
{
    print_prog(gprog, glen);
    for (int i = 0; i < glen; i++)
        W(INSTR_BASE + 4 * i, gprog[i]);
    W(PROC_INST_COUNT, glen);
}

/* poll PROC_STATUS until one of the bits in `mask` is set; 0 on a timeout */
static u32 j_poll(u32 mask)
{
    for (u32 t = 0; t < 4000000u; t++) {
        u32 st = R(PROC_STATUS);
        if (st & mask) return st;
    }
    return 0;
}

/* the round's result in DDR against the reference */
static void j_check(const char *name)
{
    volatile u16 *r = (u16 *)X_R1;

    Xil_DCacheInvalidateRange(X_R1, (J_NE + 4) * 2);
    print_vector("hw", "Output (hardware)", r, J_NE);
    print_vector("exp", "Expected A + B", j_exp, J_NE);
    case_result(name, compare16(r, j_exp, J_NE) + guard_bad(r, J_NE), J_NE);
}

/* the program is waiting for the PS: DONE and BUSY both set. returns 0 when so */
static int j_expect_waiting(const char *name)
{
    u32 st = j_poll(ST_DONE | ST_ERR);

    if (st == 0 || (st & ST_ERR)) {
        xil_printf("@RESULT FAIL 0 0 %s: no DONE (status %d)\r\n", name, (int)st);
        failures++;
        return -1;
    }
    if (!(st & ST_BUSY)) {
        xil_printf("@RESULT FAIL 0 0 %s: DONE but BUSY is 0, the program ended instead of waiting for GO\r\n", name);
        failures++;
        return -1;
    }
    return 0;
}

/* the program has ended (DONE, BUSY = 0). returns 0 when so */
static int j_expect_finished(const char *name)
{
    u32 st = j_poll(ST_DONE | ST_ERR);

    if (st == 0 || (st & ST_ERR)) {
        xil_printf("@RESULT FAIL 0 0 %s: no DONE (status %d)\r\n", name, (int)st);
        failures++;
        return -1;
    }
    if (st & ST_BUSY) {
        xil_printf("@RESULT FAIL 0 0 %s: DONE and BUSY, the program is still waiting for a GO\r\n", name);
        failures++;
        return -1;
    }
    return 0;
}

/* 3 rounds: round, JUMP <next>,1, round, JUMP <next>,1, round. The target is the next instruction: the wait is a
 * sync point with the PS, the program does not loop and ends after the last round. */
static void test_jump_sync(void)
{
    banner("TEST 12: JUMP <next>,wait  and  PROC_CTRL.GO  (3 rounds, new input every round)");
    xil_printf(" program: setup | round | JUMP next,wait | round | JUMP next,wait | round | WAIT\r\n");
    xil_printf(" PS: START, then per round: wait for DONE with BUSY (program is waiting), check the result,\r\n");
    xil_printf("     new input, GO. After the last round the program ends (DONE, BUSY = 0).\r\n");

    j_setup();
    for (int k = 0; k < 3; k++) {
        j_body();
        if (k < 2) emit(JUMP(glen + 1, 1));                      /* sync point, then on to the next instruction */
    }
    emit(WAIT_IDLE(2));

    j_new_round();
    j_load();
    W(PROC_CTRL, CTRL_START);

    for (int k = 0; k < 3; k++) {
        char name[24] = "round 0";
        name[6] = (char)('0' + k);

        if (k < 2) { if (j_expect_waiting(name)) return; }
        else       { if (j_expect_finished(name)) return; }
        j_check(name);

        if (k < 2) {
            j_new_round();                                       /* result region cleared, new input */
            W(PROC_CTRL, CTRL_GO);
        }
    }
}

/* a program with one sync point between two rounds */
static void j_two_rounds(void)
{
    j_setup();
    j_body();
    emit(JUMP(glen + 1, 1));
    j_body();
    emit(WAIT_IDLE(2));
}

/* early GO is remembered, GO while idle is ignored */
static void test_jump_go_rules(void)
{
    banner("TEST 13: GO is sticky until used, and ignored while the processor is idle");

    /* (a) a GO right after START: it arrives before the program reaches the wait and has to be remembered, so
     *     the wait passes by itself and the program finishes without another GO */
    j_two_rounds();
    j_new_round();
    j_load();
    W(PROC_CTRL, CTRL_START);
    W(PROC_CTRL, CTRL_GO);
    if (j_expect_finished("early GO: the program ends without a second GO") == 0)
        j_check("early GO: result");

    /* (b) a GO while idle must not be remembered: the next program has to stop at its wait */
    W(PROC_CTRL, CTRL_GO);                                       /* idle: ignored */
    j_new_round();
    j_load();
    W(PROC_CTRL, CTRL_START);
    if (j_expect_waiting("GO while idle: the program waits at the sync point") == 0) {
        j_check("GO while idle: round 0");
        j_new_round();
        W(PROC_CTRL, CTRL_GO);
        if (j_expect_finished("GO while idle: after the GO") == 0)
            j_check("GO while idle: round 1");
    }
}

/* backward JUMP with the wait bit: the same round runs once per GO. Nothing stops it (no CSR for that), so
 * this test is the last one; a reset of the PL is needed afterwards. */
static void test_jump_loop(void)
{
    banner("TEST 14: JUMP back to the round + wait  (loop, one round per GO, 4 rounds)");
    xil_printf(" program: setup | loop: round | JUMP loop,wait   (descriptors are set once, only the round repeats)\r\n");
    xil_printf(" the program keeps waiting for a GO at the end: reset the PL before running anything else\r\n");

    j_setup();
    int loop_pc = glen;
    j_body();
    emit(JUMP(loop_pc, 1));

    j_new_round();
    j_load();
    W(PROC_CTRL, CTRL_START);

    for (int k = 0; k < 4; k++) {
        char name[24] = "loop round 0";
        name[11] = (char)('0' + k);

        if (j_expect_waiting(name)) return;
        j_check(name);
        if (k < 3) {
            j_new_round();
            W(PROC_CTRL, CTRL_GO);
        }
    }
}

/* ================================================================== 15. 64 x 64 matrix multiply, 16 x 16 tiles */
/* C = A x B for 64 x 64 matrices (Q1.15 elements, row-major, 4 words = 64 elements per row in DDR).
 * The hardware multiplies at most what fits a buffer, so the PS cuts the problem into 16 x 16 tiles:
 *
 *     C(i,j) = A(i,0) x B(0,j) + A(i,1) x B(1,j) + A(i,2) x B(2,j) + A(i,3) x B(3,j)        (i, j = 0..3)
 *
 * The processor holds only 32 instructions per program, and the descriptor fields (DDR address, BRAM place,
 * stride, shape, result pool) survive from one program to the next. So the fields that never change are set
 * once by 3 setup programs (A tile descriptors, B tile descriptors, result descriptors), and each of the 16 tile
 * programs only moves the DDR addresses (SET_DDR_LO: the high half of every address is the same) and runs the
 * compute: 9 SET_DDR_LO + 4 VLOAD_PAIR + 7 compute + VSTORE + WAIT = 22 instructions. Per tile program, with the
 * pool layout below:
 *   - 4 x VLOAD_PAIR      A(i,k) -> pool A word 16*k, B(k,j) -> pool B word 16*k      (SET_STRIDE 4: one DMA
 *                         transaction per tile row, the tile is cut out of the big matrix while it is loaded)
 *   - P0 = A(i,0) x B(0,j)  MMUL, result written into pool A word 64    (SET_LBASE pool field = 1)
 *   - P1 = A(i,1) x B(1,j)  MMUL, result into pool B word 64
 *   - S1 = P0 + P1          MADD (srcA from pool A, srcB from pool B), result into pool A word 80
 *   - P2 = A(i,2) x B(2,j)  MMUL, result into pool B word 80
 *   - S2 = S1 + P2          MADD, result into pool A word 96
 *   - P3 = A(i,3) x B(3,j)  MMUL, result into pool B word 96
 *   - F  = S2 + P3          MADD, result into the output buffer
 *   - VSTORE F              strided: one DMA transaction per tile row into the big C matrix
 * Every region has its own place, so no load, compute result or store overlaps another one.
 *
 * Every MMUL narrows its partial result to 16 bits (Q1.15, rounded) before the MADD adds it (16-bit wrap), so
 * the hardware gives the sum of 4 rounded partial results. g_etile is that reference and has to match exactly.
 * g_eexact rounds only once at the end (full-width accumulation); it is printed for comparison, the
 * difference is the rounding of the 4 partial results (a few LSB). */
#define G_N             64              /* matrix size in elements */
#define G_T             16              /* tile size */
#define G_NT            (G_N / G_T)     /* tiles per side = K chunks per C tile */
#define G_PW            (G_N / LANES)   /* DDR row pitch in 256-bit words */
#define G_TW            (G_T * G_T / LANES) /* words of one tile in a buffer (one word per tile row) */
#define G_A_ADDR        0x18000000u
#define G_B_ADDR        0x18100000u
#define G_C_ADDR        0x19000000u
#define G_BYTES         (G_N * G_N * 2)

static u16 g_etile[G_N * G_N];          /* reference: sum of the 4 rounded K-chunk results */
static u16 g_eexact[G_N * G_N];         /* reference: one rounding at the end */

static u16 g_value(void)                /* random element in -0.244 .. +0.244, so the sums of 64 products do not wrap */
{
    return (u16)(s16)((int)(rnd16() % 16001u) - 8000);
}

/* byte address of tile (ti, tj) of a 64 x 64 matrix of 16-bit elements */
static u32 g_tile_addr(u32 base, int ti, int tj)
{
    return base + 2u * (u32)(ti * G_T * G_N + tj * G_T);
}

static void g_reference(const volatile u16 *a, const volatile u16 *b)
{
    for (int i = 0; i < G_N; i++)
        for (int j = 0; j < G_N; j++) {
            long long all = 0;
            u16 tiled = 0;

            for (int kc = 0; kc < G_NT; kc++) {
                long long part = 0;
                for (int kk = 0; kk < G_T; kk++) {
                    int k = kc * G_T + kk;
                    part += (long long)(s16)a[i * G_N + k] * (long long)(s16)b[k * G_N + j];
                }
                tiled = (u16)(tiled + narrow_q15(part));
                all += part;
            }
            g_etile[i * G_N + j]  = tiled;
            g_eexact[i * G_N + j] = narrow_q15(all);
        }
}

/* descriptors: d0..d3 = A(ti,k), d4..d7 = B(k,tj), d8..d11 = P0..P3, d12 = S1, d13 = S2, d14 = F
 * (15 of the 16 descriptors) */
#define G_DF            14

/* run the program in gprog once and report it as a case (so the viewer lists the setup programs too) */
static int g_run(const char *name)
{
    if (run_case(name)) return -1;
    verdict(name, 0, 0);
    return 0;
}

/* the fixed fields of all descriptors: three programs of 20, 20 and 28 instructions */
static int g_setup(void)
{
    glen = 0;
    for (int k = 0; k < G_NT; k++)
        p_mat_s(k, g_tile_addr(G_A_ADDR, 0, k), G_T, G_T, G_TW * k, G_PW);       /* A(.,k) -> pool A word 64*k */
    if (g_run("setup: descriptors d0..d3 (A tiles)")) return -1;

    glen = 0;
    for (int k = 0; k < G_NT; k++)
        p_mat_s(G_NT + k, g_tile_addr(G_B_ADDR, k, 0), G_T, G_T, G_TW * k, G_PW); /* B(k,.) -> pool B word 64*k */
    if (g_run("setup: descriptors d4..d7 (B tiles)")) return -1;

    glen = 0;
    p_dst(8,  G_C_ADDR, 4 * G_TW,     1);                        /* P0 -> pool A word 64 */
    p_dst(9,  G_C_ADDR, 4 * G_TW,     2);                        /* P1 -> pool B word 64 */
    p_dst(10, G_C_ADDR, 5 * G_TW,     2);                        /* P2 -> pool B word 80 */
    p_dst(11, G_C_ADDR, 6 * G_TW,     2);                        /* P3 -> pool B word 96 */
    p_dst(12, G_C_ADDR, 5 * G_TW,     1);                        /* S1 -> pool A word 80 */
    p_dst(13, G_C_ADDR, 6 * G_TW,     1);                        /* S2 -> pool A word 96 */
    p_dst_s(G_DF, g_tile_addr(G_C_ADDR, 0, 0), 0, 0, G_PW);      /* F  -> output word 0, stored with stride */
    return g_run("setup: result descriptors d8..d14");
}

/* the program for C tile (ti, tj): new DDR addresses, then the compute */
static void g_tile_program(int ti, int tj)
{
    glen = 0;
    for (int k = 0; k < G_NT; k++) {
        emit(DDR_LO(k,        g_tile_addr(G_A_ADDR, ti, k)));    /* d0..d3 = A(ti,k) */
        emit(DDR_LO(G_NT + k, g_tile_addr(G_B_ADDR, k, tj)));    /* d4..d7 = B(k,tj) */
    }
    emit(DDR_LO(G_DF, g_tile_addr(G_C_ADDR, ti, tj)));           /* d14 = where C(ti,tj) is stored */

    for (int k = 0; k < G_NT; k++)
        emit(LOAD_PAIR(k, G_NT + k));
    emit(COMP(MMUL, 8, 0, 4));                                   /* P0 = A(i,0) x B(0,j) */
    emit(COMP(MMUL, 9, 1, 5));                                   /* P1 = A(i,1) x B(1,j) */
    emit(COMP(MADD, 12, 8, 9));                                  /* S1 = P0 + P1 */
    emit(COMP(MMUL, 10, 2, 6));                                  /* P2 */
    emit(COMP(MADD, 13, 12, 10));                                /* S2 = S1 + P2 */
    emit(COMP(MMUL, 11, 3, 7));                                  /* P3 */
    emit(COMP(MADD, G_DF, 13, 11));                              /* F = S2 + P3 */
    emit(STORE(G_DF));
    emit(WAIT_IDLE(G_DF));
}

static void test_tiled(void)
{
    volatile u16 *a = (u16 *)G_A_ADDR;
    volatile u16 *b = (u16 *)G_B_ADDR;
    volatile u16 *c = (u16 *)G_C_ADDR;

    banner("TEST 15: 64 x 64 matrix multiply in 16 x 16 tiles  (K split into 4 chunks)");
    xil_printf(" C = A x B, %d x %d elements, %d x %d tiles: %d C tiles, 4 MMUL + 3 MADD + 1 strided store each (22 instructions)\r\n",
               G_N, G_N, G_T, G_T, G_NT * G_NT);
    xil_printf(" pool A: A tiles at words 0, 16, 32, 48; P0 at 64, S1 at 80, S2 at 96\r\n");
    xil_printf(" pool B: B tiles at words 0, 16, 32, 48; P1 at 64, P2 at 80, P3 at 96\r\n");
    xil_printf(" the partial results never leave the chip; every MMUL rounds to 16 bits, so the reference is the sum of 4 rounded K chunks\r\n");

    for (int i = 0; i < G_N * G_N; i++) {
        a[i] = g_value();
        b[i] = g_value();
        c[i] = 0xBEEF;                                           /* untouched marker */
    }
    Xil_DCacheFlushRange(G_A_ADDR, G_BYTES);
    Xil_DCacheFlushRange(G_B_ADDR, G_BYTES);
    Xil_DCacheFlushRange(G_C_ADDR, G_BYTES);
    g_reference(a, b);

    xil_printf("@TILING %d %d %d %d\r\n", G_N, G_N, G_N, G_T);

    if (g_setup()) { failures++; return; }                       /* descriptors, once */

    for (int ti = 0; ti < G_NT; ti++)
        for (int tj = 0; tj < G_NT; tj++) {
            char name[] = "tile (0,0)";
            name[6] = (char)('0' + ti);
            name[8] = (char)('0' + tj);

            g_tile_program(ti, tj);
            if (run_case(name)) continue;

            Xil_DCacheInvalidateRange(G_C_ADDR, G_BYTES);
            int bad = 0;
            for (int r = 0; r < G_T; r++)
                for (int cc = 0; cc < G_T; cc++) {
                    int i = (ti * G_T + r) * G_N + tj * G_T + cc;
                    bad += (c[i] != g_etile[i]);
                }
            verdict(name, bad, G_T * G_T);
        }

    Xil_DCacheInvalidateRange(G_C_ADDR, G_BYTES);
    print_matrix("in",    "Input A (64 x 64)", a, G_N, G_N, G_N);
    print_matrix("in",    "Input B (64 x 64)", b, G_N, G_N, G_N);
    print_matrix("hw",    "Output C = A x B (hardware, assembled from 16 tiles)", c, G_N, G_N, G_N);
    print_matrix("exp",   "Expected C (sum of 4 rounded K chunks)", g_etile, G_N, G_N, G_N);
    print_matrix("exact", "Reference C (full-width sum, one rounding at the end)", g_eexact, G_N, G_N, G_N);

    int worst = 0;
    for (int i = 0; i < G_N * G_N; i++) {
        int d = (int)(s16)(u16)(c[i] - g_eexact[i]);
        if (d < 0) d = -d;
        if (d > worst) worst = d;
    }
    xil_printf(" largest difference between the hardware and the one-rounding reference: %d LSB\r\n", worst);
    verdict("whole 64 x 64 result", diff16(c, g_etile, G_N * G_N), G_N * G_N);
}

int main(void)
{
    xil_printf("\r\n SIMD processor test: every compute instruction, corner cases and error codes\r\n");
    xil_printf(" (16-bit elements, 16 per 256-bit word; lines starting with '@' are read by sw/simd_viewer.py)\r\n");

    test_vector();
    test_matrix();
    test_tile();
    test_vsub();
    test_vmul();
    test_vmul_s();
    test_vdot();
    test_mmul();
    test_transpose();
    test_writeback();
    test_high_ids();
    test_errors();
    test_tiled();                       /* test 15 */
    test_jump_sync();
    test_jump_go_rules();
    test_jump_loop();                   /* last: the loop keeps waiting for a GO, only a reset stops it */

    rule('=');
    if (failures == 0)
        xil_printf(" ALL TESTS PASSED\r\n");
    else
        xil_printf(" FAILED: %d wrong values in total\r\n", failures);
    rule('=');

    while (1);
}
