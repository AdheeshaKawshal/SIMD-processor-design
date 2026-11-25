`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Module Name: DFU (compute address / dataflow unit)
//
// Compute-side counterpart of the AGU. The AGU moves data between DRAM and the BRAM
// buffers; the DFU decides which BRAM addresses the DPU reads and writes. It runs
// independently of the load/store engine: the decoder hands it one 3-operand request
//
//     VADD / VSUB  dst, srcA, srcB          dst = srcA (op) srcB
//     VMUL         dst, srcA, srcB          dst = srcA * srcB, element by element (flat walk like VADD)
//     VMUL.S       dst, srcA, srcB          dst = s * srcB, srcA is a 1 x 1 scalar (lane 0 of its word), srcB the matrix
//     VDOT         dst, srcA, srcB          dst = sum(srcA[i] * srcB[i])   one signed 16-bit scalar
//     MMUL         dst, srcA, srcB          dst = srcA x srcB  (A is M x K, B is K x N, dst is M x N)
//
// and moves on; the DFU runs the whole vector / matrix while later VLOAD / VSTORE keep going.
//
// Descriptors (vector / matrix registers) live in the AGU table. The DFU reads srcA /
// srcB / dst through three lookup ports (la_*, lb_*, ld_*) and, when the request is
// accepted, tells the AGU to mark dst as "computing" (go_*), and later as "ready" (done).
//
// Addressing: srcA / srcB are read from the region the program placed them at
// (SET_LBASE), dst is written at its own SET_LBASE in the output buffer.
//   vector op (VADD / VSUB): walks all `words` of the operand in one flat run.
//   matrix op (MADD / MSUB): walks the matrix row by row, `rows` rows of `cols_words` words,
//     with a row counter and a word-in-row counter. The LANES elements of a word are the
//     processing elements; in the last word of a row only the lanes that belong to a column are
//     valid (cols need not be a multiple of LANES) and the padding lanes are written as 0.
//
// Request checks (the decoder holds the request until ack or fail):
//   fail ERR_DESC    srcA / srcB not valid, never loaded, in the wrong pool
//                    (srcA must be pool A, srcB pool B), or dst equals a source
//   fail ERR_BOUNDS  srcA and srcB shapes (rows, cols) differ, or the result does
//                    not fit the output buffer at dst's SET_LBASE
//   stall            a descriptor's footprint is still being computed, a source load is
//                    still in flight, dst is loading / being stored, a store still
//                    drains the result region, or a previous compute is running
//
// Pipeline (BRAM read latency 1, DPU latency 1):
//   cycle t   : rd_a_addr / rd_b_addr present word i
//   cycle t+1 : BRAM data valid, dpu_in_valid
//   cycle t+2 : DPU result valid, wr_addr = word i's destination (core_out_we = DPU out_valid)
// `done` pulses in the cycle of the last write.
//
// Dot product (VDOT): the walk is the row-by-row walk, so the padding lanes at the end of a row
// are masked and add 0. Every word goes into the DPU's PE accumulators; the DPU reduces them to
// one scalar after the last word and writes it ONCE, to the first word of dst (lane 0, the other
// lanes 0). So for VDOT the write address is dst's base (not the walking address), `done` is the
// DPU's out_valid, and the result descriptor is 1 row x 1 col = 1 word. The two operands may be
// vectors (1 row) or matrices (the sum then runs over every element).
//
// Scalar operand (comp_sa, VMUL with bit 14): srcA (pool A) is the scalar and must be 1 x 1, srcB
// (pool B) is the vector / matrix, like "s * M". The A read address stays on the scalar's word for the
// whole run (it is read again every cycle) and dpu_bcast_a tells the DPU to give lane 0 of that word to
// every PE. srcB may have any shape; the result takes srcB's shape.
//
// Destination pool (ld_dpool, set in the dst descriptor by SET_LBASE [17:16]): 00 writes the result into the output buffer
// (as always); 01 / 10 write it into input buffer A / B at dst's SET_LBASE INSTEAD (wr_pool tells the buffers,
// the mux in memory_design gives the DPU that buffer's write port for the whole run). A source may therefore
// be a result that is still `computing` (the run starts when it is ready). Such a result is not in the output
// buffer, so it cannot be stored. Checks: the load channel of that buffer must be finished before the run
// starts (stall), the result region must not overlap the source region of that buffer (ERR_BOUNDS), and the
// AGU holds back loads into that buffer while the run lasts.
//
// Matrix multiply (MMUL), C = A x B, A is M x K (rows x cols), B is K x N, C is M x N:
//   PE p computes C[i][LANES*j + p] = sum over k of A[i][k] * B[k][LANES*j + p]. In step k the DPU
//   broadcasts the element A[i][k] to every PE (the A word is loaded into a shift register every
//   LANES steps and shifts one lane per step, see DPU.sv) and every PE multiplies it with its own
//   lane of the B word (k, j) = B[k][LANES*j .. LANES*j + LANES - 1] (B is row-major, so that word
//   already holds LANES consecutive columns). After K steps the PE accumulators hold one finished
//   C word, which the DPU writes at dst's base + i * (words per C row) + j (C is packed row-major).
//     for i in 0..M-1              output row
//       for j in 0..ceil(N/LANES)-1  output word of the row
//         for k in 0..K-1            one MAC per PE and cycle
//   Addresses use adders only (no multiplier):
//     A word  = a_row + k / LANES   (a_row steps by words-per-A-row per i, restarts for every j)
//     B word  = b_col + k * cwB      (b_col = lb_base + j, adds cwB words per k)
//   The padding columns of the last C word of a row are masked (they add 0 and are written as 0).
//   Checks: cols(A) must equal rows(B) (K), else ERR_BOUNDS. The result footprint M * cwB is
//   computed by the AGU's shift-and-add footprint unit before the run: the DFU asks for it
//   (sz_go), waits while dst is shape_busy, then checks that it fits at dst's SET_LBASE.
//////////////////////////////////////////////////////////////////////////////////
module DFU #(
    parameter DESC_ID_W      = 4,
    parameter MEM_ADDR_WIDTH = 10,
    parameter WORDS_W        = MEM_ADDR_WIDTH + 1,
    parameter LANES          = 4              // elements per BRAM word = DATA_WIDTH / LANE_W
)(
    input  logic                        clk,
    input  logic                        rst_n,
    input  logic                        flags_clr,       // new program: drop any aborted run

    // ---------------- compute request (from decoder) ----------------
    input  logic                        comp_req,        // held by the decoder until ack or fail
    input  logic [2:0]                  comp_op,         // DPU operation (0 add, 1 sub, 2 dot, 3 mul, 4 matmul)
    input  logic                        comp_mat,        // 0 = vector op: flat walk; 1 = matrix op: row by row (dot product too)
    input  logic                        comp_sa,         // srcA is a 1 x 1 scalar, broadcast to every lane
    input  logic [DESC_ID_W-1:0]        comp_dst,
    input  logic [DESC_ID_W-1:0]        comp_a,
    input  logic [DESC_ID_W-1:0]        comp_b,
    output logic                        comp_ack,        // request accepted this cycle
    output logic                        comp_fail,
    output logic [2:0]                  comp_fail_code,  // ERR_DESC / ERR_BOUNDS

    // ---------------- descriptor lookups (from AGU) ----------------
    input  logic                        la_valid,        // srcA
    input  logic                        la_ready,
    input  logic                        la_pending,
    input  logic                        la_sbusy,
    input  logic                        la_computing,    // srcA is the result of a compute that is still running
    input  logic [1:0]                  la_pool,
    input  logic [MEM_ADDR_WIDTH-1:0]   la_base,
    input  logic [10:0]                 la_rows,
    input  logic [10:0]                 la_cols,
    input  logic [WORDS_W-1:0]          la_words,
    input  logic                        lb_valid,        // srcB
    input  logic                        lb_ready,
    input  logic                        lb_pending,
    input  logic                        lb_sbusy,
    input  logic                        lb_computing,    // srcB is the result of a compute that is still running
    input  logic [1:0]                  lb_pool,
    input  logic [MEM_ADDR_WIDTH-1:0]   lb_base,
    input  logic [10:0]                 lb_rows,
    input  logic [10:0]                 lb_cols,
    input  logic [WORDS_W-1:0]          lb_words,
    input  logic                        ld_pending,      // dst: a load is in flight
    input  logic                        ld_busy,         // dst: a store is in flight
    input  logic                        ld_sbusy,        // dst: footprint still being computed
    input  logic [15:0]                 ld_lbase,        // dst: its SET_LBASE
    input  logic [1:0]                  ld_dpool,        // dst: where the result goes: 00 output buffer, 01 pool A, 10 pool B
    input  logic [WORDS_W-1:0]          ld_words,        // dst: its footprint (matmul, after sizing)
    input  logic                        ld_oob,          // dst: footprint larger than the buffer (matmul, after sizing)
    input  logic                        comp_hold,       // a store still drains the dst region
    input  logic                        su_busy,         // the AGU's footprint unit is running
    input  logic                        cha_busy,        // a load into pool A is in flight (the DMA owns its write port)
    input  logic                        chb_busy,        // a load into pool B is in flight

    // ---------------- to AGU ----------------
    output logic                        sz_go,           // matmul: compute dst's footprint (sz_rows x sz_cols)
    output logic [DESC_ID_W-1:0]        sz_dst,
    output logic [10:0]                 sz_rows,
    output logic [10:0]                 sz_cols,
    output logic [WORDS_W-1:0]          hold_words,      // result words, for the "a store still drains dst" check
    output logic [1:0]                  wr_pool,         // while a compute runs: input buffer (01 = A, 10 = B) the DPU writes, else 00
    output logic                        go,              // accepted: dst becomes "computing"
    output logic [DESC_ID_W-1:0]        go_dst,
    output logic [10:0]                 go_rows,         // result shape
    output logic [10:0]                 go_cols,
    output logic [WORDS_W-1:0]          go_words,
    output logic                        done,            // last word written: dst becomes "ready"
    output logic [DESC_ID_W-1:0]        done_dst,
    output logic                        busy,            // a compute is running
    output logic [MEM_ADDR_WIDTH-1:0]   a_base,          // regions being read / written (hazard checks)
    output logic [WORDS_W-1:0]          a_words,
    output logic [MEM_ADDR_WIDTH-1:0]   b_base,
    output logic [WORDS_W-1:0]          b_words,
    output logic [MEM_ADDR_WIDTH-1:0]   d_base,
    output logic [WORDS_W-1:0]          d_words,

    // ---------------- BRAM addresses ----------------
    output logic [MEM_ADDR_WIDTH-1:0]   rd_a_addr,       // input_buffer A
    output logic [MEM_ADDR_WIDTH-1:0]   rd_b_addr,       // input_buffer B
    output logic [MEM_ADDR_WIDTH-1:0]   wr_addr,         // output_buffer, aligned with the DPU result

    // ---------------- DPU control ----------------
    output logic                        dpu_in_valid,    // BRAM data on the DPU inputs is valid
    output logic [2:0]                  dpu_op,
    output logic                        dpu_first,       // dot product / matmul: first word of an accumulation
    output logic                        dpu_last,        // dot product / matmul: last word of an accumulation
    output logic                        dpu_a_load,      // matmul: the A word on the DPU input starts a new A word
    output logic                        dpu_bcast_a,     // scalar srcA: lane 0 of the A word goes to every PE
    output logic [LANES-1:0]            dpu_mask,        // valid lanes of the word at the DPU inputs
    input  logic                        dpu_out_valid    // the DPU presents a result (dot product scalar / matmul word)
);

    // pool encoding / error codes (keep in sync with AGU.sv and decoder.sv)
    localparam [1:0] POOL_A      = 2'b00;
    localparam [1:0] POOL_B      = 2'b01;
    localparam [2:0] OP_DOT      = 3'd2;     // keep in sync with DPU.sv (OP_MAC)
    localparam [2:0] OP_MATMUL   = 3'd4;     // keep in sync with DPU.sv
    localparam [2:0] ERR_DESC    = 3'd2;
    localparam [2:0] ERR_BOUNDS  = 3'd4;

    localparam [1:0] DST_A       = 2'b01;    // result also written into input buffer A
    localparam [1:0] DST_B       = 2'b10;    // result also written into input buffer B

    localparam [17:0] DEPTH = 18'd1 << MEM_ADDR_WIDTH;

    // two word ranges [lo1, lo1+n1) and [lo2, lo2+n2) share at least one word
    function automatic logic overlap(input logic [17:0] lo1, input logic [17:0] n1,
                                     input logic [17:0] lo2, input logic [17:0] n2);
        overlap = (lo1 < lo2 + n2) && (lo2 < lo1 + n1);
    endfunction

    localparam LANES_LOG2 = $clog2(LANES);
    localparam LN_W       = (LANES_LOG2 > 0) ? LANES_LOG2 : 1;   // width of the lane counter

    // words per row of a matrix with `cols` elements
    function automatic [WORDS_W-1:0] cw_of(input [10:0] cols);
        logic [11:0] t;
        begin
            t     = {1'b0, cols} + (LANES - 1);
            cw_of = t >> LANES_LOG2;
        end
    endfunction

    // valid lanes of the last word of a row of `cols` elements: the cols mod LANES low lanes, all lanes if it is 0
    function automatic [LANES-1:0] mask_of(input [10:0] cols);
        logic [LANES:0] t;
        int             nv;
        begin
            nv      = cols & (LANES - 1);
            if (nv == 0) nv = LANES;
            t       = ({{LANES{1'b0}}, 1'b1} << nv) - 1'b1;
            mask_of = t[LANES-1:0];
        end
    endfunction

    // ------------------------------------------------------------------
    // Request check
    // ------------------------------------------------------------------
    // a footprint that is still being computed: wait, the values are not final
    wire shape_wait = la_sbusy || lb_sbusy || ld_sbusy;

    // a source is usable when it is loaded, on its way, or the result of a compute that is still running
    // (a result written back into pool A / B); the run then starts once it is `ready`
    wire a_loaded = la_ready || la_pending || la_computing;
    wire b_loaded = lb_ready || lb_pending || lb_computing;

    wire err_desc   = !la_valid || !lb_valid
                   || (la_pool != POOL_A) || (lb_pool != POOL_B)
                   || !a_loaded || !b_loaded
                   || (comp_dst == comp_a) || (comp_dst == comp_b);

    wire is_dot = (comp_op == OP_DOT);
    wire is_mm  = (comp_op == OP_MATMUL);

    // ---- control FSM ----
    //   S_IDLE   no run; a request is accepted here (vector / dot ops go straight to S_RUN)
    //   S_SIZE   matmul: the AGU computes dst's footprint (M x ceil(N / LANES) words), dst is shape_busy
    //   S_READY  matmul: footprint known; the request is checked and accepted here
    //   S_RUN    one address step per cycle
    //   S_DRAIN  the last step is issued; the pipeline empties until `done`
    localparam [2:0] S_IDLE  = 3'd0,
                     S_SIZE  = 3'd1,
                     S_READY = 3'd2,
                     S_RUN   = 3'd3,
                     S_DRAIN = 3'd4;
    logic [2:0] state;

    wire sized_q = (state == S_READY);           // matmul: dst's footprint is known (ld_words / ld_oob)
    wire issuing = (state == S_RUN);             // read addresses are being generated
    assign busy  = (state == S_RUN) || (state == S_DRAIN);

    // the result has the shape of the operands (a dot product: one element, 1 word; a matmul: M x N)
    // and must fit the output buffer at dst's base
    // words of the vector / matrix operand: srcA, or srcB when srcA is the scalar
    wire [WORDS_W-1:0] mat_words = comp_sa ? lb_words : la_words;
    wire [WORDS_W-1:0] res_words = is_mm  ? ld_words :
                                   is_dot ? {{(WORDS_W-1){1'b0}}, 1'b1} : mat_words;
    wire [17:0] dst_end    = {2'b00, ld_lbase} + {{(18-WORDS_W){1'b0}}, res_words};

    // shapes: matmul needs K = cols(A) = rows(B); a scalar srcA must be 1 x 1; otherwise both shapes are equal
    wire        shape_bad  = is_mm   ? (la_cols != lb_rows) :
                             comp_sa ? ((la_rows != 11'd1) || (la_cols != 11'd1))
                                     : ((la_rows != lb_rows) || (la_cols != lb_cols) || (la_words != lb_words));
    wire        pre_bounds = shape_bad || (mat_words == '0) || (is_mm && (lb_words == '0));
    wire        size_bad   = ld_oob || (ld_words == '0) || (dst_end > DEPTH);   // matmul, once sized

    // the result is also written into input buffer A / B: its region must not overlap the source region of
    // that same buffer (a read and a write of the same BRAM would collide); the other buffer does not matter
    wire        ov_bad     = ((ld_dpool == DST_A) && overlap({2'b00, ld_lbase}, {{(18-WORDS_W){1'b0}}, res_words},
                                                               {{(18-MEM_ADDR_WIDTH){1'b0}}, la_base}, {{(18-WORDS_W){1'b0}}, la_words}))
                          || ((ld_dpool == DST_B) && overlap({2'b00, ld_lbase}, {{(18-WORDS_W){1'b0}}, res_words},
                                                               {{(18-MEM_ADDR_WIDTH){1'b0}}, lb_base}, {{(18-WORDS_W){1'b0}}, lb_words}));
    wire        err_bounds = pre_bounds || (is_mm ? (sized_q && (size_bad || ov_bad)) : ((dst_end > DEPTH) || ov_bad));

    assign comp_fail      = comp_req && !shape_wait && (err_desc || err_bounds);
    assign comp_fail_code = err_desc ? ERR_DESC : ERR_BOUNDS;

    // a request is accepted in S_IDLE (matmul: in S_READY, after the sizing), never while a run is active
    // the DPU takes over the write port of input buffer A / B for the whole run: the load channel of that
    // buffer must be finished first (the AGU holds back new loads into it while the run lasts)
    wire dpool_busy  = ((ld_dpool == DST_A) && cha_busy) || ((ld_dpool == DST_B) && chb_busy);
    wire ready_to_go = la_ready && lb_ready && !ld_pending && !ld_busy && !comp_hold && !dpool_busy
                       && (is_mm ? (state == S_READY) : (state == S_IDLE));
    assign comp_ack = comp_req && !shape_wait && !err_desc && !err_bounds && ready_to_go;

    // matmul sizing request: once the request is valid and dst is idle, one pulse to the AGU
    wire size_go = comp_req && is_mm && (state == S_IDLE) && !shape_wait && !err_desc && !pre_bounds
                   && !ld_pending && !ld_busy && !su_busy;
    assign sz_go     = size_go;
    assign sz_dst    = comp_dst;
    assign sz_rows   = la_rows;
    assign sz_cols   = lb_cols;
    assign hold_words = res_words;

    assign go       = comp_ack;
    assign go_dst   = comp_dst;
    assign go_rows  = is_dot ? 11'd1 : (comp_sa ? lb_rows : la_rows);
    assign go_cols  = is_dot ? 11'd1 : ((is_mm || comp_sa) ? lb_cols : la_cols);
    assign go_words = res_words;

    // ------------------------------------------------------------------
    // Address walk + pipeline
    // ------------------------------------------------------------------
    logic [10:0]               row_rem;                 // rows still to issue, current one included
    logic [WORDS_W-1:0]        col_rem;                 // words still to issue in the current row
    logic [WORDS_W-1:0]        cw_q;                    // words per row of this run
    logic [LANES-1:0]          last_mask_q;             // valid lanes of the last word of a row
    logic [MEM_ADDR_WIDTH-1:0] a_addr_q, b_addr_q, d_addr_q;
    logic [2:0]                op_q;
    logic                      dot_q;                   // this run is a dot product
    logic                      sa_q;                    // this run has a scalar srcA
    logic                      mm_q;                    // this run is a matrix multiply
    logic [1:0]                dpool_q;                 // this run also writes input buffer A (01) / B (10)
    logic                      first_pend;              // the next step starts an accumulation
    logic [DESC_ID_W-1:0]      dst_q;

    // matmul loop state (i = output row, j = output word of a row, k = accumulation step)
    logic [10:0]               mm_i_rem;                // output rows still to do, current one included
    logic [WORDS_W-1:0]        mm_j_rem;                // output words still to do in the current row
    logic [10:0]               mm_k_rem;                // steps still to do in the current output word
    logic [10:0]               mm_k_len;                // K
    logic [LN_W-1:0]           mm_ln;                   // lane of the A word used by the current step
    logic [WORDS_W-1:0]        mm_cwa, mm_cwb;          // words per row of A / of B (and C)
    logic [LANES-1:0]          mm_cmask;                // valid lanes of the last C word of a row
    logic [MEM_ADDR_WIDTH-1:0] mm_a_row;                // first A word of the current output row
    logic [MEM_ADDR_WIDTH-1:0] mm_b_col;                // first B word of the current output column group
    logic [MEM_ADDR_WIDTH-1:0] mm_wr_q;                 // C word written when the DPU presents its next result
    logic                      mm_fin2, mm_fin3;        // the last C word, delayed to the cycle it is written

    logic                      s1_valid, s1_last, s1_first;   // data valid at the DPU inputs
    logic                      s1_aload, s1_final;
    logic [LANES-1:0]          s1_mask;
    logic [MEM_ADDR_WIDTH-1:0] s1_addr;
    logic                      s2_valid, s2_last;       // result valid at the DPU output
    logic [MEM_ADDR_WIDTH-1:0] s2_addr;

    assign rd_a_addr    = a_addr_q;
    assign rd_b_addr    = b_addr_q;
    // dot product: the single scalar is written at dst's base when the DPU has reduced the PEs;
    // matmul: one C word per finished output, in row-major order
    assign wr_addr      = mm_q  ? mm_wr_q :
                          dot_q ? d_base  : s2_addr;
    assign dpu_in_valid = s1_valid;
    assign dpu_first    = s1_first;
    assign dpu_last     = s1_last;
    assign dpu_a_load   = s1_aload;
    assign dpu_bcast_a  = sa_q;
    // the DPU owns that input buffer's write port from the start of the run until its last write (`done`)
    assign wr_pool      = busy ? dpool_q : 2'b00;
    assign dpu_mask     = s1_mask;
    assign dpu_op       = op_q;
    assign done         = mm_q  ? (dpu_out_valid && mm_fin3) :
                          dot_q ? dpu_out_valid : (s2_valid && s2_last);
    assign done_dst     = dst_q;

    // words per row of A (and of the operands of the other ops), of B, and the valid lanes of their last words
    wire [WORDS_W-1:0] cw_now     = cw_of(la_cols);
    wire [WORDS_W-1:0] cwb_now    = cw_of(lb_cols);
    wire [LANES-1:0]   mask_now   = mask_of(la_cols);
    wire [LANES-1:0]   maskb_now  = mask_of(lb_cols);

    wire last_in_row = (col_rem == 1);
    wire last_row    = (row_rem == 11'd1);

    wire mm_last_k   = (mm_k_rem == 11'd1);
    wire mm_last_j   = (mm_j_rem == 1);
    wire mm_last_i   = (mm_i_rem == 11'd1);
    wire mm_ln_end   = (mm_ln == LANES - 1);

    always_ff @(posedge clk) begin
        if (!rst_n || flags_clr) begin
            state    <= S_IDLE;
            row_rem  <= '0;
            col_rem  <= '0;
            cw_q     <= '0;
            last_mask_q <= {LANES{1'b1}};
            s1_mask  <= {LANES{1'b1}};
            a_addr_q <= '0;
            b_addr_q <= '0;
            d_addr_q <= '0;
            a_base   <= '0;
            a_words  <= '0;
            b_base   <= '0;
            b_words  <= '0;
            d_base   <= '0;
            d_words  <= '0;
            op_q     <= '0;
            dot_q    <= 1'b0;
            sa_q     <= 1'b0;
            mm_q     <= 1'b0;
            dpool_q  <= 2'b00;
            first_pend <= 1'b0;
            dst_q    <= '0;
            mm_i_rem <= '0;
            mm_j_rem <= '0;
            mm_k_rem <= '0;
            mm_k_len <= '0;
            mm_ln    <= '0;
            mm_cwa   <= '0;
            mm_cwb   <= '0;
            mm_cmask <= {LANES{1'b1}};
            mm_a_row <= '0;
            mm_b_col <= '0;
            mm_wr_q  <= '0;
            mm_fin2  <= 1'b0;
            mm_fin3  <= 1'b0;
            s1_valid <= 1'b0;
            s1_last  <= 1'b0;
            s1_first <= 1'b0;
            s1_aload <= 1'b0;
            s1_final <= 1'b0;
            s1_addr  <= '0;
            s2_valid <= 1'b0;
            s2_last  <= 1'b0;
            s2_addr  <= '0;
        end else begin
            // ---- control FSM (S_IDLE / S_READY -> S_RUN is the `go` branch below, S_RUN -> S_DRAIN at the last step) ----
            case (state)
                S_IDLE:  if (size_go) state <= S_SIZE;                 // matmul: ask the AGU for dst's footprint
                S_SIZE:  if (!ld_sbusy) state <= S_READY;              // the footprint unit finished
                S_READY: if (comp_fail) state <= S_IDLE;               // sized, but the request is bad
                S_DRAIN: if (done) state <= S_IDLE;                    // the last word is written
                default: ;
            endcase

            // issue stage -> DPU input stage -> DPU output stage
            s1_valid <= issuing;
            s1_first <= issuing && first_pend;
            s1_aload <= issuing && mm_q && (mm_ln == '0);
            if (mm_q) begin
                s1_last  <= issuing && mm_last_k;
                s1_final <= issuing && mm_last_k && mm_last_j && mm_last_i;
                s1_mask  <= (issuing && mm_last_j) ? mm_cmask : {LANES{1'b1}};
            end else begin
                s1_last  <= issuing && last_in_row && last_row;
                s1_final <= 1'b0;
                s1_mask  <= (issuing && last_in_row) ? last_mask_q : {LANES{1'b1}};
            end
            if (issuing) first_pend <= 1'b0;
            s1_addr  <= d_addr_q;
            s2_valid <= s1_valid;
            s2_last  <= s1_last;
            s2_addr  <= s1_addr;
            mm_fin2  <= s1_final;
            mm_fin3  <= mm_fin2;
            if (mm_q && dpu_out_valid) mm_wr_q <= mm_wr_q + 1'b1;

            if (go) begin
                state    <= S_RUN;
                // matrix op: rows of cols_words words; vector op: one flat run, all lanes valid
                row_rem  <= comp_mat ? la_rows : 11'd1;
                col_rem  <= comp_mat ? cw_now  : mat_words;
                cw_q     <= comp_mat ? cw_now  : mat_words;
                last_mask_q <= comp_mat ? mask_now : {LANES{1'b1}};
                a_addr_q <= la_base;
                b_addr_q <= lb_base;
                d_addr_q <= ld_lbase[MEM_ADDR_WIDTH-1:0];
                a_base   <= la_base;
                a_words  <= la_words;
                b_base   <= lb_base;
                b_words  <= lb_words;
                d_base   <= ld_lbase[MEM_ADDR_WIDTH-1:0];
                d_words  <= res_words;
                op_q     <= comp_op;
                dot_q    <= is_dot;
                sa_q     <= comp_sa;
                mm_q     <= is_mm;
                dpool_q  <= ld_dpool;
                first_pend <= 1'b1;
                dst_q    <= comp_dst;
                // matmul loops: M output rows, ceil(N / LANES) output words per row, K steps per word
                mm_i_rem <= la_rows;
                mm_j_rem <= cwb_now;
                mm_k_rem <= la_cols;
                mm_k_len <= la_cols;
                mm_ln    <= '0;
                mm_cwa   <= cw_now;
                mm_cwb   <= cwb_now;
                mm_cmask <= maskb_now;
                mm_a_row <= la_base;
                mm_b_col <= lb_base;
                mm_wr_q  <= ld_lbase[MEM_ADDR_WIDTH-1:0];
            end else if (issuing) begin
                if (mm_q) begin
                    if (!mm_last_k) begin
                        // next accumulation step: next B row, next lane of the A word
                        mm_k_rem <= mm_k_rem - 11'd1;
                        if (mm_ln_end) begin
                            mm_ln    <= '0;
                            a_addr_q <= a_addr_q + 1'b1;     // the next A word
                        end else begin
                            mm_ln    <= mm_ln + 1'b1;
                        end
                        b_addr_q <= b_addr_q + mm_cwb[MEM_ADDR_WIDTH-1:0];
                    end else begin
                        // an output word is complete: start the next one
                        mm_k_rem   <= mm_k_len;
                        mm_ln      <= '0;
                        first_pend <= 1'b1;
                        if (!mm_last_j) begin
                            mm_j_rem <= mm_j_rem - 1'b1;     // next column group, same A row again
                            mm_b_col <= mm_b_col + 1'b1;
                            b_addr_q <= mm_b_col + 1'b1;
                            a_addr_q <= mm_a_row;
                        end else begin
                            mm_j_rem <= mm_cwb;              // next output row, first column group
                            mm_b_col <= b_base;
                            b_addr_q <= b_base;
                            if (!mm_last_i) begin
                                mm_i_rem <= mm_i_rem - 11'd1;
                                mm_a_row <= mm_a_row + mm_cwa[MEM_ADDR_WIDTH-1:0];
                                a_addr_q <= mm_a_row + mm_cwa[MEM_ADDR_WIDTH-1:0];
                            end else begin
                                state    <= S_DRAIN;
                            end
                        end
                    end
                end else begin
                    if (!sa_q) a_addr_q <= a_addr_q + 1'b1;     // a scalar srcA stays on its one word
                    b_addr_q <= b_addr_q + 1'b1;
                    d_addr_q <= d_addr_q + 1'b1;
                    if (last_in_row) begin
                        if (last_row) state <= S_DRAIN;
                        else begin
                            row_rem <= row_rem - 11'd1;
                            col_rem <= cw_q;
                        end
                    end else begin
                        col_rem <= col_rem - 1'b1;
                    end
                end
            end
        end
    end

endmodule
