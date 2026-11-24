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
//     VMUL.S       dst, srcA, srcB          dst = srcA * s, srcB is a 1 x 1 scalar (lane 0 of its word)
//     VDOT         dst, srcA, srcB          dst = sum(srcA[i] * srcB[i])   one signed 16-bit scalar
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
//     with a row counter and a word-in-row counter. The 4 lanes of a word are the 4 processing
//     elements; in the last word of a row only the lanes that belong to a column are valid
//     (cols need not be a multiple of 4) and the padding lanes are written as 0, so the result
//     matrix has clean zero padding.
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
// Scalar operand (comp_sb, VMUL with bit 14): srcB must be 1 x 1. The B read address stays on the
// scalar's word for the whole run (it is read again every cycle) and dpu_bcast_b tells the DPU to
// give lane 0 of that word to every PE. srcA may have any shape; the result takes srcA's shape.
//////////////////////////////////////////////////////////////////////////////////
module DFU #(
    parameter DESC_ID_W      = 4,
    parameter MEM_ADDR_WIDTH = 10,
    parameter WORDS_W        = MEM_ADDR_WIDTH + 1
)(
    input  logic                        clk,
    input  logic                        rst_n,
    input  logic                        flags_clr,       // new program: drop any aborted run

    // ---------------- compute request (from decoder) ----------------
    input  logic                        comp_req,        // held by the decoder until ack or fail
    input  logic [1:0]                  comp_op,         // DPU operation (0 = add, 1 = sub, 2 = dot product)
    input  logic                        comp_mat,        // 0 = vector op: flat walk; 1 = matrix op: row by row (dot product too)
    input  logic                        comp_sb,         // srcB is a 1 x 1 scalar, broadcast to every lane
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
    input  logic [1:0]                  la_pool,
    input  logic [MEM_ADDR_WIDTH-1:0]   la_base,
    input  logic [10:0]                 la_rows,
    input  logic [10:0]                 la_cols,
    input  logic [WORDS_W-1:0]          la_words,
    input  logic                        lb_valid,        // srcB
    input  logic                        lb_ready,
    input  logic                        lb_pending,
    input  logic                        lb_sbusy,
    input  logic [1:0]                  lb_pool,
    input  logic [MEM_ADDR_WIDTH-1:0]   lb_base,
    input  logic [10:0]                 lb_rows,
    input  logic [10:0]                 lb_cols,
    input  logic [WORDS_W-1:0]          lb_words,
    input  logic                        ld_pending,      // dst: a load is in flight
    input  logic                        ld_busy,         // dst: a store is in flight
    input  logic                        ld_sbusy,        // dst: footprint still being computed
    input  logic [15:0]                 ld_lbase,        // dst: its SET_LBASE
    input  logic                        comp_hold,       // a store still drains the dst region

    // ---------------- to AGU ----------------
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
    output logic [1:0]                  dpu_op,
    output logic                        dpu_first,       // dot product: first word of the run
    output logic                        dpu_last,        // dot product: last word of the run
    output logic                        dpu_bcast_b,     // scalar srcB: lane 0 of the B word goes to every PE
    output logic [3:0]                  dpu_mask,        // valid lanes of the word at the DPU inputs
    input  logic                        dpu_out_valid    // the DPU presents a result (the scalar of a dot product)
);

    // pool encoding / error codes (keep in sync with AGU.sv and decoder.sv)
    localparam [1:0] POOL_A      = 2'b00;
    localparam [1:0] POOL_B      = 2'b01;
    localparam [1:0] OP_DOT      = 2'd2;     // keep in sync with DPU.sv (OP_MAC)
    localparam [2:0] ERR_DESC    = 3'd2;
    localparam [2:0] ERR_BOUNDS  = 3'd4;

    localparam [17:0] DEPTH = 18'd1 << MEM_ADDR_WIDTH;

    // ------------------------------------------------------------------
    // Request check
    // ------------------------------------------------------------------
    // a footprint that is still being computed: wait, the values are not final
    wire shape_wait = la_sbusy || lb_sbusy || ld_sbusy;

    wire a_loaded = la_ready || la_pending;      // loaded, or on its way
    wire b_loaded = lb_ready || lb_pending;

    wire err_desc   = !la_valid || !lb_valid
                   || (la_pool != POOL_A) || (lb_pool != POOL_B)
                   || !a_loaded || !b_loaded
                   || (comp_dst == comp_a) || (comp_dst == comp_b);

    // the result has the shape of the operands (a dot product: one element, 1 word) and must fit
    // the output buffer at dst's base
    wire        is_dot     = (comp_op == OP_DOT);
    wire [WORDS_W-1:0] res_words = is_dot ? {{(WORDS_W-1){1'b0}}, 1'b1} : la_words;
    wire [17:0] dst_end    = {2'b00, ld_lbase} + {{(18-WORDS_W){1'b0}}, res_words};
    // scalar srcB: it must be 1 x 1 and srcA keeps any shape; otherwise both shapes must be equal
    wire        shape_bad  = comp_sb ? ((lb_rows != 11'd1) || (lb_cols != 11'd1))
                                     : ((la_rows != lb_rows) || (la_cols != lb_cols) || (la_words != lb_words));
    wire        err_bounds = shape_bad || (la_words == '0) || (dst_end > DEPTH);

    assign comp_fail      = comp_req && !shape_wait && (err_desc || err_bounds);
    assign comp_fail_code = err_desc ? ERR_DESC : ERR_BOUNDS;

    wire ready_to_go = !busy && la_ready && lb_ready && !ld_pending && !ld_busy && !comp_hold;
    assign comp_ack = comp_req && !shape_wait && !err_desc && !err_bounds && ready_to_go;

    assign go       = comp_ack;
    assign go_dst   = comp_dst;
    assign go_rows  = is_dot ? 11'd1 : la_rows;
    assign go_cols  = is_dot ? 11'd1 : la_cols;
    assign go_words = res_words;

    // ------------------------------------------------------------------
    // Address walk + pipeline
    // ------------------------------------------------------------------
    logic                      issuing;                 // read addresses are being generated
    logic [10:0]               row_rem;                 // rows still to issue, current one included
    logic [WORDS_W-1:0]        col_rem;                 // words still to issue in the current row
    logic [WORDS_W-1:0]        cw_q;                    // words per row of this run
    logic [3:0]                last_mask_q;             // valid lanes of the last word of a row
    logic [MEM_ADDR_WIDTH-1:0] a_addr_q, b_addr_q, d_addr_q;
    logic [1:0]                op_q;
    logic                      dot_q;                   // this run is a dot product
    logic                      sb_q;                    // this run has a scalar srcB
    logic                      first_pend;              // the first word of the run is not issued yet
    logic [DESC_ID_W-1:0]      dst_q;

    logic                      s1_valid, s1_last, s1_first;   // data valid at the DPU inputs
    logic [3:0]                s1_mask;
    logic [MEM_ADDR_WIDTH-1:0] s1_addr;
    logic                      s2_valid, s2_last;       // result valid at the DPU output
    logic [MEM_ADDR_WIDTH-1:0] s2_addr;

    assign rd_a_addr    = a_addr_q;
    assign rd_b_addr    = b_addr_q;
    // dot product: the single scalar is written at dst's base when the DPU has reduced the PEs
    assign wr_addr      = dot_q ? d_base : s2_addr;
    assign dpu_in_valid = s1_valid;
    assign dpu_first    = s1_first;
    assign dpu_last     = s1_last;
    assign dpu_bcast_b  = sb_q;
    assign dpu_mask     = s1_mask;
    assign dpu_op       = op_q;
    assign done         = dot_q ? dpu_out_valid : (s2_valid && s2_last);
    assign done_dst     = dst_q;

    // words per row, and the valid lanes of the last word of a row (cols = 4*(cw-1) + 1..4)
    wire [WORDS_W-1:0] cw_now = {{(WORDS_W-10){1'b0}}, ({1'b0, la_cols} + 12'd3) >> 2};
    wire [1:0]         m_cols = la_cols[1:0] - 2'd1;                       // (cols - 1) mod 4
    wire [3:0]         mask_now = (m_cols == 2'd0) ? 4'b0001 :
                                  (m_cols == 2'd1) ? 4'b0011 :
                                  (m_cols == 2'd2) ? 4'b0111 : 4'b1111;

    wire last_in_row = (col_rem == 1);
    wire last_row    = (row_rem == 11'd1);

    always_ff @(posedge clk) begin
        if (!rst_n || flags_clr) begin
            busy     <= 1'b0;
            issuing  <= 1'b0;
            row_rem  <= '0;
            col_rem  <= '0;
            cw_q     <= '0;
            last_mask_q <= 4'hF;
            s1_mask  <= 4'hF;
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
            sb_q     <= 1'b0;
            first_pend <= 1'b0;
            dst_q    <= '0;
            s1_valid <= 1'b0;
            s1_last  <= 1'b0;
            s1_first <= 1'b0;
            s1_addr  <= '0;
            s2_valid <= 1'b0;
            s2_last  <= 1'b0;
            s2_addr  <= '0;
        end else begin
            // issue stage -> DPU input stage -> DPU output stage
            s1_valid <= issuing;
            s1_last  <= issuing && last_in_row && last_row;
            s1_first <= issuing && first_pend;
            s1_mask  <= (issuing && last_in_row) ? last_mask_q : 4'hF;
            if (issuing) first_pend <= 1'b0;
            s1_addr  <= d_addr_q;
            s2_valid <= s1_valid;
            s2_last  <= s1_last;
            s2_addr  <= s1_addr;

            if (go) begin
                busy     <= 1'b1;
                issuing  <= 1'b1;
                // matrix op: rows of cols_words words; vector op: one flat run, all lanes valid
                row_rem  <= comp_mat ? la_rows : 11'd1;
                col_rem  <= comp_mat ? cw_now  : la_words;
                cw_q     <= comp_mat ? cw_now  : la_words;
                last_mask_q <= comp_mat ? mask_now : 4'hF;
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
                sb_q     <= comp_sb;
                first_pend <= 1'b1;
                dst_q    <= comp_dst;
            end else if (issuing) begin
                a_addr_q <= a_addr_q + 1'b1;
                if (!sb_q) b_addr_q <= b_addr_q + 1'b1;     // a scalar srcB stays on its one word
                d_addr_q <= d_addr_q + 1'b1;
                if (last_in_row) begin
                    if (last_row) issuing <= 1'b0;
                    else begin
                        row_rem <= row_rem - 11'd1;
                        col_rem <= cw_q;
                    end
                end else begin
                    col_rem <= col_rem - 1'b1;
                end
            end

            if (done) busy <= 1'b0;
        end
    end

endmodule
