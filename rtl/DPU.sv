`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Module Name: DPU (data processing unit)
//
// Pure datapath. It has no address counters: the DFU generates every BRAM address and says
// when the inputs are valid. This file only contains the input register stage, the processing
// elements (dpu_pe), the wiring between them and the output register; the sequencing is in dpu_controller.
//
// Input register stage: the BRAM data words (a, b) and every control input are registered once before
// they reach the PEs, so the path BRAM -> multiplier -> output register is cut in two. This adds one
// cycle of latency to every operation (out_valid appears 1 cycle later than without the stage); the
// throughput is unchanged. The transpose gather picks its element from the registered A word.
//////////////////////////////////////////////////////////////////////////////////
module DPU #(
    parameter DATA_WIDTH = 16,           // buffer word width
    parameter LANE_W     = DATA_WIDTH,   // element width, DATA_WIDTH must be a multiple
    parameter LANES      = DATA_WIDTH / LANE_W,   // processing elements (PEs) per word, a power of two
    parameter ACC_W      = 3 * LANE_W,   // accumulator width (48 for 16-bit lanes: guard bits for long sums)
    parameter FRAC_BITS  = 15,           // fraction bits n of the Qm.n format (m = LANE_W - n), e.g. 15 = Q1.15, 8 = Q8.8
    parameter ROUND_EN   = 1             // 1: add 0.5 (1 << (FRAC_BITS-1)) before the shift (round half up), 0: truncate
)(
    input  logic                  clk,
    input  logic                  rst_n,

    input  logic                  in_valid,
    input  logic [2:0]            op,           // OP_ADD (0) / OP_SUB (1) / OP_MAC (2) / OP_MUL (3) / OP_MATMUL (4) / OP_GATHER (5)
    input  logic                  in_first,     // OP_MAC / OP_MATMUL / OP_GATHER: first step of an accumulation / output word
    input  logic                  in_last,      // OP_MAC / OP_MATMUL / OP_GATHER: last step of an accumulation / output word
    input  logic [((LANES > 1) ? $clog2(LANES) : 1)-1:0] in_sel,   // OP_GATHER: lane of `a` that is taken
    input  logic                  in_a_load,    // OP_MATMUL: the word on `a` is a new A word (else the shift register is used)
    input  logic                  in_bcast_a,   // scalar operand: lane 0 of a goes to every PE
    input  logic [LANES-1:0]      in_mask,      // lane valid; an invalid lane (row padding) gives 0
    input  logic [DATA_WIDTH-1:0] a,
    input  logic [DATA_WIDTH-1:0] b,

    output logic                  out_valid,
    output logic [DATA_WIDTH-1:0] out_data
);

    localparam [2:0] OP_MATMUL = 3'd4;

    // ------------------------------------------------------------------
    // Input register stage: from here on only the registered copies are used
    // ------------------------------------------------------------------
    logic                      v_q, first_q, last_q, a_load_q, bcast_q;
    logic [2:0]                op_q;
    logic [((LANES > 1) ? $clog2(LANES) : 1)-1:0] sel_q;
    logic [LANES-1:0]          mask_q;
    logic [DATA_WIDTH-1:0]     a_q, b_q;

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            v_q      <= 1'b0;
            op_q     <= '0;
            first_q  <= 1'b0;
            last_q   <= 1'b0;
            a_load_q <= 1'b0;
            bcast_q  <= 1'b0;
            sel_q    <= '0;
            mask_q   <= '0;
        end else begin
            v_q      <= in_valid;
            op_q     <= op;
            first_q  <= in_first;
            last_q   <= in_last;
            a_load_q <= in_a_load;
            bcast_q  <= in_bcast_a;
            sel_q    <= in_sel;
            mask_q   <= in_mask;
        end
    end

    // data words: no reset needed, they are only used while v_q is set
    always_ff @(posedge clk) begin
        a_q <= a;
        b_q <= b;
    end

    // rounding constant: 0.5 of the dropped bits (0 when rounding is off or nothing is dropped)
    localparam integer RND_SH = (FRAC_BITS > 0) ? FRAC_BITS - 1 : 0;
    localparam logic signed [ACC_W-1:0] RND = ((ROUND_EN != 0) && (FRAC_BITS > 0)) ? ({{(ACC_W-1){1'b0}}, 1'b1} << RND_SH)
                                                                                    : {ACC_W{1'b0}};

    localparam LEVELS = $clog2(LANES);       // reduction levels (0 for a single PE)
    localparam HALF   = LANES / 2;           // PEs that keep a value in a reduction level

    // ------------------------------------------------------------------
    // Controller: one set of control signals for all PEs
    // ------------------------------------------------------------------
    logic [1:0] alu_op;                      // to the PEs: ADD / SUB / MUL
    logic       red_en;                      // to the PEs: operands are the fed-back accumulators
    logic       acc_load, acc_add;           // to the PEs: accumulator trigger
    logic       alu_load, dot_load, mm_load; // to the output register
    logic       g_load;                      // gather: write one element into the output register
    logic [((LEVELS > 0) ? LEVELS : 1)-1:0] g_lane;   // gather: lane of that element

    dpu_controller #(
        .LEVELS (LEVELS)
    ) u_ctrl (
        .clk       (clk),
        .rst_n     (rst_n),
        .in_valid  (v_q),
        .op        (op_q),
        .in_first  (first_q),
        .in_last   (last_q),
        .alu_op    (alu_op),
        .red_en    (red_en),
        .acc_load  (acc_load),
        .acc_add   (acc_add),
        .alu_load  (alu_load),
        .dot_load  (dot_load),
        .mm_load   (mm_load),
        .g_load    (g_load),
        .g_lane    (g_lane),
        .out_valid (out_valid)
    );

    // ------------------------------------------------------------------
    // Matmul: the A element every PE multiplies is lane 0 of a shift register
    // ------------------------------------------------------------------
    wire                   is_matmul = (op_q == OP_MATMUL);
    wire                   mm_step   = v_q && is_matmul;
    logic [DATA_WIDTH-1:0] a_sh;                               // the rest of the current A word
    wire  [DATA_WIDTH-1:0] a_cur     = a_load_q ? a_q : a_sh;   // the A word this step takes its element from
    wire  [LANE_W-1:0]     a_bcast   = a_cur[LANE_W-1:0];      // lane 0: A[i][k], the same for every PE

    always_ff @(posedge clk) begin
        if (!rst_n)        a_sh <= '0;
        else if (mm_step)  a_sh <= a_cur >> LANE_W;            // shift one lane towards lane 0
    end

    // ------------------------------------------------------------------
    // PEs and their wiring
    // ------------------------------------------------------------------
    logic [DATA_WIDTH-1:0]   alu_word;                 // ADD / SUB / MUL result of all PEs
    logic [DATA_WIDTH-1:0]   mm_word;                  // matmul result word: every accumulator, narrowed
    logic signed [ACC_W-1:0] acc_bus [0:LANES-1];      // accumulator of every PE

    genvar pe;
    generate
        for (pe = 0; pe < LANES; pe = pe + 1) begin : g_pe

            // reduction operands: PE i adds the pair (acc[2i], acc[2i+1]); the upper half has nothing left
            wire signed [ACC_W-1:0] red_a, red_b;
            if (pe < HALF) begin : g_pair
                assign red_a = acc_bus[2*pe];
                assign red_b = acc_bus[2*pe + 1];
            end else begin : g_idle
                assign red_a = {ACC_W{1'b0}};
                assign red_b = {ACC_W{1'b0}};
            end

            // matmul result lane: this PE's accumulator, add 0.5, low bits dropped
            wire signed [ACC_W-1:0] acc_shr = (acc_bus[pe] + RND) >>> FRAC_BITS;
            assign mm_word[pe*LANE_W +: LANE_W] = acc_shr[LANE_W-1:0];

            dpu_pe #(
                .LANE_W    (LANE_W),
                .ACC_W     (ACC_W),
                .FRAC_BITS (FRAC_BITS),
                .ROUND_EN  (ROUND_EN)
            ) u_pe (
                .clk       (clk),
                .rst_n     (rst_n),

                .lane_ok   (mask_q[pe]),
                .a_el      (is_matmul  ? a_bcast :                                   // matmul: A[i][k] for all
                            bcast_q    ? a_q[LANE_W-1:0] : a_q[pe*LANE_W +: LANE_W]),   // scalar srcA: lane 0 for all
                .b_el      (b_q[pe*LANE_W +: LANE_W]),

                .alu_op    (alu_op),
                .red_en    (red_en),
                .red_a     (red_a),
                .red_b     (red_b),
                .alu_out   (alu_word[pe*LANE_W +: LANE_W]),

                .acc_load  (acc_load),
                .acc_add   (acc_add),
                .acc       (acc_bus[pe])
            );
        end
    endgenerate

    // ------------------------------------------------------------------
    // Dot product scalar (PE 0 after the reduction), narrowed to one element
    // ------------------------------------------------------------------
    wire signed [ACC_W-1:0] dot_sum = acc_bus[0];               // the sum, in PE 0
    wire signed [ACC_W-1:0] dot_shr = (dot_sum + RND) >>> FRAC_BITS;   // add 0.5 once (after the tree), drop the low bits
    wire [LANE_W-1:0]       dot_out = dot_shr[LANE_W-1:0];      // keep the next LANE_W bits

    // ------------------------------------------------------------------
    // Gather (transpose): one element of the registered word a_q, picked by sel_q, goes into lane g_lane of the output register.
    // mask_q[0] = 0 marks a source row that does not exist (padding): the element is 0.
    // ------------------------------------------------------------------
    wire [LANE_W-1:0] g_elem = mask_q[0] ? a_q[sel_q * LANE_W +: LANE_W] : {LANE_W{1'b0}};

    // ------------------------------------------------------------------
    // Output register
    // ------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            out_data <= '0;
        end else if (g_load) begin
            if (g_lane == 0)                                // first element of a word: the other lanes are cleared
                out_data <= {{(DATA_WIDTH-LANE_W){1'b0}}, g_elem};
            else
                out_data[g_lane * LANE_W +: LANE_W] <= g_elem;
        end else if (alu_load) begin
            out_data <= alu_word;
        end else if (mm_load) begin
            out_data <= mm_word;
        end else if (dot_load) begin
            out_data             <= '0;
            out_data[LANE_W-1:0] <= dot_out;
        end
    end

endmodule
