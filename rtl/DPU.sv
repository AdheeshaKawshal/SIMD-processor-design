`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Module Name: DPU (data processing unit)
//
// Pure datapath. It has no address counters: the DFU generates every BRAM address and says
// when the inputs are valid. This file only contains the processing elements (dpu_pe), the wiring
// between them and the output register; the sequencing is in dpu_controller.
//
// A buffer word holds LANES = DATA_WIDTH / LANE_W elements (e.g. 4 x 16 bit); element `pe` goes to
// PE number `pe`. `in_mask` marks the valid lanes: the last word of a matrix row may only be partly used.
//
//   OP_ADD / OP_SUB   out = a (op) b, lane by lane, carries never cross a lane. Padding lanes give 0.
//                     in_valid with a / b in cycle t -> out_valid with out_data in cycle t+1.
//   OP_MUL            out = a * b, lane by lane, signed. The product is ACC_W bits wide; its low FRAC_BITS
//                     bits are dropped and the next LANE_W bits are the result lane (like the dot product,
//                     no rounding, no saturation). Same timing as ADD / SUB.
//
//   OP_MAC            dot product of signed LANE_W-bit elements.
//     1. Accumulate   every PE: acc[pe] <= acc[pe] + a[pe] * b[pe], one word per cycle.
//                     `in_first` starts from 0, `in_last` marks the final word.
//     2. Reduce       the accumulators are fed back to the PEs' adders as a binary tree:
//                         PE i (i < LANES/2):   red_a = acc[2i]     red_b = acc[2i + 1]
//                                               acc[i] <= red_a + red_b
//                     Every level halves the number of live values (PEs i >= LANES/2 load 0), so
//                     LANES values need log2(LANES) levels, one cycle each, and the sum ends in acc[0]:
//                         4 PEs   level 0: acc0 = acc0+acc1   acc1 = acc2+acc3
//                                 level 1: acc0 = acc0+acc1
//                     LANES must be a power of two.
//     The result has the size of one input element (signed LANE_W bits): one out_valid pulse, scalar in
//     lane 0 of out_data (other lanes 0), LEVELS + 2 cycles after the cycle of the last word.
//     The wide sum is narrowed by truncating its LOW bits only (fixed-point scaling):
//         result = (sum >>> FRAC_BITS)[LANE_W-1:0]
//     e.g. FRAC_BITS = 15: two Q1.15 vectors give a Q1.15 result. FRAC_BITS = 0: plain integers.
//     No rounding and no saturation: a result outside the LANE_W range wraps (only the low LANE_W bits of
//     the shifted value are kept), like ADD / SUB.
//////////////////////////////////////////////////////////////////////////////////
module DPU #(
    parameter DATA_WIDTH = 16,           // buffer word width
    parameter LANE_W     = DATA_WIDTH,   // element width, DATA_WIDTH must be a multiple
    parameter LANES      = DATA_WIDTH / LANE_W,   // processing elements (PEs) per word, a power of two
    parameter ACC_W      = 2 * LANE_W,   // accumulator width
    parameter FRAC_BITS  = 15            // dot product: low bits dropped from the sum (fraction bits of the format)
)(
    input  logic                  clk,
    input  logic                  rst_n,

    input  logic                  in_valid,
    input  logic [1:0]            op,           // OP_ADD (0) / OP_SUB (1) / OP_MAC (2) / OP_MUL (3)
    input  logic                  in_first,     // OP_MAC: first word of the dot product
    input  logic                  in_last,      // OP_MAC: last word of the dot product
    input  logic                  in_bcast_b,   // scalar operand: lane 0 of b goes to every PE
    input  logic [LANES-1:0]      in_mask,      // lane valid; an invalid lane (row padding) gives 0
    input  logic [DATA_WIDTH-1:0] a,
    input  logic [DATA_WIDTH-1:0] b,

    output logic                  out_valid,
    output logic [DATA_WIDTH-1:0] out_data
);

    localparam LEVELS = $clog2(LANES);       // reduction levels (0 for a single PE)
    localparam HALF   = LANES / 2;           // PEs that keep a value in a reduction level

    // ------------------------------------------------------------------
    // Controller: one set of control signals for all PEs
    // ------------------------------------------------------------------
    logic [1:0] alu_op;                      // to the PEs: ADD / SUB / MUL
    logic       red_en;                      // to the PEs: operands are the fed-back accumulators
    logic       acc_load, acc_add;           // to the PEs: accumulator trigger
    logic       alu_load, dot_load;          // to the output register

    dpu_controller #(
        .LEVELS (LEVELS)
    ) u_ctrl (
        .clk       (clk),
        .rst_n     (rst_n),
        .in_valid  (in_valid),
        .op        (op),
        .in_first  (in_first),
        .in_last   (in_last),
        .alu_op    (alu_op),
        .red_en    (red_en),
        .acc_load  (acc_load),
        .acc_add   (acc_add),
        .alu_load  (alu_load),
        .dot_load  (dot_load),
        .out_valid (out_valid)
    );

    // ------------------------------------------------------------------
    // PEs and their wiring
    // ------------------------------------------------------------------
    logic [DATA_WIDTH-1:0]   alu_word;                 // ADD / SUB result of all PEs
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

            dpu_pe #(
                .LANE_W    (LANE_W),
                .ACC_W     (ACC_W),
                .FRAC_BITS (FRAC_BITS)
            ) u_pe (
                .clk       (clk),
                .rst_n     (rst_n),

                .lane_ok   (in_mask[pe]),
                .a_el      (a[pe*LANE_W +: LANE_W]),
                .b_el      (in_bcast_b ? b[LANE_W-1:0] : b[pe*LANE_W +: LANE_W]),   // scalar: lane 0 for all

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
    wire signed [ACC_W-1:0] dot_shr = dot_sum >>> FRAC_BITS;    // drop the low bits
    wire [LANE_W-1:0]       dot_out = dot_shr[LANE_W-1:0];      // keep the next LANE_W bits

    // ------------------------------------------------------------------
    // Output register
    // ------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            out_data <= '0;
        end else if (alu_load) begin
            out_data <= alu_word;
        end else if (dot_load) begin
            out_data             <= '0;
            out_data[LANE_W-1:0] <= dot_out;
        end
    end

endmodule
