`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Module Name: dpu_pe
//
// One processing element (PE): handles one element (lane) of the 64-bit buffer word.
//
//   operands   x, y = the two elements (sign-extended), or - while the controller reduces
//              (red_en) - the accumulators of two PEs fed back from DPU.sv (red_a, red_b).
//
//   ALU        one functional unit, selected by alu_op:
//                  ALU_ADD   alu_res = x + y
//                  ALU_SUB   alu_res = x - y
//                  ALU_MUL   alu_res = a_el * b_el     (signed LANE_W x LANE_W -> ACC_W)
//              A padding lane (lane_ok = 0) gives 0, whatever the operation.
//              alu_out is the lane of a result word:
//                  ADD / SUB   the low LANE_W bits of alu_res
//                  MUL         (product + RND) with its low FRAC_BITS bits dropped, then the low LANE_W bits
//                              (the same narrowing as the dot product; FRAC_BITS = 0: low bits of the product)
//              RND = 0.5 of the dropped bits = 1 << (FRAC_BITS - 1) when ROUND_EN = 1 (round half up), else 0.
//
//   accumulator   written only when the controller triggers it:
//                  acc_load   acc <= alu_res            (first product of a dot product, a reduction level)
//                  acc_add    acc <= acc + alu_res      (the following products)
//
// All selection comes from dpu_controller; the PE has no state machine.
//////////////////////////////////////////////////////////////////////////////////
module dpu_pe #(
    parameter LANE_W = 16,
    parameter ACC_W  = 3 * LANE_W,       // accumulator width (48 for 16-bit lanes: guard bits for long sums)
    parameter FRAC_BITS = 15,            // fraction bits n of the Qm.n format (m = LANE_W - n): dropped from the product
    parameter ROUND_EN  = 1              // 1: add 0.5 (1 << (FRAC_BITS-1)) before the shift (round half up)
)(
    input  logic                     clk,
    input  logic                     rst_n,

    // element of the two input words
    input  logic                     lane_ok,      // 0: padding lane
    input  logic [LANE_W-1:0]        a_el,
    input  logic [LANE_W-1:0]        b_el,

    // ALU
    input  logic [1:0]               alu_op,       // ALU_ADD / ALU_SUB / ALU_MUL
    input  logic                     red_en,       // operands are red_a / red_b instead of the elements
    input  logic signed [ACC_W-1:0]  red_a,
    input  logic signed [ACC_W-1:0]  red_b,
    output logic [LANE_W-1:0]        alu_out,

    // accumulator
    input  logic                     acc_load,
    input  logic                     acc_add,
    output logic signed [ACC_W-1:0]  acc
);

    localparam [1:0] ALU_ADD = 2'd0;
    localparam [1:0] ALU_SUB = 2'd1;
    localparam [1:0] ALU_MUL = 2'd2;

    // ---------------- operands ----------------
    wire signed [LANE_W-1:0] a_s   = a_el;
    wire signed [LANE_W-1:0] b_s   = b_el;
    wire signed [ACC_W-1:0]  a_ext = a_s;                       // sign-extended
    wire signed [ACC_W-1:0]  b_ext = b_s;

    wire signed [ACC_W-1:0]  x = red_en ? red_a : a_ext;
    wire signed [ACC_W-1:0]  y = red_en ? red_b : b_ext;

    // ---------------- ALU ----------------
    wire signed [ACC_W-1:0]  a_x_b = a_s * b_s;                 // the multiplier

    logic signed [ACC_W-1:0] alu_res;

    always_comb begin
        case (alu_op)
            ALU_SUB: alu_res = x - y;
            ALU_MUL: alu_res = a_x_b;
            default: alu_res = x + y;
        endcase
        if (!(lane_ok || red_en)) alu_res = '0;                 // padding lane
    end

    // rounding constant: 0.5 of the dropped bits (0 when rounding is off or nothing is dropped)
    localparam integer RND_SH = (FRAC_BITS > 0) ? FRAC_BITS - 1 : 0;
    localparam logic signed [ACC_W-1:0] RND = ((ROUND_EN != 0) && (FRAC_BITS > 0)) ? ({{(ACC_W-1){1'b0}}, 1'b1} << RND_SH)
                                                                                    : {ACC_W{1'b0}};

    wire signed [ACC_W-1:0] mul_shr = (alu_res + RND) >>> FRAC_BITS;   // add 0.5, then drop the low bits

    assign alu_out = (alu_op == ALU_MUL) ? mul_shr[LANE_W-1:0] : alu_res[LANE_W-1:0];

    // ---------------- accumulator ----------------
    always_ff @(posedge clk) begin
        if (!rst_n)         acc <= '0;
        else if (acc_load)  acc <= alu_res;
        else if (acc_add)   acc <= acc + alu_res;
    end

endmodule
