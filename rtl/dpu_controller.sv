`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Module Name: dpu_controller
//
// Sequencing of the DPU: tells every PE which ALU operation to do and when its accumulator takes
// a value, and when the output register loads.
//
//   instruction op   alu_op   accumulator                      output register
//   OP_ADD           ADD      -                                alu_load  (out_valid next cycle)
//   OP_SUB           SUB      -                                alu_load
//   OP_MUL           MUL      - (element-wise product)         alu_load
//   OP_MAC           MUL      acc_load on the first word,      -
//                             acc_add on the others
//   after the last MAC word: LEVELS reduction cycles, alu_op = ADD, red_en = 1, acc_load = 1
//   (the PEs add the accumulator pairs fed back, see DPU.sv), then dot_load: the scalar is in
//   PE 0 and the output register loads it. It appears LEVELS + 2 cycles after the cycle of the
//   last word. With a single PE (LEVELS = 0) there is nothing to reduce: dot_load follows
//   the last word.
//
// alu_op uses the encoding of the instruction op for OP_ADD / OP_SUB / OP_MAC = ALU_ADD / ALU_SUB / ALU_MUL;
// OP_MUL (3) is mapped to ALU_MUL as well.
//////////////////////////////////////////////////////////////////////////////////
module dpu_controller #(
    parameter LEVELS = 2                 // reduction levels = log2(number of PEs)
)(
    input  logic       clk,
    input  logic       rst_n,

    input  logic       in_valid,
    input  logic [1:0] op,               // OP_ADD / OP_SUB / OP_MAC / OP_MUL
    input  logic       in_first,         // OP_MAC: first word of the dot product
    input  logic       in_last,          // OP_MAC: last word of the dot product

    output logic [1:0] alu_op,           // PEs: ALU_ADD / ALU_SUB / ALU_MUL
    output logic       red_en,           // PEs: take the fed-back accumulators as operands
    output logic       acc_load,         // PEs: acc <= result
    output logic       acc_add,          // PEs: acc <= acc + result
    output logic       alu_load,         // output register: load the ADD / SUB result word
    output logic       dot_load,         // output register: load the dot product scalar
    output logic       out_valid         // output register holds a valid result
);

    localparam [1:0] OP_MAC  = 2'd2;
    localparam [1:0] OP_MUL  = 2'd3;
    localparam [1:0] ALU_ADD = 2'd0;
    localparam [1:0] ALU_MUL = 2'd2;

    logic       red_busy;                // reduction levels are running
    logic [3:0] red_left;                // levels still to do

    wire mac_word = in_valid && (op == OP_MAC);

    assign red_en   = red_busy;
    assign alu_op   = red_busy        ? ALU_ADD :
                      (op == OP_MUL)  ? ALU_MUL : op;
    assign acc_load = (mac_word && in_first) || red_busy;
    assign acc_add  = mac_word && !in_first;
    assign alu_load = in_valid && (op != OP_MAC);

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            red_busy  <= 1'b0;
            red_left  <= '0;
            dot_load  <= 1'b0;
            out_valid <= 1'b0;
        end else begin
            dot_load  <= 1'b0;
            out_valid <= alu_load || dot_load;

            // the last word is being accumulated: start the tree
            if (mac_word && in_last) begin
                if (LEVELS == 0) begin
                    dot_load <= 1'b1;
                end else begin
                    red_busy <= 1'b1;
                    red_left <= LEVELS;
                end
            end

            // one reduction level per cycle
            if (red_busy) begin
                red_left <= red_left - 4'd1;
                if (red_left == 4'd1) begin
                    red_busy <= 1'b0;
                    dot_load <= 1'b1;
                end
            end
        end
    end

endmodule
