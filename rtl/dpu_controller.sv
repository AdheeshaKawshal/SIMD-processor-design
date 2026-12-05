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
//   OP_MAC           MUL      acc_load on the first word,      dot_load after the reduction
//                             acc_add on the others
//   OP_MATMUL        MUL      acc_load on the first step,      mm_load, one cycle after the last step:
//                             acc_add on the others            the accumulators of all PEs are a result word
//
//   Dot product: after the last MAC word the FSM goes to S_REDUCE for LEVELS cycles (alu_op = ADD,
//   red_en = 1, acc_load = 1: the PEs add the accumulator pairs fed back, see DPU.sv), then dot_load: the
//   scalar is in PE 0 and the output register loads it. It appears LEVELS + 2 cycles after the cycle of (counted from the registered word, DPU.sv adds one input stage)
//   the last word. With a single PE (LEVELS = 0) there is nothing to reduce: dot_load follows the last word.
//
//   OP_GATHER        -        - (the PEs are not used)         g_load: element -> lane g_lane of the output register,
//                                                              out_valid one cycle after the in_last element
//
//   Matrix multiply: no reduction. The step with in_last finishes an output word; the next cycle
//   (mm_load) the accumulators hold it while the next word's first step already restarts them (acc_load),
//   so one output word follows another without a gap. The result appears 2 cycles after the last step (3 with the DPU input register stage, see DPU.sv).
//
// alu_op: OP_ADD / OP_SUB map to ALU_ADD / ALU_SUB, OP_MUL / OP_MAC / OP_MATMUL to ALU_MUL.
//////////////////////////////////////////////////////////////////////////////////
module dpu_controller #(
    parameter LEVELS = 2                 // reduction levels = log2(number of PEs)
)(
    input  logic       clk,
    input  logic       rst_n,

    input  logic       in_valid,
    input  logic [2:0] op,               // OP_ADD / OP_SUB / OP_MAC / OP_MUL / OP_MATMUL
    input  logic       in_first,         // OP_MAC / OP_MATMUL: first step of an accumulation
    input  logic       in_last,          // OP_MAC / OP_MATMUL: last step of an accumulation

    output logic [1:0] alu_op,           // PEs: ALU_ADD / ALU_SUB / ALU_MUL
    output logic       red_en,           // PEs: take the fed-back accumulators as operands
    output logic       acc_load,         // PEs: acc <= result
    output logic       acc_add,          // PEs: acc <= acc + result
    output logic       alu_load,         // output register: load the ADD / SUB / MUL result word
    output logic       dot_load,         // output register: load the dot product scalar
    output logic       mm_load,          // output register: load the accumulators as a matmul result word
    output logic       g_load,           // OP_GATHER: write the selected element into lane g_lane of the output register
    output logic [((LEVELS > 0) ? LEVELS : 1)-1:0] g_lane,   // OP_GATHER: lane of the output register to write (0 clears the others)
    output logic       out_valid         // output register holds a valid result
);

    localparam [2:0] OP_ADD    = 3'd0;
    localparam [2:0] OP_SUB    = 3'd1;
    localparam [2:0] OP_MAC    = 3'd2;
    localparam [2:0] OP_MUL    = 3'd3;
    localparam [2:0] OP_MATMUL = 3'd4;
    localparam [2:0] OP_GATHER = 3'd5;
    localparam       GW        = (LEVELS > 0) ? LEVELS : 1;     // width of the lane counter
    localparam [1:0] ALU_ADD   = 2'd0;
    localparam [1:0] ALU_SUB   = 2'd1;
    localparam [1:0] ALU_MUL   = 2'd2;

    // FSM: only the dot product needs a sequence (the reduction levels)
    localparam [0:0] S_IDLE   = 1'b0,
                     S_REDUCE = 1'b1;
    logic       state;
    logic [3:0] red_left;                // reduction levels still to do

    wire mac_word = in_valid && (op == OP_MAC);
    wire mm_word  = in_valid && (op == OP_MATMUL);
    wire acc_word = mac_word || mm_word;

    assign red_en   = (state == S_REDUCE);
    assign alu_op   = red_en                            ? ALU_ADD :
                      (op == OP_SUB)                    ? ALU_SUB :
                      (op == OP_ADD)                    ? ALU_ADD : ALU_MUL;
    assign acc_load = (acc_word && in_first) || red_en;
    assign acc_add  = acc_word && !in_first;
    assign alu_load = in_valid && ((op == OP_ADD) || (op == OP_SUB) || (op == OP_MUL));

    // Gather (transpose): the in_first element goes to lane 0 (and clears the others), every next one to the
    // next lane; the word is complete when the in_last element is written, so out_valid follows one cycle later
    wire gat_word = in_valid && (op == OP_GATHER);
    logic [GW-1:0] g_cnt;                               // lane of the next element after the first
    assign g_load = gat_word;
    assign g_lane = in_first ? {GW{1'b0}} : g_cnt;

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            state     <= S_IDLE;
            red_left  <= '0;
            dot_load  <= 1'b0;
            mm_load   <= 1'b0;
            out_valid <= 1'b0;
            g_cnt     <= '0;
        end else begin
            dot_load  <= 1'b0;
            mm_load   <= mm_word && in_last;           // the last step is accumulated now: the word is ready next cycle
            out_valid <= alu_load || dot_load || mm_load || (gat_word && in_last);
            if (gat_word) g_cnt <= g_lane + 1'b1;

            case (state)
                S_IDLE: begin
                    // the last dot product word is accumulated: start the tree
                    if (mac_word && in_last) begin
                        if (LEVELS == 0) begin
                            dot_load <= 1'b1;
                        end else begin
                            state    <= S_REDUCE;
                            red_left <= LEVELS;
                        end
                    end
                end

                // one reduction level per cycle
                S_REDUCE: begin
                    red_left <= red_left - 4'd1;
                    if (red_left == 4'd1) begin
                        state    <= S_IDLE;
                        dot_load <= 1'b1;
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
