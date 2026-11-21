`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Module Name: DPU (data processing unit)
//
// Pure datapath, one result word per cycle. It has no counters and no addresses:
// the DFU generates every BRAM address and says when the inputs are valid.
//
//     out = a (op) b          lane by lane
//
// A buffer word holds DATA_WIDTH/LANE_W independent lanes (e.g. 4 x 16 bit); each lane is one
// processing element and carries / borrows never cross a lane. LANE_W = DATA_WIDTH gives one wide lane.
// `in_mask` marks the valid lanes: the last word of a matrix row may only be partly used, and the
// padding lanes are written as 0.
//
// Timing: in_valid with a / b in cycle t -> out_valid with out_data in cycle t+1.
//////////////////////////////////////////////////////////////////////////////////
module DPU #(
    parameter DATA_WIDTH = 64,           // buffer word width
    parameter LANE_W     = DATA_WIDTH,   // lane width, DATA_WIDTH must be a multiple
    parameter LANES      = DATA_WIDTH / LANE_W   // processing elements per word
)(
    input  logic                  clk,
    input  logic                  rst_n,

    input  logic                  in_valid,
    input  logic [1:0]            op,           // OP_ADD / OP_SUB
    input  logic [LANES-1:0]      in_mask,      // lane valid; an invalid lane (row padding) gives 0
    input  logic [DATA_WIDTH-1:0] a,
    input  logic [DATA_WIDTH-1:0] b,

    output logic                  out_valid,
    output logic [DATA_WIDTH-1:0] out_data
);

    localparam [1:0] OP_ADD = 2'd0;
    localparam [1:0] OP_SUB = 2'd1;

    logic [DATA_WIDTH-1:0] result;

    always_comb begin
        for (int l = 0; l < LANES; l = l + 1) begin
            if (!in_mask[l])
                result[l*LANE_W +: LANE_W] = '0;
            else begin
                case (op)
                    OP_SUB:  result[l*LANE_W +: LANE_W] = a[l*LANE_W +: LANE_W] - b[l*LANE_W +: LANE_W];
                    default: result[l*LANE_W +: LANE_W] = a[l*LANE_W +: LANE_W] + b[l*LANE_W +: LANE_W];
                endcase
            end
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            out_valid <= 1'b0;
            out_data  <= '0;
        end else begin
            out_valid <= in_valid;
            if (in_valid) out_data <= result;
        end
    end

endmodule
