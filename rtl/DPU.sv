`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Module Name: DPU (data processing unit)
//
// Compute engine. On `start` it walks the input buffers word by word:
//     out[i] = in_a[i] + in_b[i]        for i in [0, len)
// and writes the result into the output buffer.
//
// Timing (the BRAM read has one cycle of latency):
//   cycle t   : address i is driven on core_in_a_addr / core_in_b_addr
//   cycle t+1 : core_in_*_data holds word i, the result is registered
//   cycle t+2 : core_out_we / addr / data present word i to the output buffer
// `done` pulses for one cycle when the last word has been written.
//////////////////////////////////////////////////////////////////////////////////
module DPU #(
    parameter DATA_WIDTH = 64,   // buffer word width
    parameter ADDR_WIDTH = 10    // buffer depth = 2**ADDR_WIDTH words
)(
    input  logic                  clk,
    input  logic                  rst_n,

    // ---------------- control ----------------
    input  logic                  start,        // pulse: run over `len` words (ignored while busy)
    input  logic [ADDR_WIDTH-1:0] len,          // words to process
    output logic                  busy,
    output logic                  done,         // pulse, last word written

    // ---------------- input buffers A / B (read side) ----------------
    output logic [ADDR_WIDTH-1:0] core_in_a_addr,
    input  logic [DATA_WIDTH-1:0] core_in_a_data,
    output logic [ADDR_WIDTH-1:0] core_in_b_addr,
    input  logic [DATA_WIDTH-1:0] core_in_b_data,

    // ---------------- output buffer (write side) ----------------
    output logic                  core_out_we,
    output logic [ADDR_WIDTH-1:0] core_out_addr,
    output logic [DATA_WIDTH-1:0] core_out_data
);

    logic [ADDR_WIDTH-1:0] n_words;       // length of the current run
    logic [ADDR_WIDTH-1:0] rd_addr;       // next address to issue
    logic [ADDR_WIDTH-1:0] wr_addr;       // address whose data is valid this cycle
    logic                  rd_issued;     // core_in_*_data is valid for wr_addr this cycle

    assign core_in_a_addr = rd_addr;
    assign core_in_b_addr = rd_addr;

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            busy          <= 1'b0;
            done          <= 1'b0;
            n_words       <= '0;
            rd_addr       <= '0;
            wr_addr       <= '0;
            rd_issued     <= 1'b0;
            core_out_we   <= 1'b0;
            core_out_addr <= '0;
            core_out_data <= '0;
        end else begin
            done        <= 1'b0;
            core_out_we <= 1'b0;

            if (!busy) begin
                if (start) begin
                    if (len == '0) begin
                        done <= 1'b1;               // nothing to compute
                    end else begin
                        busy      <= 1'b1;
                        n_words   <= len;
                        rd_addr   <= '0;
                        rd_issued <= 1'b0;
                    end
                end
            end else begin
                // issue the next read address while any remain
                if (rd_addr != n_words) begin
                    wr_addr   <= rd_addr;
                    rd_issued <= 1'b1;
                    rd_addr   <= rd_addr + 1'b1;
                end else begin
                    rd_issued <= 1'b0;
                end

                // one cycle later the buffers hold the word for wr_addr: add & write
                if (rd_issued) begin
                    core_out_we   <= 1'b1;
                    core_out_addr <= wr_addr;
                    core_out_data <= core_in_a_data + core_in_b_data;
                    if (wr_addr == n_words - 1'b1) begin
                        busy <= 1'b0;
                        done <= 1'b1;
                    end
                end
            end
        end
    end

endmodule
