`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company:
// Engineer:
//
// Create Date: 10/03/2026 10:39:53 PM
// Design Name:
// Module Name: memory_design
// Project Name:
// Target Devices:
// Tool Versions:
// Description:
//   input_buffer  : written by S_AXIS (incoming data), read by the compute core
//   output_buffer : written by the compute core, drained by M_AXIS (outgoing data)
// Dependencies:
//
// Revision:
// Revision 0.01 - File Created
// Additional Comments:
//
//////////////////////////////////////////////////////////////////////////////////

module memory_design #(
    parameter ADDR_WIDTH = 10,
    parameter DATA_WIDTH = 64,
    parameter KEEP_WIDTH = DATA_WIDTH/8
)(
    input  wire                     clk,
    input  wire                     rst_n,

    // ---------------- AXI4-Stream slave: fills input_buffer ----------------
    input  wire [DATA_WIDTH-1:0]    s_axis_tdata,
    input  wire [KEEP_WIDTH-1:0]    s_axis_tkeep,
    input  wire                     s_axis_tvalid,
    output reg                      s_axis_tready,
    input  wire                     s_axis_tlast,

    // ---------------- AXI4-Stream master: drains output_buffer -------------
    output reg  [DATA_WIDTH-1:0]    m_axis_tdata,
    output reg  [KEEP_WIDTH-1:0]    m_axis_tkeep,
    output reg                      m_axis_tvalid,
    input  wire                     m_axis_tready,
    output reg                      m_axis_tlast,

    // AXI-Stream side transfer sizing (in words), set before starting a stream
    input  wire [ADDR_WIDTH-1:0]    in_xfer_len,   // words to accept on s_axis
    input  wire                     in_xfer_start,
    output reg                      in_xfer_done,

    input  wire [ADDR_WIDTH-1:0]    out_xfer_len,  // words to send on m_axis
    input  wire                     out_xfer_start,
    output reg                      out_xfer_done,

    // ---------------- Compute-core side: reads input_buffer ----------------
    input  wire [ADDR_WIDTH-1:0]    core_in_addr,
    output wire [DATA_WIDTH-1:0]    core_in_data,

    // ---------------- Compute-core side: writes output_buffer --------------
    input  wire                     core_out_we,
    input  wire [ADDR_WIDTH-1:0]    core_out_addr,
    input  wire [DATA_WIDTH-1:0]    core_out_data
);

    // ===================== input_buffer: S_AXIS write side ==================
    reg [ADDR_WIDTH-1:0] in_wr_addr;
    reg [ADDR_WIDTH-1:0] in_wr_count;
    reg                  in_busy;

    wire in_wr_en = s_axis_tvalid && s_axis_tready;
    // byte-level write enable: only the lanes marked valid by tkeep are written,
    // so a short last beat doesn't corrupt the untouched bytes already in the BRAM.
    // Requires input_buffer regenerated with Write Enable width = KEEP_WIDTH (byte-write enable).
    wire [KEEP_WIDTH-1:0] in_wea_bytes = in_wr_en ? s_axis_tkeep : {KEEP_WIDTH{1'b0}};

    always @(posedge clk) begin
        if (!rst_n) begin
            in_wr_addr    <= '0;
            in_wr_count   <= '0;
            in_busy       <= 1'b0;
            in_xfer_done  <= 1'b0;
            s_axis_tready <= 1'b0;
            
        end else begin
            in_xfer_done <= 1'b0;

            if (!in_busy) begin
                s_axis_tready <= 1'b0;
                if (in_xfer_start) begin
                    in_busy     <= 1'b1;
                    in_wr_addr  <= '0;
                    in_wr_count <= in_xfer_len;
                    s_axis_tready <= 1'b1;
                end
            end else begin
                s_axis_tready <= (in_wr_count != '0);
                if (in_wr_en) begin
                    in_wr_addr  <= in_wr_addr + 1'b1;
                    in_wr_count <= in_wr_count - 1'b1;
                    if (in_wr_count == {{(ADDR_WIDTH-1){1'b0}}, 1'b1} || s_axis_tlast) begin
                        in_busy       <= 1'b0;
                        s_axis_tready <= 1'b0;
                        in_xfer_done  <= 1'b1;
                    end
                end
            end
        end
    end

    blk_mem_gen_0 input_buffer (
        .clka  (clk),             // input wire clka
        .wea   (in_wea_bytes),    // input wire [7 : 0] wea (byte-write enable)
        .addra (in_wr_addr),   // input wire [9 : 0] addra
        .dina  (s_axis_tdata), // input wire [63 : 0] dina
        .clkb  (clk),          // input wire clkb
        .enb   (1'b1),         // input wire enb
        .addrb (core_in_addr), // input wire [9 : 0] addrb
        .doutb (core_in_data)  // output wire [63 : 0] doutb
    );

    // ===================== output_buffer: M_AXIS read side ==================
    reg [ADDR_WIDTH-1:0] out_rd_addr;
    reg [ADDR_WIDTH-1:0] out_rd_count;
    reg                  out_busy;
    reg                  out_rd_valid_d;  // one-shot: doutb is valid for this cycle only
                                           // (1-cycle BRAM read latency: set the cycle after
                                           // out_rd_en fires, mirroring addra->doutb delay)
    reg                  out_rd_last_d;   // paired with out_rd_valid_d: this beat is the last one

    // Only one read may be in flight: a read issued while another is still on its way
    // to m_axis_tdata would land on top of a beat the DMA has not accepted yet
    // (BRAM latency + output register = 2 cycles, so tvalid/tready lag the issue).
    wire out_rd_en = out_busy && !out_rd_valid_d && (m_axis_tready || !m_axis_tvalid);
    wire [DATA_WIDTH-1:0] out_rd_data;

    always @(posedge clk) begin
        if (!rst_n) begin
            out_rd_addr    <= '0;
            out_rd_count   <= '0;
            out_busy       <= 1'b0;
            out_rd_valid_d <= 1'b0;
            out_rd_last_d  <= 1'b0;
            out_xfer_done  <= 1'b0;
            m_axis_tvalid  <= 1'b0;
            m_axis_tlast   <= 1'b0;
            m_axis_tkeep   <= {KEEP_WIDTH{1'b0}};
        end else begin
            out_xfer_done  <= 1'b0;
            out_rd_valid_d <= 1'b0; // one-shot by default; only (re)armed below when a read actually fires

            if (m_axis_tvalid && m_axis_tready) begin
                m_axis_tvalid <= 1'b0;
            end

            if (!out_busy) begin
                if (out_xfer_start) begin
                    out_busy     <= 1'b1;
                    out_rd_addr  <= '0;
                    out_rd_count <= out_xfer_len;
                end
            end else if (out_rd_en) begin
                out_rd_addr    <= out_rd_addr + 1'b1;
                out_rd_count   <= out_rd_count - 1'b1;
                out_rd_valid_d <= 1'b1; // address issued this cycle is on doutb next cycle
                out_rd_last_d  <= (out_rd_count == {{(ADDR_WIDTH-1){1'b0}}, 1'b1});
                if (out_rd_count == {{(ADDR_WIDTH-1){1'b0}}, 1'b1}) begin
                    out_busy <= 1'b0;
                end
            end
            // else: out_busy but stalled on backpressure (out_rd_en low) -
            // out_rd_valid_d stays cleared above so no stale data gets
            // re-latched into m_axis_tdata every stalled cycle.

            if (out_rd_valid_d) begin
                m_axis_tdata  <= out_rd_data;
                m_axis_tkeep  <= {KEEP_WIDTH{1'b1}}; // every beat is a full 64-bit word
                m_axis_tvalid <= 1'b1;
                m_axis_tlast  <= out_rd_last_d;
                if (out_rd_last_d) out_xfer_done <= 1'b1;
            end
        end
    end

    blk_mem_gen_1 output_buffer (
        .clka  (clk),            // input wire clka
        .wea   (core_out_we),    // input wire [0 : 0] wea
        .addra (core_out_addr),  // input wire [9 : 0] addra
        .dina  (core_out_data),  // input wire [63 : 0] dina
        .clkb  (clk),            // input wire clkb
        .enb   (out_rd_en),      // input wire enb
        .addrb (out_rd_addr),    // input wire [9 : 0] addrb
        .doutb (out_rd_data)     // output wire [63 : 0] doutb
    );

endmodule
