`timescale 1ns / 1ps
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
    output wire [DATA_WIDTH-1:0]    m_axis_tdata,
    output wire [KEEP_WIDTH-1:0]    m_axis_tkeep,
    output wire                     m_axis_tvalid,
    input  wire                     m_axis_tready,
    output wire                     m_axis_tlast,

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

    localparam OUT_FIFO_DEPTH = 4;
    localparam OUT_PTR_W      = 2;   // log2(OUT_FIFO_DEPTH)

    reg [ADDR_WIDTH-1:0] out_rd_addr;
    reg [ADDR_WIDTH-1:0] out_rd_count;   // words still to issue
    reg                  out_busy;       // transfer in progress (BRAM port B enabled)
    reg                  out_rd_valid_d; // doutb holds the word issued last cycle
    reg                  out_rd_last_d;  // ... and it is the last word of the transfer
    wire [DATA_WIDTH-1:0] out_rd_data;

    reg [DATA_WIDTH-1:0] ofifo_data [0:OUT_FIFO_DEPTH-1];
    reg                  ofifo_last [0:OUT_FIFO_DEPTH-1];
    reg [OUT_PTR_W-1:0]  ofifo_wptr, ofifo_rptr;
    reg [OUT_PTR_W:0]    ofifo_count;

    wire out_rd_issue = out_busy && ((ofifo_count + out_rd_valid_d) < OUT_FIFO_DEPTH);
    wire ofifo_push   = out_rd_valid_d;
    wire ofifo_pop    = m_axis_tvalid && m_axis_tready;

    assign m_axis_tvalid = (ofifo_count != 0);
    assign m_axis_tdata  = ofifo_data[ofifo_rptr];
    assign m_axis_tlast  = ofifo_last[ofifo_rptr];
    assign m_axis_tkeep  = {KEEP_WIDTH{1'b1}};   // every beat is a full 64-bit word

    always @(posedge clk) begin
        if (!rst_n) begin
            out_rd_addr    <= '0;
            out_rd_count   <= '0;
            out_busy       <= 1'b0;
            out_rd_valid_d <= 1'b0;
            out_rd_last_d  <= 1'b0;
            out_xfer_done  <= 1'b0;
            ofifo_wptr     <= '0;
            ofifo_rptr     <= '0;
            ofifo_count    <= '0;
        end else begin
            out_xfer_done  <= 1'b0;
            out_rd_valid_d <= 1'b0;

            if (!out_busy) begin
                if (out_xfer_start) begin
                    if (out_xfer_len == '0) begin
                        out_xfer_done <= 1'b1;      // nothing to send
                    end else begin
                        out_busy     <= 1'b1;
                        out_rd_addr  <= '0;
                        out_rd_count <= out_xfer_len;
                    end
                end
            end else if (out_rd_issue) begin
                out_rd_addr    <= out_rd_addr + 1'b1;
                out_rd_count   <= out_rd_count - 1'b1;
                out_rd_valid_d <= 1'b1;             // issued address is on doutb next cycle
                out_rd_last_d  <= (out_rd_count == {{(ADDR_WIDTH-1){1'b0}}, 1'b1});
                if (out_rd_count == {{(ADDR_WIDTH-1){1'b0}}, 1'b1})
                    out_busy <= 1'b0;
            end
            // else: FIFO full (DMA not ready) - address held, enb stays high, doutb re-reads the
            // same address but out_rd_valid_d is 0 so it is ignored.

            if (ofifo_push) begin
                ofifo_data[ofifo_wptr] <= out_rd_data;
                ofifo_last[ofifo_wptr] <= out_rd_last_d;
                ofifo_wptr             <= ofifo_wptr + 1'b1;
            end
            if (ofifo_pop) begin
                ofifo_rptr <= ofifo_rptr + 1'b1;
                if (m_axis_tlast) out_xfer_done <= 1'b1;   // last word accepted by the DMA
            end
            ofifo_count <= ofifo_count + ofifo_push - ofifo_pop;
        end
    end

    blk_mem_gen_1 output_buffer (
        .clka  (clk),            // input wire clka
        .wea   (core_out_we),    // input wire [0 : 0] wea
        .addra (core_out_addr),  // input wire [9 : 0] addra
        .dina  (core_out_data),  // input wire [63 : 0] dina
        .clkb  (clk),            // input wire clkb
        .enb   (out_busy),       // on for the whole transfer
        .addrb (out_rd_addr),    // input wire [9 : 0] addrb
        .doutb (out_rd_data)     // output wire [63 : 0] doutb
    );

endmodule
