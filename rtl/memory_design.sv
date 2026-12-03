`timescale 1ns / 1ps
module memory_design #(
    parameter ADDR_WIDTH = 10,
    parameter DATA_WIDTH = 64,
    parameter KEEP_WIDTH = DATA_WIDTH/8,
    parameter LEN_W      = ADDR_WIDTH + 1     // transfer length in words: a full-depth transfer needs one more bit
)(
    input  logic                    clk,
    input  logic                    rst_n,

    // ---------------- AXI4-Stream slave: fills input_buffer_a ----------------
    input  logic [DATA_WIDTH-1:0]    s_axis_a_tdata,
    input  logic [KEEP_WIDTH-1:0]    s_axis_a_tkeep,
    input  logic                    s_axis_a_tvalid,
    output logic                    s_axis_a_tready,
    input  logic                    s_axis_a_tlast,
    // ---------------- AXI4-Stream slave B: fills input_buffer_b ----------------
    input  logic [DATA_WIDTH-1:0]    s_axis_b_tdata,
    input  logic [KEEP_WIDTH-1:0]    s_axis_b_tkeep,
    input  logic                    s_axis_b_tvalid,
    output logic                    s_axis_b_tready,
    input  logic                    s_axis_b_tlast,
    // ---------------- AXI4-Stream master: drains output_buffer -------------
    output logic [DATA_WIDTH-1:0]   m_axis_tdata,
    output logic [KEEP_WIDTH-1:0]   m_axis_tkeep,
    output logic                    m_axis_tvalid,
    input  logic                    m_axis_tready,
    output logic                    m_axis_tlast,

    // AXI-Stream side transfer sizing (in words), set before starting a stream
    // Each transfer also has a base: the BRAM word address of the first beat
    // (the slot of the descriptor in its pool, see AGU.sv).
    input  logic [LEN_W-1:0]         in_a_xfer_len,   // words to accept on s_axis
    input  logic [ADDR_WIDTH-1:0]    in_a_xfer_base,  // first input_buffer_a address
    input  logic                    in_a_xfer_start,
    output logic                    in_a_xfer_done,

    input  logic [LEN_W-1:0]        in_b_xfer_len,   // words to accept on s_axis_b
    input  logic [ADDR_WIDTH-1:0]   in_b_xfer_base,  // first input_buffer_b address
    input  logic                    in_b_xfer_start,
    output logic                    in_b_xfer_done,

    input  logic [LEN_W-1:0]        out_xfer_len,  // words to send on m_axis
    input  logic [ADDR_WIDTH-1:0]   out_xfer_base, // first output_buffer address to send
    input  logic                    out_xfer_start,
    output logic                    out_xfer_done,

    // ---------------- Compute-core side: reads input_buffer_a ----------------
    input  logic [ADDR_WIDTH-1:0]    core_in_a_addr,
    output logic [DATA_WIDTH-1:0]    core_in_a_data,

    // ---------------- Compute-core side: reads input_buffer_b --------------
    input  logic [ADDR_WIDTH-1:0]    core_in_b_addr,
    output logic [DATA_WIDTH-1:0]    core_in_b_data,

    // ---------------- Compute-core side: writes output_buffer --------------
    input  logic                     core_out_we,
    input  logic [ADDR_WIDTH-1:0]    core_out_addr,
    input  logic [DATA_WIDTH-1:0]    core_out_data,

    // The result is written into input buffer A (01) or B (10) INSTEAD of the output buffer: the DPU then owns
    // that buffer's write port (00 = result into the output buffer, the DMA streams own both input buffers).
    // The AGU guarantees no load into that buffer meanwhile.
    input  logic [1:0]               core_wr_pool
);

    // result write into an input buffer: all bytes of the word, at the result's address
    wire [KEEP_WIDTH-1:0]   core_wea    = core_out_we ? {KEEP_WIDTH{1'b1}} : {KEEP_WIDTH{1'b0}};
    wire                    core_to_a   = (core_wr_pool == 2'b01);
    wire                    core_to_b   = (core_wr_pool == 2'b10);

    // ===================== input_buffer_a: S_AXIS write side ==================
    logic [ADDR_WIDTH-1:0] in_a_wr_addr;
    logic [LEN_W-1:0]      in_a_wr_count;
    logic                  in_a_busy;

    wire in_a_wr_en = s_axis_a_tvalid && s_axis_a_tready;
    // byte-level write enable: only the lanes marked valid by tkeep are written,
    // so a short last beat doesn't corrupt the untouched bytes already in the BRAM.
    // Requires input_buffer_a regenerated with Write Enable width = KEEP_WIDTH (byte-write enable).
    wire [KEEP_WIDTH-1:0] in_a_wea_bytes = in_a_wr_en ? s_axis_a_tkeep : {KEEP_WIDTH{1'b0}};

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            in_a_wr_addr    <= '0;
            in_a_wr_count   <= '0;
            in_a_busy       <= 1'b0;
            in_a_xfer_done  <= 1'b0;
            s_axis_a_tready <= 1'b0;
            
        end else begin
            in_a_xfer_done <= 1'b0;

            if (!in_a_busy) begin
                s_axis_a_tready <= 1'b0;
                if (in_a_xfer_start) begin
                    in_a_busy     <= 1'b1;
                    in_a_wr_addr  <= in_a_xfer_base;
                    in_a_wr_count <= in_a_xfer_len;
                    s_axis_a_tready <= 1'b1;
                end
            end else begin
                s_axis_a_tready <= (in_a_wr_count != '0);
                if (in_a_wr_en) begin
                    in_a_wr_addr  <= in_a_wr_addr + 1'b1;
                    in_a_wr_count <= in_a_wr_count - 1'b1;
                    if (in_a_wr_count == {{(ADDR_WIDTH-1){1'b0}}, 1'b1} || s_axis_a_tlast) begin
                        in_a_busy       <= 1'b0;
                        s_axis_a_tready <= 1'b0;
                        in_a_xfer_done  <= 1'b1;
                    end
                end
            end
        end
    end

    blk_mem_gen_0 input_buffer_a (
        .clka  (clk),             // input logic clka
        .wea   (core_to_a ? core_wea       : in_a_wea_bytes),   // byte-write enable: DPU result or DMA stream
        .addra (core_to_a ? core_out_addr  : in_a_wr_addr),
        .dina  (core_to_a ? core_out_data  : s_axis_a_tdata),
        .clkb  (clk),          // input logic clkb
        .enb   (1'b1),         // input logic enb
        .addrb (core_in_a_addr), // input logic [9 : 0] addrb
        .doutb (core_in_a_data)  // output logic [63 : 0] doutb
    );

    // ===================== input_buffer_b: S_AXIS_B write side ==============
    // Same as input_buffer_a above, fed by the second read DMA.
    // Needs blk_mem_gen_2 generated with the same settings as blk_mem_gen_0.
    logic [ADDR_WIDTH-1:0] in_b_wr_addr;
    logic [LEN_W-1:0]      in_b_wr_count;
    logic                  in_b_busy;

    wire in_b_wr_en = s_axis_b_tvalid && s_axis_b_tready;
    wire [KEEP_WIDTH-1:0] in_b_wea_bytes = in_b_wr_en ? s_axis_b_tkeep : {KEEP_WIDTH{1'b0}};

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            in_b_wr_addr    <= '0;
            in_b_wr_count   <= '0;
            in_b_busy       <= 1'b0;
            in_b_xfer_done  <= 1'b0;
            s_axis_b_tready <= 1'b0;
        end else begin
            in_b_xfer_done <= 1'b0;

            if (!in_b_busy) begin
                s_axis_b_tready <= 1'b0;
                if (in_b_xfer_start) begin
                    in_b_busy       <= 1'b1;
                    in_b_wr_addr    <= in_b_xfer_base;
                    in_b_wr_count   <= in_b_xfer_len;
                    s_axis_b_tready <= 1'b1;
                end
            end else begin
                s_axis_b_tready <= (in_b_wr_count != '0);
                if (in_b_wr_en) begin
                    in_b_wr_addr  <= in_b_wr_addr + 1'b1;
                    in_b_wr_count <= in_b_wr_count - 1'b1;
                    if (in_b_wr_count == {{(ADDR_WIDTH-1){1'b0}}, 1'b1} || s_axis_b_tlast) begin
                        in_b_busy       <= 1'b0;
                        s_axis_b_tready <= 1'b0;
                        in_b_xfer_done  <= 1'b1;
                    end
                end
            end
        end
    end

    // blk_mem_gen_2 in this project was generated with "Use ENA Pin" for port A
    // (blk_mem_gen_0/1 use "Always Enabled"), so ena must be tied high here.
    // If the IP is regenerated with Always Enabled, remove the .ena line.
    blk_mem_gen_2 input_buffer_b (
        .clka  (clk),
        .ena   (1'b1),
        .wea   (core_to_b ? core_wea       : in_b_wea_bytes),
        .addra (core_to_b ? core_out_addr  : in_b_wr_addr),
        .dina  (core_to_b ? core_out_data  : s_axis_b_tdata),
        .clkb  (clk),
        .enb   (1'b1),
        .addrb (core_in_b_addr),
        .doutb (core_in_b_data)
    );

    localparam OUT_FIFO_DEPTH = 4;
    localparam OUT_PTR_W      = 2;   // log2(OUT_FIFO_DEPTH)

    logic [ADDR_WIDTH-1:0] out_rd_addr;
    logic [LEN_W-1:0]      out_rd_count;   // words still to issue
    logic                  out_busy;       // transfer in progress (BRAM port B enabled)
    logic                  out_rd_valid_d; // doutb holds the word issued last cycle
    logic                  out_rd_last_d;  // ... and it is the last word of the transfer
    logic [DATA_WIDTH-1:0] out_rd_data;

    logic [DATA_WIDTH-1:0] ofifo_data [0:OUT_FIFO_DEPTH-1];
    logic                  ofifo_last [0:OUT_FIFO_DEPTH-1];
    logic [OUT_PTR_W-1:0]  ofifo_wptr, ofifo_rptr;
    logic [OUT_PTR_W:0]    ofifo_count;

    wire out_rd_issue = out_busy && ((ofifo_count + out_rd_valid_d) < OUT_FIFO_DEPTH);
    wire ofifo_push   = out_rd_valid_d;
    wire ofifo_pop    = m_axis_tvalid && m_axis_tready;

    assign m_axis_tvalid = (ofifo_count != 0);
    assign m_axis_tdata  = ofifo_data[ofifo_rptr];
    assign m_axis_tlast  = ofifo_last[ofifo_rptr];
    assign m_axis_tkeep  = {KEEP_WIDTH{1'b1}};   // every beat is a full 64-bit word

    always_ff @(posedge clk) begin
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
                        out_rd_addr  <= out_xfer_base;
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
        .clka  (clk),            // input logic clka
        .wea   (core_out_we && (core_wr_pool == 2'b00)),   // a result written into an input buffer is not copied here
        .addra (core_out_addr),  // input logic [9 : 0] addra
        .dina  (core_out_data),  // input logic [63 : 0] dina
        .clkb  (clk),            // input logic clkb
        .enb   (out_busy),       // on for the whole transfer
        .addrb (out_rd_addr),    // input logic [9 : 0] addrb
        .doutb (out_rd_data)     // output logic [63 : 0] doutb
    );

endmodule
