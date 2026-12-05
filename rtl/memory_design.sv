`timescale 1ns / 1ps
// Input / output buffers between the DMA streams (DMA_WIDTH bits per beat) and the compute core (CORE_WIDTH bits
// per BRAM word). The BRAMs are CORE_WIDTH wide on both ports:
//   input buffers   DMA beats -> stream_upsizer -> one BRAM word write; the DPU can write a whole word directly
//   output buffer   BRAM word read -> FIFO -> stream_downsizer -> DMA beats
// Transfer lengths, bases and addresses are all in BRAM words; the beats per word (CORE_WIDTH / DMA_WIDTH) are
// handled inside the stream converters. A transfer therefore always moves whole words.
module memory_design #(
    parameter ADDR_WIDTH = 10,
    parameter CORE_WIDTH = 256,                  // BRAM word width
    parameter DMA_WIDTH  = 64,                   // AXI-Stream beat width, CORE_WIDTH must be a multiple
    parameter KEEP_WIDTH = DMA_WIDTH/8,          // tkeep width of the streams
    parameter CORE_KEEP  = CORE_WIDTH/8,         // byte-write enable width of the BRAMs
    parameter LEN_W      = ADDR_WIDTH + 1        // transfer length in words: a full-depth transfer needs one more bit
)(
    input  logic                    clk,
    input  logic                    rst_n,

    // ---------------- AXI4-Stream slave: fills input_buffer_a ----------------
    input  logic [DMA_WIDTH-1:0]    s_axis_a_tdata,
    input  logic [KEEP_WIDTH-1:0]   s_axis_a_tkeep,   // not used: a transfer is whole words
    input  logic                    s_axis_a_tvalid,
    output logic                    s_axis_a_tready,
    input  logic                    s_axis_a_tlast,   // not used: the transfer ends after in_a_xfer_len words
    // ---------------- AXI4-Stream slave B: fills input_buffer_b ----------------
    input  logic [DMA_WIDTH-1:0]    s_axis_b_tdata,
    input  logic [KEEP_WIDTH-1:0]   s_axis_b_tkeep,   // not used
    input  logic                    s_axis_b_tvalid,
    output logic                    s_axis_b_tready,
    input  logic                    s_axis_b_tlast,   // not used
    // ---------------- AXI4-Stream master: drains output_buffer -------------
    output logic [DMA_WIDTH-1:0]    m_axis_tdata,
    output logic [KEEP_WIDTH-1:0]   m_axis_tkeep,
    output logic                    m_axis_tvalid,
    input  logic                    m_axis_tready,
    output logic                    m_axis_tlast,

    // AXI-Stream side transfer sizing (in BRAM words), set before starting a stream
    // Each transfer also has a base: the BRAM word address of the first word
    // (the slot of the descriptor in its pool, see AGU.sv).
    input  logic [LEN_W-1:0]         in_a_xfer_len,   // words to accept on s_axis
    input  logic [ADDR_WIDTH-1:0]    in_a_xfer_base,  // first input_buffer_a address
    input  logic                    in_a_xfer_start,
    output logic                    in_a_xfer_done,
    input  logic                    in_a_clr,        // a load into buffer A was issued: restart the count
    output logic [LEN_W-1:0]        in_a_loaded,     // words written into buffer A since then

    input  logic [LEN_W-1:0]        in_b_xfer_len,   // words to accept on s_axis_b
    input  logic [ADDR_WIDTH-1:0]   in_b_xfer_base,  // first input_buffer_b address
    input  logic                    in_b_xfer_start,
    output logic                    in_b_xfer_done,
    input  logic                    in_b_clr,        // a load into buffer B was issued: restart the count
    output logic [LEN_W-1:0]        in_b_loaded,     // words written into buffer B since then

    input  logic [LEN_W-1:0]        out_xfer_len,  // words to send on m_axis
    input  logic [ADDR_WIDTH-1:0]   out_xfer_base, // first output_buffer address to send
    input  logic                    out_xfer_start,
    output logic                    out_xfer_done,

    // ---------------- Compute-core side: reads input_buffer_a ----------------
    input  logic [ADDR_WIDTH-1:0]    core_in_a_addr,
    output logic [CORE_WIDTH-1:0]    core_in_a_data,

    // ---------------- Compute-core side: reads input_buffer_b --------------
    input  logic [ADDR_WIDTH-1:0]    core_in_b_addr,
    output logic [CORE_WIDTH-1:0]    core_in_b_data,

    // ---------------- Compute-core side: writes output_buffer --------------
    input  logic                     core_out_we,
    input  logic [ADDR_WIDTH-1:0]    core_out_addr,
    input  logic [CORE_WIDTH-1:0]    core_out_data,

    // The result is written into input buffer A (01) or B (10) INSTEAD of the output buffer: the DPU then owns
    // that buffer's write port (00 = result into the output buffer, the DMA streams own both input buffers).
    // The AGU guarantees no load into that buffer meanwhile.
    input  logic [1:0]               core_wr_pool
);

    // result write into an input buffer: all bytes of the word, at the result's address
    wire [CORE_KEEP-1:0]    core_wea    = core_out_we ? {CORE_KEEP{1'b1}} : {CORE_KEEP{1'b0}};
    wire                    core_to_a   = (core_wr_pool == 2'b01);
    wire                    core_to_b   = (core_wr_pool == 2'b10);

    // ===================== input_buffer_a: S_AXIS write side ==================
    logic [ADDR_WIDTH-1:0] in_a_wr_addr;
    logic [LEN_W-1:0]      in_a_wr_count;     // words still to write
    logic                  in_a_busy;

    // the DMA beats are gathered into BRAM words; a beat is only accepted while a transfer is running
    wire [CORE_WIDTH-1:0]  in_a_word;
    wire                   in_a_word_valid;
    wire                   in_a_up_tready;
    wire                   in_a_word_ready = in_a_busy && (in_a_wr_count != '0);   // word taken (written) this cycle

    stream_upsizer #(
        .NARROW_W (DMA_WIDTH),
        .WIDE_W   (CORE_WIDTH)
    ) u_in_a_up (
        .clk      (clk),
        .rst_n    (rst_n),
        .s_tdata  (s_axis_a_tdata),
        .s_tvalid (s_axis_a_tvalid && in_a_busy),
        .s_tready (in_a_up_tready),
        .m_tdata  (in_a_word),
        .m_tvalid (in_a_word_valid),
        .m_tready (in_a_word_ready)
    );
    assign s_axis_a_tready = in_a_busy && in_a_up_tready;

    wire in_a_wr_en = in_a_word_valid && in_a_word_ready;
    wire [CORE_KEEP-1:0] in_a_wea_bytes = in_a_wr_en ? {CORE_KEEP{1'b1}} : {CORE_KEEP{1'b0}};

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            in_a_wr_addr    <= '0;
            in_a_wr_count   <= '0;
            in_a_busy       <= 1'b0;
            in_a_xfer_done  <= 1'b0;
        end else begin
            in_a_xfer_done <= 1'b0;

            if (!in_a_busy) begin
                if (in_a_xfer_start) begin
                    in_a_busy     <= 1'b1;
                    in_a_wr_addr  <= in_a_xfer_base;
                    in_a_wr_count <= in_a_xfer_len;
                end
            end else if (in_a_wr_en) begin
                in_a_wr_addr  <= in_a_wr_addr + 1'b1;
                in_a_wr_count <= in_a_wr_count - 1'b1;
                if (in_a_wr_count == {{(LEN_W-1){1'b0}}, 1'b1}) begin
                    in_a_busy       <= 1'b0;
                    in_a_xfer_done  <= 1'b1;
                end
            end
        end
    end

    blk_mem_gen_0 input_buffer_a (
        .clka  (clk),             // input logic clka
        .wea   (core_to_a ? core_wea       : in_a_wea_bytes),   // byte-write enable: DPU result or DMA word
        .addra (core_to_a ? core_out_addr  : in_a_wr_addr),
        .dina  (core_to_a ? core_out_data  : in_a_word),
        .clkb  (clk),          // input logic clkb
        .enb   (1'b1),         // input logic enb
        .addrb (core_in_a_addr), // input logic [9 : 0] addrb
        .doutb (core_in_a_data)  // output logic [CORE_WIDTH-1 : 0] doutb
    );

    // ===================== input_buffer_b: S_AXIS_B write side ==============
    // Same as input_buffer_a above, fed by the second read DMA.
    // Needs blk_mem_gen_2 generated with the same settings as blk_mem_gen_0.
    logic [ADDR_WIDTH-1:0] in_b_wr_addr;
    logic [LEN_W-1:0]      in_b_wr_count;
    logic                  in_b_busy;

    wire [CORE_WIDTH-1:0]  in_b_word;
    wire                   in_b_word_valid;
    wire                   in_b_up_tready;
    wire                   in_b_word_ready = in_b_busy && (in_b_wr_count != '0);

    stream_upsizer #(
        .NARROW_W (DMA_WIDTH),
        .WIDE_W   (CORE_WIDTH)
    ) u_in_b_up (
        .clk      (clk),
        .rst_n    (rst_n),
        .s_tdata  (s_axis_b_tdata),
        .s_tvalid (s_axis_b_tvalid && in_b_busy),
        .s_tready (in_b_up_tready),
        .m_tdata  (in_b_word),
        .m_tvalid (in_b_word_valid),
        .m_tready (in_b_word_ready)
    );
    assign s_axis_b_tready = in_b_busy && in_b_up_tready;

    wire in_b_wr_en = in_b_word_valid && in_b_word_ready;
    wire [CORE_KEEP-1:0] in_b_wea_bytes = in_b_wr_en ? {CORE_KEEP{1'b1}} : {CORE_KEEP{1'b0}};

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            in_b_wr_addr    <= '0;
            in_b_wr_count   <= '0;
            in_b_busy       <= 1'b0;
            in_b_xfer_done  <= 1'b0;
        end else begin
            in_b_xfer_done <= 1'b0;

            if (!in_b_busy) begin
                if (in_b_xfer_start) begin
                    in_b_busy       <= 1'b1;
                    in_b_wr_addr    <= in_b_xfer_base;
                    in_b_wr_count   <= in_b_xfer_len;
                end
            end else if (in_b_wr_en) begin
                in_b_wr_addr  <= in_b_wr_addr + 1'b1;
                in_b_wr_count <= in_b_wr_count - 1'b1;
                if (in_b_wr_count == {{(LEN_W-1){1'b0}}, 1'b1}) begin
                    in_b_busy       <= 1'b0;
                    in_b_xfer_done  <= 1'b1;
                end
            end
        end
    end

    // words written into each input buffer since its load was issued (the clear is the AGU's go_a / go_b).
    // Tile rows are packed from the descriptor's base, so words [base, base + loaded) are valid:
    // the DFU uses this to start a compute while the load is still streaming.
    always_ff @(posedge clk) begin
        if (!rst_n || in_a_clr)  in_a_loaded <= '0;
        else if (in_a_wr_en)     in_a_loaded <= in_a_loaded + 1'b1;

        if (!rst_n || in_b_clr)  in_b_loaded <= '0;
        else if (in_b_wr_en)     in_b_loaded <= in_b_loaded + 1'b1;
    end

    // blk_mem_gen_2 in this project was generated with "Use ENA Pin" for port A
    // (blk_mem_gen_0/1 use "Always Enabled"), so ena must be tied high here.
    // If the IP is regenerated with Always Enabled, remove the .ena line.
    blk_mem_gen_2 input_buffer_b (
        .clka  (clk),
        .ena   (1'b1),
        .wea   (core_to_b ? core_wea       : in_b_wea_bytes),
        .addra (core_to_b ? core_out_addr  : in_b_wr_addr),
        .dina  (core_to_b ? core_out_data  : in_b_word),
        .clkb  (clk),
        .enb   (1'b1),
        .addrb (core_in_b_addr),
        .doutb (core_in_b_data)
    );

    // ===================== output_buffer: read side -> FIFO -> beats ==========
    localparam OUT_FIFO_DEPTH = 4;
    localparam OUT_PTR_W      = 2;   // log2(OUT_FIFO_DEPTH)

    logic [ADDR_WIDTH-1:0] out_rd_addr;
    logic [LEN_W-1:0]      out_rd_count;   // words still to issue
    logic                  out_busy;       // transfer in progress (BRAM port B enabled)
    logic                  out_rd_valid_d; // doutb holds the word issued last cycle
    logic                  out_rd_last_d;  // ... and it is the last word of the transfer
    logic [CORE_WIDTH-1:0] out_rd_data;

    // the FIFO holds BRAM words; the stream_downsizer sends the head word as DMA beats and pops it with its last beat
    logic [CORE_WIDTH-1:0] ofifo_data [0:OUT_FIFO_DEPTH-1];
    logic                  ofifo_last [0:OUT_FIFO_DEPTH-1];
    logic [OUT_PTR_W-1:0]  ofifo_wptr, ofifo_rptr;
    logic [OUT_PTR_W:0]    ofifo_count;

    wire out_rd_issue = out_busy && ((ofifo_count + out_rd_valid_d) < OUT_FIFO_DEPTH);
    wire ofifo_push   = out_rd_valid_d;
    wire ofifo_valid  = (ofifo_count != 0);
    wire ofifo_pop;                         // the head word was sent (its last beat accepted)

    stream_downsizer #(
        .NARROW_W (DMA_WIDTH),
        .WIDE_W   (CORE_WIDTH)
    ) u_out_down (
        .clk      (clk),
        .rst_n    (rst_n),
        .s_tdata  (ofifo_data[ofifo_rptr]),
        .s_tlast  (ofifo_last[ofifo_rptr]),
        .s_tvalid (ofifo_valid),
        .s_tready (ofifo_pop),
        .m_tdata  (m_axis_tdata),
        .m_tlast  (m_axis_tlast),
        .m_tvalid (m_axis_tvalid),
        .m_tready (m_axis_tready)
    );
    assign m_axis_tkeep  = {KEEP_WIDTH{1'b1}};   // every beat is a full DMA_WIDTH word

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
                out_rd_last_d  <= (out_rd_count == {{(LEN_W-1){1'b0}}, 1'b1});
                if (out_rd_count == {{(LEN_W-1){1'b0}}, 1'b1})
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
                if (ofifo_last[ofifo_rptr]) out_xfer_done <= 1'b1;   // last beat of the last word accepted by the DMA
            end
            ofifo_count <= ofifo_count + ofifo_push - ofifo_pop;
        end
    end

    blk_mem_gen_1 output_buffer (
        .clka  (clk),            // input logic clka
        .wea   (core_out_we && (core_wr_pool == 2'b00)),   // a result written into an input buffer is not copied here
        .addra (core_out_addr),  // input logic [9 : 0] addra
        .dina  (core_out_data),  // input logic [CORE_WIDTH-1 : 0] dina
        .clkb  (clk),            // input logic clkb
        .enb   (out_busy),       // on for the whole transfer
        .addrb (out_rd_addr),    // input logic [9 : 0] addrb
        .doutb (out_rd_data)     // output logic [CORE_WIDTH-1 : 0] doutb
    );

endmodule
