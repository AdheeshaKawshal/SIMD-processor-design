`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// stream_downsizer: one wide word -> RATIO narrow AXI-Stream-style beats.
//
//   WIDE_W bits per input word, NARROW_W bits per output beat, RATIO = WIDE_W / NARROW_W beats per word.
//   Beat 0 is the lowest NARROW_W bits of the word, beat RATIO-1 the highest (the inverse of stream_upsizer).
//   m_tlast is s_tlast on the last beat of the word.
//
//   The word is not copied: like any AXI-Stream source it is held stable on s_tdata while s_tvalid && !s_tready,
//   and this module picks the beat with a counter. s_tready is given on the last beat only, so the source moves
//   on to the next word exactly when the whole word has been sent.
//   RATIO = 1: no conversion, plain wires.
//////////////////////////////////////////////////////////////////////////////////
module stream_downsizer #(
    parameter NARROW_W = 64,                 // output beat width
    parameter WIDE_W   = 256,                // input word width, a multiple of NARROW_W
    parameter RATIO    = WIDE_W / NARROW_W   // beats per word
)(
    input  logic                clk,
    input  logic                rst_n,

    input  logic [WIDE_W-1:0]   s_tdata,
    input  logic                s_tlast,     // last word of the transfer
    input  logic                s_tvalid,
    output logic                s_tready,

    output logic [NARROW_W-1:0] m_tdata,
    output logic                m_tlast,
    output logic                m_tvalid,
    input  logic                m_tready
);

    generate
        if (RATIO == 1) begin : g_pass
            assign m_tdata  = s_tdata;
            assign m_tlast  = s_tlast;
            assign m_tvalid = s_tvalid;
            assign s_tready = m_tready;
        end else begin : g_conv
            localparam BEAT_W = $clog2(RATIO);

            logic [BEAT_W-1:0] beat;         // beat of the current word being sent
            wire last_beat = (beat == RATIO - 1);

            assign m_tdata  = s_tdata[beat*NARROW_W +: NARROW_W];
            assign m_tlast  = s_tlast && last_beat;
            assign m_tvalid = s_tvalid;
            assign s_tready = m_tready && last_beat;

            always_ff @(posedge clk) begin
                if (!rst_n) begin
                    beat <= '0;
                end else if (s_tvalid && m_tready) begin
                    beat <= last_beat ? '0 : beat + 1'b1;
                end
            end
        end
    endgenerate

endmodule
