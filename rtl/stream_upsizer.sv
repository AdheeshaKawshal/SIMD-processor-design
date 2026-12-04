`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// stream_upsizer: narrow AXI-Stream-style beats -> one wide word.
//
//   NARROW_W bits per input beat, WIDE_W bits per output word, RATIO = WIDE_W / NARROW_W beats per word.
//   Beat 0 goes to the lowest NARROW_W bits of the word (little endian, like the DMA / BRAM byte order), beat
//   RATIO-1 to the highest. tkeep / tlast are not carried: every word is made of RATIO full beats, the caller
//   counts words.
//
//   Two states:
//     S_FILL  collecting beats, s_tready = 1; the beat that completes the word moves to S_FULL
//     S_FULL  the finished word is on m_tdata with m_tvalid = 1; s_tready = m_tready, so when the word is taken
//             the first beat of the next word can be accepted in that same cycle (no bubble between words)
//   RATIO = 1: no conversion, the beat is the word (plain wires).
//////////////////////////////////////////////////////////////////////////////////
module stream_upsizer #(
    parameter NARROW_W = 64,                 // input beat width
    parameter WIDE_W   = 256,                // output word width, a multiple of NARROW_W
    parameter RATIO    = WIDE_W / NARROW_W   // beats per word
)(
    input  logic                clk,
    input  logic                rst_n,

    input  logic [NARROW_W-1:0] s_tdata,
    input  logic                s_tvalid,
    output logic                s_tready,

    output logic [WIDE_W-1:0]   m_tdata,
    output logic                m_tvalid,
    input  logic                m_tready
);

    generate
        if (RATIO == 1) begin : g_pass
            assign m_tdata  = s_tdata;
            assign m_tvalid = s_tvalid;
            assign s_tready = m_tready;
        end else begin : g_conv
            localparam BEAT_W = $clog2(RATIO);

            typedef enum logic {S_FILL = 1'b0, S_FULL = 1'b1} state_t;
            state_t state;

            logic [WIDE_W-1:0]  word_q;      // the word being collected / the finished word
            logic [BEAT_W-1:0]  beat;        // slot of the next beat

            wire accept   = s_tvalid && s_tready;
            wire last_beat = (beat == RATIO - 1);

            assign m_tdata  = word_q;
            assign m_tvalid = (state == S_FULL);
            assign s_tready = (state == S_FILL) || m_tready;

            always_ff @(posedge clk) begin
                if (!rst_n) begin
                    state  <= S_FILL;
                    beat   <= '0;
                    word_q <= '0;
                end else begin
                    if (accept)
                        word_q[beat*NARROW_W +: NARROW_W] <= s_tdata;

                    case (state)
                        S_FILL: begin
                            if (accept) begin
                                if (last_beat) begin
                                    beat  <= '0;
                                    state <= S_FULL;
                                end else begin
                                    beat  <= beat + 1'b1;
                                end
                            end
                        end
                        S_FULL: begin
                            if (m_tready) begin
                                // word taken; a beat accepted now is beat 0 of the next word (RATIO > 1, so it
                                // cannot complete a word)
                                state <= S_FILL;
                                if (accept) beat <= beat + 1'b1;
                            end
                        end
                    endcase
                end
            end
        end
    endgenerate

endmodule
