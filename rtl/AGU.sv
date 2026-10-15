`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Module Name: AGU
//
// Descriptor table + DMA issue engine. All three DMA channels are controlled
// from here, driven only by what the decoder executes (SET_* / VLOAD / VSTORE).
//
//  * 16 descriptors. The decoder writes { ddr_base, rows, length } (SET_* instructions);
//    the AGU fills in { pool, local_base } when a transfer is issued:
//        { pool, local_base, ddr_base, rows, length } + { valid, pending, ready, busy }
//  * The pool is implied by the instruction that uses the descriptor:
//        VLOAD d,pool  -> pool A or B, from the instruction's pool field
//        VLOAD_PAIR    -> descriptor A goes to pool A, descriptor B to pool B
//        VSTORE        -> result pool
//    and selects the DMA channel:
//        POOL_A      (00) -> channel A : read DMA 0 -> input_buffer A
//        POOL_B      (01) -> channel B : read DMA 1 -> input_buffer B
//        POOL_RESULT (10) -> channel S : output_buffer -> write DMA
//  * The descriptor id is the vector register name: each pool is split into
//    SLOT_WORDS-word slots and local_base = slot(id) * SLOT_WORDS, with
//    slot(id) = id[1:0]. A vector therefore holds at most SLOT_WORDS words.
//    The result of a compute is placed at `res_base` (see SIMD_wrapper.sv).
//  * Issue engine: the decoder presents one request (VLOAD / VLOAD_PAIR / VSTORE)
//    and holds it until `issue_ack` (accepted this cycle) or `issue_fail`
//    (bad descriptor or transfer size). A request is accepted only when every
//    channel it needs is free; VLOAD_PAIR starts channel A and B in the same cycle.
//  * On accept, the descriptor's DRAM base and word count (rows * length) are
//    latched per channel, so the cfg masters see stable values during the
//    transfer, and a one-cycle start pulse is generated for the channel.
//  * Hardware-maintained status bits per descriptor:
//        valid    set by SET_SHAPE
//        pending  a load is in flight    (set at issue, cleared at in_*_done)
//        ready    the load has completed (set at in_*_done, cleared on re-config / new load)
//        busy     a store is in flight   (set at issue, cleared at wr_done)
//    plus one global `result_dirty` (compute finished, result not stored yet).
//////////////////////////////////////////////////////////////////////////////////
module AGU #(
    parameter ADDR_WIDTH     = 32,   // DRAM address width
    parameter DESC_ID_W      = 4,    // 16 descriptors
    parameter MEM_ADDR_WIDTH = 10    // input/output buffer depth = 2**MEM_ADDR_WIDTH words
)(
    input  logic                        clk,
    input  logic                        rst_n,

    // ---------------- descriptor config write (from decoder) ----------------
    input  logic                        cfg_we,
    input  logic [DESC_ID_W-1:0]         cfg_desc,
    input  logic [2:0]                   cfg_field,       // FIELD_*
    input  logic [15:0]                  cfg_value,       // FIELD_DDR_HI / FIELD_DDR_LO
    input  logic [10:0]                  cfg_rows,        // FIELD_SHAPE
    input  logic [10:0]                  cfg_length,      // FIELD_SHAPE

    // ---------------- DMA issue request (from decoder) ----------------
    input  logic                        flags_clr,       // new program: clear pending/busy/ready/dirty
    input  logic                        issue_req,       // held by the decoder until ack or fail
    input  logic [1:0]                   issue_kind,      // K_VLOAD / K_PAIR / K_VSTORE
    input  logic [DESC_ID_W-1:0]         issue_desc_a,    // VLOAD / VSTORE desc, or the pool-A desc of a pair
    input  logic [DESC_ID_W-1:0]         issue_desc_b,    // pool-B desc of a pair
    input  logic [1:0]                   issue_pool,      // VLOAD only: POOL_A or POOL_B
    output logic                        issue_ack,       // request accepted this cycle
    output logic                        issue_fail,      // descriptor or size error
    output logic [2:0]                   issue_fail_code, // ERR_DESC / ERR_BOUNDS
    input  logic [DESC_ID_W-1:0]         wait_desc,       // descriptor inspected by WAIT

    // ---------------- per-channel DMA parameters (latched at issue) ----------------
    output logic  [ADDR_WIDTH-1:0]        cha_ddr_base,    // channel A: Input A DMA
    output logic  [MEM_ADDR_WIDTH-1:0]    cha_words,
    output logic  [ADDR_WIDTH-1:0]        chb_ddr_base,    // channel B: Input B DMA
    output logic  [MEM_ADDR_WIDTH-1:0]    chb_words,
    output logic  [ADDR_WIDTH-1:0]        st_ddr_base,     // channel S: Output DMA
    output logic  [MEM_ADDR_WIDTH-1:0]    st_words,

    // ---------------- per-channel BRAM start address (latched at issue) ----------------
    output logic  [MEM_ADDR_WIDTH-1:0]    cha_base,        // first word in input_buffer A
    output logic  [MEM_ADDR_WIDTH-1:0]    chb_base,        // first word in input_buffer B
    output logic  [MEM_ADDR_WIDTH-1:0]    st_base,         // first word in output_buffer
    input  logic  [MEM_ADDR_WIDTH-1:0]    res_base,        // where the last compute put its result

    // ---------------- channel start pulses ----------------
    output logic                        cha_start,       // registered: start input buffer A + read DMA A
    output logic                        chb_start,       // registered: start input buffer B + read DMA B
    output logic                        st_go,           // combinational: output buffer starts draining
    output logic                        st_start,        // registered: start the write DMA

    // ---------------- completion / status ----------------
    input  logic                        in_a_done,       // input_buffer A completely filled
    input  logic                        in_b_done,       // input_buffer B completely filled
    input  logic                        wr_done,         // write DMA finished
    input  logic                        compute_done,    // DPU finished, result is in the output buffer

    output logic                        any_pending,     // a load is in flight (channel A or B)
    output logic                        any_busy,        // a store is in flight
    output logic                        wait_ready,
    output logic                        wait_pending,
    output logic                        wait_busy
);

    // cfg_field encoding, equal to opcode[2:0] of the SET_* instructions (keep in sync with decoder.sv)
    localparam [2:0] FIELD_DDR_HI  = 3'd0;
    localparam [2:0] FIELD_DDR_LO  = 3'd1;
    localparam [2:0] FIELD_SHAPE   = 3'd4;

    // issue_kind encoding (keep in sync with decoder.sv)
    localparam [1:0] K_VLOAD  = 2'd0;
    localparam [1:0] K_PAIR   = 2'd1;
    localparam [1:0] K_VSTORE = 2'd2;

    // error codes (keep in sync with decoder.sv)
    localparam [2:0] ERR_DESC   = 3'd2;
    localparam [2:0] ERR_BOUNDS = 3'd4;

    localparam [1:0] POOL_A      = 2'b00;
    localparam [1:0] POOL_B      = 2'b01;
    localparam [1:0] POOL_RESULT = 2'b10;

    localparam NUM_DESC = 1 << DESC_ID_W;

    // each pool is split into 4 slots; the descriptor id picks the slot
    localparam SLOT_W     = MEM_ADDR_WIDTH - 2;
    localparam [31:0] SLOT_WORDS = 32'd1 << SLOT_W;

    function automatic logic [MEM_ADDR_WIDTH-1:0] slot_base(input logic [DESC_ID_W-1:0] id);
        slot_base = {id[1:0], {SLOT_W{1'b0}}};
    endfunction

    // ------------------------------------------------------------------
    // Descriptor table
    // ------------------------------------------------------------------
    logic [ADDR_WIDTH-1:0] desc_ddr_base   [0:NUM_DESC-1];
    logic [MEM_ADDR_WIDTH-1:0] desc_local_base [0:NUM_DESC-1];   // written at issue
    logic [1:0]            desc_pool       [0:NUM_DESC-1];       // written at issue
    logic [10:0]           desc_rows       [0:NUM_DESC-1];
    logic [10:0]           desc_length     [0:NUM_DESC-1];

    logic [NUM_DESC-1:0]   desc_valid, desc_pending, desc_ready, desc_busy;

    // ------------------------------------------------------------------
    // Issue engine: check the request, pick the channel(s)
    // ------------------------------------------------------------------
    logic  cha_pending, chb_pending, st_busy;     // channel in flight
    logic  result_dirty;                          // compute done, result not stored yet
    logic  [DESC_ID_W-1:0] cha_desc, chb_desc, st_desc;   // descriptor each channel is working on

    wire        vld_a  = desc_valid[issue_desc_a];
    wire        vld_b  = desc_valid[issue_desc_b];

    wire [31:0] words_a_full = desc_rows[issue_desc_a] * desc_length[issue_desc_a];
    wire [31:0] words_b_full = desc_rows[issue_desc_b] * desc_length[issue_desc_b];
    wire        len_ok_a = (words_a_full != 0) && (words_a_full <= SLOT_WORDS);   // must fit one slot
    wire        len_ok_b = (words_b_full != 0) && (words_b_full <= SLOT_WORDS);

    wire is_pair   = (issue_kind == K_PAIR);
    wire is_vstore = (issue_kind == K_VSTORE);
    wire is_vload  = !is_pair && !is_vstore;

    logic req_valid;      // descriptor(s) configured and the pool legal for this request
    logic req_len_ok;     // transfer size(s) within the buffer
    logic req_free;       // every channel the request needs is idle (and, for a store, a result exists)
    always_comb begin
        case (issue_kind)
            K_PAIR: begin
                req_valid  = vld_a && vld_b;
                req_len_ok = len_ok_a && len_ok_b;
                req_free   = !cha_pending && !chb_pending;
            end
            K_VSTORE: begin
                req_valid  = vld_a;
                req_len_ok = len_ok_a;
                req_free   = result_dirty && !st_busy;
            end
            default: begin   // K_VLOAD: the pool field decides channel A or B
                req_valid  = vld_a && ((issue_pool == POOL_A) || (issue_pool == POOL_B));
                req_len_ok = len_ok_a;
                req_free   = (issue_pool == POOL_A) ? !cha_pending : !chb_pending;
            end
        endcase
    end

    assign issue_fail      = issue_req && (!req_valid || !req_len_ok);
    assign issue_fail_code = !req_valid ? ERR_DESC : ERR_BOUNDS;
    assign issue_ack       = issue_req && req_valid && req_len_ok && req_free;

    wire go_a = issue_ack && (is_pair || (is_vload && issue_pool == POOL_A));
    wire go_b = issue_ack && (is_pair || (is_vload && issue_pool == POOL_B));
    assign st_go = issue_ack && is_vstore;

    // channel B takes desc_b for a pair, otherwise the single descriptor
    wire [DESC_ID_W-1:0] src_b       = is_pair ? issue_desc_b : issue_desc_a;
    wire [31:0]          words_b_src = is_pair ? words_b_full : words_a_full;

    assign any_pending  = cha_pending || chb_pending;
    assign any_busy     = st_busy;
    assign wait_ready   = desc_ready[wait_desc];
    assign wait_pending = desc_pending[wait_desc];
    assign wait_busy    = desc_busy[wait_desc];

    // ------------------------------------------------------------------
    // Descriptor table + channel state
    // ------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            for (int d = 0; d < NUM_DESC; d = d + 1) begin
                desc_ddr_base[d]   <= '0;
                desc_local_base[d] <= '0;
                desc_pool[d]       <= POOL_A;
                desc_rows[d]       <= 11'd1;      // a plain vector has 1 row
                desc_length[d]     <= '0;
            end
            desc_valid   <= '0;
            desc_pending <= '0;
            desc_ready   <= '0;
            desc_busy    <= '0;
            result_dirty <= 1'b0;
            cha_pending  <= 1'b0;
            chb_pending  <= 1'b0;
            st_busy      <= 1'b0;
            cha_desc     <= '0;
            chb_desc     <= '0;
            st_desc      <= '0;
            cha_ddr_base <= '0;
            cha_words    <= '0;
            chb_ddr_base <= '0;
            chb_words    <= '0;
            st_ddr_base  <= '0;
            st_words     <= '0;
            cha_base     <= '0;
            chb_base     <= '0;
            st_base      <= '0;
            cha_start    <= 1'b0;
            chb_start    <= 1'b0;
            st_start     <= 1'b0;
        end else begin
            // start pulses reach the DMA cfg masters one cycle after issue, when
            // the latched address / length below are visible
            cha_start <= go_a;
            chb_start <= go_b;
            st_start  <= st_go;

            // ---- SET_* writes ----
            if (cfg_we) begin
                case (cfg_field)
                    FIELD_DDR_HI:  desc_ddr_base[cfg_desc][ADDR_WIDTH-1:16] <= cfg_value;
                    FIELD_DDR_LO:  desc_ddr_base[cfg_desc][15:0]            <= cfg_value;
                    FIELD_SHAPE: begin
                        desc_rows[cfg_desc]   <= cfg_rows;
                        desc_length[cfg_desc] <= cfg_length;
                        desc_valid[cfg_desc]  <= 1'b1;
                    end
                    default: ;
                endcase
                desc_ready[cfg_desc] <= 1'b0;     // re-configured: old data no longer matches
            end

            // ---- completion (a channel only completes what it issued) ----
            if (in_a_done && cha_pending) begin
                cha_pending               <= 1'b0;
                desc_pending[cha_desc]    <= 1'b0;
                desc_ready[cha_desc]      <= 1'b1;
            end
            if (in_b_done && chb_pending) begin
                chb_pending               <= 1'b0;
                desc_pending[chb_desc]    <= 1'b0;
                desc_ready[chb_desc]      <= 1'b1;
            end
            if (wr_done && st_busy) begin
                st_busy                   <= 1'b0;
                desc_busy[st_desc]        <= 1'b0;
            end

            // ---- issue: latch what each started channel needs ----
            if (go_a) begin
                cha_pending                   <= 1'b1;
                cha_desc                      <= issue_desc_a;
                cha_ddr_base                  <= desc_ddr_base[issue_desc_a];
                cha_words                     <= words_a_full[MEM_ADDR_WIDTH-1:0];
                cha_base                      <= slot_base(issue_desc_a);
                desc_pool[issue_desc_a]       <= POOL_A;
                desc_local_base[issue_desc_a] <= slot_base(issue_desc_a);
                desc_pending[issue_desc_a]    <= 1'b1;
                desc_ready[issue_desc_a]      <= 1'b0;
            end
            if (go_b) begin
                chb_pending                   <= 1'b1;
                chb_desc                      <= src_b;
                chb_ddr_base                  <= desc_ddr_base[src_b];
                chb_words                     <= words_b_src[MEM_ADDR_WIDTH-1:0];
                chb_base                      <= slot_base(src_b);
                desc_pool[src_b]              <= POOL_B;
                desc_local_base[src_b]        <= slot_base(src_b);
                desc_pending[src_b]           <= 1'b1;
                desc_ready[src_b]             <= 1'b0;
            end
            if (st_go) begin
                st_busy                       <= 1'b1;
                st_desc                       <= issue_desc_a;
                st_ddr_base                   <= desc_ddr_base[issue_desc_a];
                st_words                      <= words_a_full[MEM_ADDR_WIDTH-1:0];
                st_base                       <= res_base;
                desc_pool[issue_desc_a]       <= POOL_RESULT;
                desc_local_base[issue_desc_a] <= res_base;
                desc_busy[issue_desc_a]       <= 1'b1;
            end

            // ---- result flag: set by compute, consumed by VSTORE ----
            if (compute_done) result_dirty <= 1'b1;
            if (st_go)        result_dirty <= 1'b0;

            // ---- new program: forget any in-flight state from an aborted run ----
            if (flags_clr) begin
                desc_pending <= '0;
                desc_ready   <= '0;
                desc_busy    <= '0;
                cha_pending  <= 1'b0;
                chb_pending  <= 1'b0;
                st_busy      <= 1'b0;
                result_dirty <= 1'b0;
            end
        end
    end

endmodule
