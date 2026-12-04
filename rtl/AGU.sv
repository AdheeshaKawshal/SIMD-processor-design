`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Module Name: AGU
//
// DMA issue engine + footprint unit around the descriptor table (desc_table). All three DMA channels
// are controlled from here, driven only by what the decoder executes (SET_* / VLOAD / VSTORE).
//
//  * 16 descriptors = vector / matrix registers (DESC_ID_W = 4), stored in desc_table. The program writes
//        SET_DDR_HI/LO  ddr_base   DRAM address of the first element
//        SET_SHAPE      rows, cols (16-bit elements; a row is padded to whole words of LANES elements)
//        SET_LBASE      lbase      BRAM word address where the data starts (manual placement);
//                                  it is an address only, the size comes from SET_SHAPE
//        SET_STRIDE     stride     DRAM row pitch in words (0 = rows are contiguous)
//    The hardware derives and keeps
//        words = rows * ceil(cols / LANES)   footprint in BRAM words
//    and the status bits { valid, pending, ready, busy, computing, shape_busy } (see desc_table).
//  * words is computed ONCE, when SET_SHAPE runs, by a shared shift-and-add unit
//    (no multiplier / DSP): one cycle per bit of `rows`. While it runs the descriptor is `shape_busy`;
//    an instruction that uses it waits.
//  * The pool is implied by the instruction that uses the descriptor:
//        VLOAD d,pool  -> pool A or B, from the instruction's pool field
//        VLOAD_PAIR    -> descriptor A goes to pool A, descriptor B to pool B
//        VSTORE        -> result pool (only a compute result, see the DFU)
//    and selects the DMA channel:
//        POOL_A      (00) -> channel A : read DMA 0 -> input_buffer A
//        POOL_B      (01) -> channel B : read DMA 1 -> input_buffer B
//        POOL_RESULT (10) -> channel S : output_buffer -> write DMA
//  * Placement is the programmer's: a descriptor occupies [lbase, lbase + words) of the buffer of its
//    pool. The hardware does not check that the region fits the buffer or that regions do not overlap:
//    the software has to place the data (and WAIT before a region is reused).
//  * Tiles: with a stride the descriptor is a tile of a bigger DRAM matrix. A load / store is then
//    sequenced row by row: one DMA transaction of cols_words words per tile row, the DRAM address
//    advancing by the pitch (an add, no multiply) and the BRAM address by cols_words, so the tile
//    is packed in the BRAM. Without a stride (0, or stride == cols_words, or a single row) the
//    whole footprint moves in one transaction. A row starts only when the previous one is complete.
//  * Issue engine: the decoder presents one request (VLOAD / VLOAD_PAIR / VSTORE)
//    and holds it until `issue_ack` (accepted this cycle) or `issue_fail`
//    (bad descriptor, zero size or bad stride). A request is accepted only when every
//    channel it needs is free; VLOAD_PAIR starts channel A and B in the same cycle.
//  * On accept, the descriptor's DRAM base, word count and BRAM base are latched per
//    channel, so the cfg masters see stable values during the transfer, and a one-cycle
//    start pulse is generated for the channel.
//  * The DFU reads srcA / srcB / dst through the look_* / l?_* ports and reports
//    compute start / done (dfu_go / dfu_done).
//////////////////////////////////////////////////////////////////////////////////
module AGU #(
    parameter ADDR_WIDTH     = 32,   // DRAM address width
    parameter DESC_ID_W      = 4,    // 16 descriptors (table index width; the instruction id field is wider, see the decoder)
    parameter MEM_ADDR_WIDTH = 10,   // input/output buffer depth = 2**MEM_ADDR_WIDTH words
    parameter WORDS_W        = MEM_ADDR_WIDTH + 1,  // a full-depth transfer needs one more bit
    parameter DATA_WIDTH     = 64,   // BRAM word width in bits
    parameter LANE_W         = 16,   // element width in bits
    parameter LANES          = DATA_WIDTH / LANE_W  // elements per word: rows are padded to whole words of LANES elements
)(
    input  logic                        clk,
    input  logic                        rst_n,

    // ---------------- descriptor config write (from decoder) ----------------
    input  logic                        cfg_we,
    input  logic [DESC_ID_W-1:0]        cfg_desc,
    input  logic [2:0]                  cfg_field,       // FIELD_*
    input  logic [15:0]                 cfg_value,       // SET_DDR_HI / SET_DDR_LO / SET_LBASE
    input  logic [1:0]                  cfg_dpool,       // SET_LBASE: destination pool of a compute result (00 output buffer, 01 A, 10 B)
    input  logic [10:0]                 cfg_rows,        // SET_SHAPE
    input  logic [10:0]                 cfg_cols,        // SET_SHAPE
    output logic                        cfg_busy,        // the footprint unit is running: SET_SHAPE must wait

    // ---------------- DMA issue request (from decoder) ----------------
    input  logic                        flags_clr,       // new program: clear pending/busy/ready/computing
    input  logic                        issue_req,       // held by the decoder until ack or fail
    input  logic [1:0]                  issue_kind,      // K_VLOAD / K_PAIR / K_VSTORE
    input  logic [DESC_ID_W-1:0]        issue_desc_a,    // VLOAD / VSTORE desc, or the pool-A desc of a pair
    input  logic [DESC_ID_W-1:0]        issue_desc_b,    // pool-B desc of a pair
    input  logic [1:0]                  issue_pool,      // VLOAD only: POOL_A or POOL_B
    output logic                        issue_ack,       // request accepted this cycle
    output logic                        issue_fail,      // descriptor or size error
    output logic [2:0]                  issue_fail_code, // ERR_DESC / ERR_BOUNDS
    input  logic [DESC_ID_W-1:0]        wait_desc,       // descriptor inspected by WAIT

    // ---------------- per-channel DMA parameters (latched at issue) ----------------
    output logic  [ADDR_WIDTH-1:0]       cha_ddr_base,    // channel A: Input A DMA
    output logic  [WORDS_W-1:0]          cha_words,
    output logic  [ADDR_WIDTH-1:0]       chb_ddr_base,    // channel B: Input B DMA
    output logic  [WORDS_W-1:0]          chb_words,
    output logic  [ADDR_WIDTH-1:0]       st_ddr_base,     // channel S: Output DMA
    output logic  [WORDS_W-1:0]          st_words,

    // ---------------- per-channel BRAM start address (latched at issue) ----------------
    output logic  [MEM_ADDR_WIDTH-1:0]   cha_base,        // first word in input_buffer A
    output logic  [MEM_ADDR_WIDTH-1:0]   chb_base,        // first word in input_buffer B
    output logic  [MEM_ADDR_WIDTH-1:0]   st_base,         // first word in output_buffer

    // ---------------- DFU (compute) side ----------------
    // lookup ports: the DFU reads srcA / srcB / dst descriptors by id
    input  logic [DESC_ID_W-1:0]         look_a,
    input  logic [DESC_ID_W-1:0]         look_b,
    input  logic [DESC_ID_W-1:0]         look_d,
    output logic                         la_valid,
    output logic                         la_ready,
    output logic                         la_pending,
    output logic                         la_sbusy,
    output logic                         la_computing,
    output logic [1:0]                   la_pool,
    output logic [MEM_ADDR_WIDTH-1:0]    la_base,
    output logic [10:0]                  la_rows,
    output logic [10:0]                  la_cols,
    output logic [WORDS_W-1:0]           la_words,
    output logic                         lb_valid,
    output logic                         lb_ready,
    output logic                         lb_pending,
    output logic                         lb_sbusy,
    output logic                         lb_computing,
    output logic [1:0]                   lb_pool,
    output logic [MEM_ADDR_WIDTH-1:0]    lb_base,
    output logic [10:0]                  lb_rows,
    output logic [10:0]                  lb_cols,
    output logic [WORDS_W-1:0]           lb_words,
    output logic                         ld_pending,
    output logic                         ld_busy,
    output logic                         ld_sbusy,
    output logic [15:0]                  ld_lbase,        // dst: where SET_LBASE put the result
    output logic [1:0]                   ld_dpool,        // dst: where a compute writes its result: 00 output buffer, 01 pool A, 10 pool B
    output logic [WORDS_W-1:0]           ld_words,        // dst: its footprint (matmul reads it after the sizing)
    // matmul: the DFU asks for dst's footprint (rows x ceil(cols / LANES)); the footprint unit computes it
    input  logic                         sz_go,
    input  logic [DESC_ID_W-1:0]         sz_dst,
    input  logic [10:0]                  sz_rows,
    input  logic [10:0]                  sz_cols,
    // compute accepted / finished (dst becomes "computing" / "ready")
    input  logic                         dfu_go,
    input  logic [DESC_ID_W-1:0]         dfu_go_dst,
    input  logic [10:0]                  dfu_go_rows,
    input  logic [10:0]                  dfu_go_cols,
    input  logic [WORDS_W-1:0]           dfu_go_words,
    input  logic [1:0]                   dfu_wr_pool,     // the running compute writes input buffer A (01) / B (10): no load into it meanwhile
    input  logic                         dfu_done,
    input  logic [DESC_ID_W-1:0]         dfu_done_dst,

    // ---------------- channel start pulses ----------------
    output logic                         cha_start,       // registered: start input buffer A + read DMA A
    output logic                         chb_start,       // registered: start input buffer B + read DMA B
    output logic                         st_go,           // combinational: output buffer starts draining
    output logic                         st_start,        // registered: start the write DMA

    // ---------------- completion / status ----------------
    input  logic                         in_a_done,       // input_buffer A completely filled
    input  logic                         in_b_done,       // input_buffer B completely filled
    input  logic                         dma_a_done,      // read DMA A config master finished (DMA idle again)
    input  logic                         dma_b_done,      // read DMA B config master finished
    input  logic                         wr_done,         // write DMA finished

    output logic                         cha_busy,        // a load into pool A is in flight (the DMA owns its write port)
    output logic                         chb_busy,        // a load into pool B is in flight
    output logic                         any_pending,     // a load is in flight (channel A or B)
    output logic                         any_busy,        // a store is in flight
    output logic                         wait_ready,
    output logic                         wait_pending,
    output logic                         wait_busy
);

    // cfg_field encoding, equal to opcode[2:0] of the SET_* instructions (keep in sync with decoder.sv)
    localparam [2:0] FIELD_SHAPE    = 3'd4;

    // issue_kind encoding (keep in sync with decoder.sv)
    localparam [1:0] K_VLOAD        = 2'd0;
    localparam [1:0] K_PAIR         = 2'd1;
    localparam [1:0] K_VSTORE       = 2'd2;

    // error codes (keep in sync with decoder.sv)
    localparam [2:0] ERR_DESC       = 3'd2;
    localparam [2:0] ERR_BOUNDS     = 3'd4;

    localparam [1:0] POOL_A         = 2'b00;
    localparam [1:0] POOL_B         = 2'b01;

    localparam LANES_LOG2 = $clog2(LANES);               // log2(elements per word)
    localparam BYTES_LOG2 = $clog2(DATA_WIDTH / 8);      // log2(bytes per word)

    // ------------------------------------------------------------------
    // Footprint unit: words = rows * ceil(cols / LANES), one shared shift-and-add engine
    //   for each set bit i of rows:  words += cw << i       (cw = words per row)
    // One cycle per bit of rows.
    // ------------------------------------------------------------------
    logic                  su_busy;
    logic [DESC_ID_W-1:0]  su_id;
    logic [10:0]           su_r;           // rows, shifted right each step
    logic [23:0]           su_cw;          // words per row, shifted left each step
    logic [23:0]           su_acc;

    wire [23:0] su_acc_n = su_acc + (su_r[0] ? su_cw : 24'd0);
    wire        su_last  = (su_r[10:1] == 10'd0);

    assign cfg_busy = su_busy;

    // ------------------------------------------------------------------
    // Descriptor table
    // ------------------------------------------------------------------
    // descriptors read by the issue engine (port A: VLOAD / VSTORE / pool-A descriptor of a pair, port B: pool-B of a pair)
    wire                        ia_valid, ia_ready, ia_sbusy, ia_computing, ia_res;
    wire [MEM_ADDR_WIDTH-1:0]   ia_base;
    wire [10:0]                 ia_rows, ia_cols;
    wire [WORDS_W-1:0]          ia_words;
    wire [15:0]                 ia_stride;
    wire [ADDR_WIDTH-1:0]       ia_ddr;
    wire                        ib_valid, ib_sbusy, ib_computing;
    wire [MEM_ADDR_WIDTH-1:0]   ib_base;
    wire [10:0]                 ib_rows, ib_cols;
    wire [WORDS_W-1:0]          ib_words;
    wire [15:0]                 ib_stride;
    wire [ADDR_WIDTH-1:0]       ib_ddr;

    // transfer finished: the last row of a load / store is done (the descriptor becomes ready / idle)
    logic  [DESC_ID_W-1:0] cha_desc, chb_desc, st_desc;   // descriptor each channel is working on
    logic  [10:0]          cha_rows_left, chb_rows_left, st_rows_left;
    logic                  cha_pending, chb_pending, st_busy;     // channel in flight
    wire                   fin_a = in_a_done && cha_pending && (cha_rows_left == 11'd1);
    wire                   fin_b = in_b_done && chb_pending && (chb_rows_left == 11'd1);
    wire                   fin_s = wr_done && st_busy && !(st_rows_left > 11'd1);

    wire                   go_a, go_b;

    // channel B takes desc_b for a pair, otherwise the single descriptor
    wire                   is_pair;
    wire [DESC_ID_W-1:0]   src_b = is_pair ? issue_desc_b : issue_desc_a;

    desc_table #(
        .ADDR_WIDTH     (ADDR_WIDTH),
        .DESC_ID_W      (DESC_ID_W),
        .MEM_ADDR_WIDTH (MEM_ADDR_WIDTH),
        .WORDS_W        (WORDS_W)
    ) u_desc_table (
        .clk            (clk),
        .rst_n          (rst_n),
        .flags_clr      (flags_clr),

        .cfg_we         (cfg_we),
        .cfg_desc       (cfg_desc),
        .cfg_field      (cfg_field),
        .cfg_value      (cfg_value),
        .cfg_dpool      (cfg_dpool),
        .cfg_rows       (cfg_rows),
        .cfg_cols       (cfg_cols),

        .sz_go          (sz_go),
        .sz_dst         (sz_dst),
        .sz_rows        (sz_rows),
        .sz_cols        (sz_cols),

        .fp_done        (su_busy && su_last),
        .fp_id          (su_id),
        .fp_words       (su_acc_n[WORDS_W-1:0]),

        .go_a           (go_a),
        .go_a_id        (issue_desc_a),
        .go_b           (go_b),
        .go_b_id        (src_b),
        .go_s           (st_go),
        .go_s_id        (issue_desc_a),

        .fin_a          (fin_a),
        .fin_a_id       (cha_desc),
        .fin_b          (fin_b),
        .fin_b_id       (chb_desc),
        .fin_s          (fin_s),
        .fin_s_id       (st_desc),

        .dfu_go         (dfu_go),
        .dfu_go_dst     (dfu_go_dst),
        .dfu_go_rows    (dfu_go_rows),
        .dfu_go_cols    (dfu_go_cols),
        .dfu_go_words   (dfu_go_words),
        .dfu_done       (dfu_done),
        .dfu_done_dst   (dfu_done_dst),

        .look_a         (look_a),
        .la_valid       (la_valid),
        .la_ready       (la_ready),
        .la_pending     (la_pending),
        .la_sbusy       (la_sbusy),
        .la_computing   (la_computing),
        .la_pool        (la_pool),
        .la_base        (la_base),
        .la_rows        (la_rows),
        .la_cols        (la_cols),
        .la_words       (la_words),

        .look_b         (look_b),
        .lb_valid       (lb_valid),
        .lb_ready       (lb_ready),
        .lb_pending     (lb_pending),
        .lb_sbusy       (lb_sbusy),
        .lb_computing   (lb_computing),
        .lb_pool        (lb_pool),
        .lb_base        (lb_base),
        .lb_rows        (lb_rows),
        .lb_cols        (lb_cols),
        .lb_words       (lb_words),

        .look_d         (look_d),
        .ld_pending     (ld_pending),
        .ld_busy        (ld_busy),
        .ld_sbusy       (ld_sbusy),
        .ld_lbase       (ld_lbase),
        .ld_dpool       (ld_dpool),
        .ld_words       (ld_words),

        .issue_desc_a   (issue_desc_a),
        .ia_valid       (ia_valid),
        .ia_ready       (ia_ready),
        .ia_sbusy       (ia_sbusy),
        .ia_computing   (ia_computing),
        .ia_res         (ia_res),
        .ia_base        (ia_base),
        .ia_rows        (ia_rows),
        .ia_cols        (ia_cols),
        .ia_words       (ia_words),
        .ia_stride      (ia_stride),
        .ia_ddr         (ia_ddr),

        .issue_desc_b   (issue_desc_b),
        .ib_valid       (ib_valid),
        .ib_sbusy       (ib_sbusy),
        .ib_computing   (ib_computing),
        .ib_base        (ib_base),
        .ib_rows        (ib_rows),
        .ib_cols        (ib_cols),
        .ib_words       (ib_words),
        .ib_stride      (ib_stride),
        .ib_ddr         (ib_ddr),

        .wait_desc      (wait_desc),
        .wait_ready     (wait_ready),
        .wait_pending   (wait_pending),
        .wait_busy      (wait_busy)
    );

    // ------------------------------------------------------------------
    // Issue engine: check the request, pick the channel(s)
    // ------------------------------------------------------------------
    // a load channel is free again only when the buffer is filled AND its DMA config master is
    // idle: a new start pulse while the master is still finishing would be lost
    logic  cha_buf_ok, cha_dma_ok, chb_buf_ok, chb_dma_ok;
    wire   cha_fin = cha_pending && (cha_buf_ok || in_a_done) && (cha_dma_ok || dma_a_done);
    wire   chb_fin = chb_pending && (chb_buf_ok || in_b_done) && (chb_dma_ok || dma_b_done);
    // tile sequencing per channel: rows still to transfer (1 for a contiguous transfer), words
    // per transaction and the DRAM pitch in bytes
    logic  [WORDS_W-1:0]   cha_row_words, chb_row_words, st_row_words;
    logic  [ADDR_WIDTH-1:0] cha_pitch, chb_pitch, st_pitch;

    wire        vld_a  = ia_valid;
    wire        vld_b  = ib_valid;

    // tile transfers: words per row, and whether the DRAM rows are apart (one transaction per row)
    function automatic logic [9:0] cw_of(input logic [10:0] cols);
        cw_of = ({1'b0, cols} + (LANES - 1)) >> LANES_LOG2;
    endfunction
    wire [9:0]  cw_a = cw_of(ia_cols);
    wire [9:0]  cw_b = cw_of(ib_cols);
    wire [15:0] stride_a = ia_stride;
    wire [15:0] stride_b = ib_stride;
    wire        strided_a = (ia_rows > 11'd1) && (stride_a != 16'd0) && (stride_a != {6'd0, cw_a});
    wire        strided_b = (ib_rows > 11'd1) && (stride_b != 16'd0) && (stride_b != {6'd0, cw_b});
    // rows of a tile must not overlap in DRAM: the pitch is at least one row
    wire        stride_ok_a = (ia_rows <= 11'd1) || (stride_a == 16'd0) || (stride_a >= {6'd0, cw_a});
    wire        stride_ok_b = (ib_rows <= 11'd1) || (stride_b == 16'd0) || (stride_b >= {6'd0, cw_b});

    // a transfer needs a footprint and a legal pitch
    wire        len_ok_a = (ia_words != '0) && stride_ok_a;
    wire        len_ok_b = (ib_words != '0) && stride_ok_b;

    assign is_pair = (issue_kind == K_PAIR);
    wire is_vstore = (issue_kind == K_VSTORE);
    wire is_vload  = !is_pair && !is_vstore;

    // a descriptor that still has its footprint under computation is not usable yet: wait
    wire shape_wait = ia_sbusy || (is_pair && ib_sbusy);

    logic req_valid;      // descriptor(s) configured and the pool legal for this request
    logic req_len_ok;     // footprint(s) not empty, pitch legal
    logic req_free;       // every channel the request needs is idle (and, for a store, the result is ready)

    // the running compute writes its result into input buffer A / B: the DMA of that buffer must not load meanwhile
    wire wr_a = (dfu_wr_pool == 2'b01);
    wire wr_b = (dfu_wr_pool == 2'b10);

    always_comb begin
        case (issue_kind)
            K_PAIR: begin
                req_valid  = vld_a && vld_b;
                req_len_ok = len_ok_a && len_ok_b;
                req_free   = !cha_pending && !chb_pending && !wr_a && !wr_b
                          && !ia_computing && !ib_computing;
            end
            K_VSTORE: begin
                // only a compute result can be stored: wait while it is still being produced
                req_valid  = vld_a && ia_res && (ia_ready || ia_computing);
                req_len_ok = len_ok_a;
                req_free   = ia_ready && !st_busy;
            end
            default: begin   // K_VLOAD: the pool field decides channel A or B
                req_valid  = vld_a && ((issue_pool == POOL_A) || (issue_pool == POOL_B));
                req_len_ok = len_ok_a;
                req_free   = !ia_computing
                          && ((issue_pool == POOL_A) ? (!cha_pending && !wr_a)
                                                     : (!chb_pending && !wr_b));
            end
        endcase
    end

    assign issue_fail      = issue_req && !shape_wait && (!req_valid || !req_len_ok);
    assign issue_fail_code = !req_valid ? ERR_DESC : ERR_BOUNDS;
    assign issue_ack       = issue_req && !shape_wait && req_valid && req_len_ok && req_free;

    assign go_a = issue_ack && (is_pair || (is_vload && issue_pool == POOL_A));
    assign go_b = issue_ack && (is_pair || (is_vload && issue_pool == POOL_B));
    assign st_go = issue_ack && is_vstore;

    // channel B takes desc_b for a pair, otherwise the single descriptor
    wire [ADDR_WIDTH-1:0]       ddr_src_b     = is_pair ? ib_ddr    : ia_ddr;
    wire [10:0]                 rows_src_b    = is_pair ? ib_rows   : ia_rows;
    wire [WORDS_W-1:0]          words_src_b   = is_pair ? ib_words  : ia_words;
    wire [MEM_ADDR_WIDTH-1:0]   base_src_b    = is_pair ? ib_base   : ia_base;
    wire                        strided_src_b = is_pair ? strided_b : strided_a;
    wire [9:0]                  cw_src_b      = is_pair ? cw_b      : cw_a;
    wire [15:0]                 stride_src_b  = is_pair ? stride_b  : stride_a;

    assign cha_busy     = cha_pending;
    assign chb_busy     = chb_pending;
    assign any_pending  = cha_pending || chb_pending;
    assign any_busy     = st_busy;

    // ------------------------------------------------------------------
    // Footprint unit + channel state
    // ------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            su_busy      <= 1'b0;
            su_id        <= '0;
            su_r         <= '0;
            su_cw        <= '0;
            su_acc       <= '0;
            cha_pending  <= 1'b0;
            chb_pending  <= 1'b0;
            cha_buf_ok   <= 1'b0;
            cha_dma_ok   <= 1'b0;
            chb_buf_ok   <= 1'b0;
            chb_dma_ok   <= 1'b0;
            st_busy      <= 1'b0;
            cha_rows_left <= '0;
            chb_rows_left <= '0;
            st_rows_left  <= '0;
            cha_row_words <= '0;
            chb_row_words <= '0;
            st_row_words  <= '0;
            cha_pitch     <= '0;
            chb_pitch     <= '0;
            st_pitch      <= '0;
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
            cha_start <= go_a || (cha_fin && cha_rows_left > 11'd1);
            chb_start <= go_b || (chb_fin && chb_rows_left > 11'd1);
            st_start  <= st_go || (wr_done && st_busy && st_rows_left > 11'd1);

            // ---- footprint unit start: SET_SHAPE, or the matmul sizing of the DFU ----
            if (cfg_we && cfg_field == FIELD_SHAPE) begin
                // the decoder only issues SET_SHAPE while the footprint unit is idle
                su_busy <= 1'b1;
                su_id   <= cfg_desc;
                su_r    <= cfg_rows;
                su_cw   <= ({13'd0, cfg_cols} + (LANES - 1)) >> LANES_LOG2;    // words per row
                su_acc  <= '0;
            end
            if (sz_go) begin
                su_busy <= 1'b1;
                su_id   <= sz_dst;
                su_r    <= sz_rows;
                su_cw   <= ({13'd0, sz_cols} + (LANES - 1)) >> LANES_LOG2;
                su_acc  <= '0;
            end

            // ---- footprint unit: one bit of rows per cycle (the table takes the result in the last step) ----
            if (su_busy) begin
                if (su_last) begin
                    su_busy <= 1'b0;
                end else begin
                    su_acc <= su_acc_n;
                    su_r   <= su_r >> 1;
                    su_cw  <= su_cw << 1;
                end
            end

            // ---- completion (a channel only completes what it issued) ----
            // the descriptor is ready as soon as its data is in the buffer (desc_table, fin_*); the channel
            // itself stays busy until the DMA config master is idle as well
            if (in_a_done && cha_pending)
                cha_buf_ok <= 1'b1;
            if (in_b_done && chb_pending)
                chb_buf_ok <= 1'b1;
            if (dma_a_done && cha_pending) cha_dma_ok <= 1'b1;
            if (dma_b_done && chb_pending) chb_dma_ok <= 1'b1;
            if (cha_fin) begin
                cha_buf_ok  <= 1'b0;
                cha_dma_ok  <= 1'b0;
                if (cha_rows_left > 11'd1) begin           // next tile row: DRAM +pitch, BRAM +row
                    cha_rows_left <= cha_rows_left - 11'd1;
                    cha_ddr_base  <= cha_ddr_base + cha_pitch;
                    cha_base      <= cha_base + cha_row_words[MEM_ADDR_WIDTH-1:0];
                end else begin
                    cha_pending <= 1'b0;
                end
            end
            if (chb_fin) begin
                chb_buf_ok  <= 1'b0;
                chb_dma_ok  <= 1'b0;
                if (chb_rows_left > 11'd1) begin
                    chb_rows_left <= chb_rows_left - 11'd1;
                    chb_ddr_base  <= chb_ddr_base + chb_pitch;
                    chb_base      <= chb_base + chb_row_words[MEM_ADDR_WIDTH-1:0];
                end else begin
                    chb_pending <= 1'b0;
                end
            end
            if (wr_done && st_busy) begin
                if (st_rows_left > 11'd1) begin            // next tile row
                    st_rows_left <= st_rows_left - 11'd1;
                    st_ddr_base  <= st_ddr_base + st_pitch;
                    st_base      <= st_base + st_row_words[MEM_ADDR_WIDTH-1:0];
                end else begin
                    st_busy      <= 1'b0;
                end
            end

            // ---- issue: latch what each started channel needs ----
            if (go_a) begin
                cha_pending                   <= 1'b1;
                cha_desc                      <= issue_desc_a;
                cha_ddr_base                  <= ia_ddr;
                cha_rows_left                 <= strided_a ? ia_rows : 11'd1;
                cha_row_words                 <= strided_a ? {{(WORDS_W-10){1'b0}}, cw_a} : ia_words;
                cha_words                     <= strided_a ? {{(WORDS_W-10){1'b0}}, cw_a} : ia_words;
                cha_pitch                     <= {{(ADDR_WIDTH-16-BYTES_LOG2){1'b0}}, stride_a, {BYTES_LOG2{1'b0}}};
                cha_base                      <= ia_base;
            end
            if (go_b) begin
                chb_pending                   <= 1'b1;
                chb_desc                      <= src_b;
                chb_ddr_base                  <= ddr_src_b;
                chb_rows_left                 <= strided_src_b ? rows_src_b : 11'd1;
                chb_row_words                 <= strided_src_b ? {{(WORDS_W-10){1'b0}}, cw_src_b} : words_src_b;
                chb_words                     <= strided_src_b ? {{(WORDS_W-10){1'b0}}, cw_src_b} : words_src_b;
                chb_pitch                     <= {{(ADDR_WIDTH-16-BYTES_LOG2){1'b0}}, stride_src_b, {BYTES_LOG2{1'b0}}};
                chb_base                      <= base_src_b;
            end
            if (st_go) begin
                st_busy                       <= 1'b1;
                st_desc                       <= issue_desc_a;
                st_ddr_base                   <= ia_ddr;
                st_rows_left                  <= strided_a ? ia_rows : 11'd1;
                st_row_words                  <= strided_a ? {{(WORDS_W-10){1'b0}}, cw_a} : ia_words;
                st_words                      <= strided_a ? {{(WORDS_W-10){1'b0}}, cw_a} : ia_words;
                st_pitch                      <= {{(ADDR_WIDTH-16-BYTES_LOG2){1'b0}}, stride_a, {BYTES_LOG2{1'b0}}};
                st_base                       <= ia_base;
            end

            // ---- new program: forget any in-flight state from an aborted run ----
            if (flags_clr) begin
                cha_pending    <= 1'b0;
                chb_pending    <= 1'b0;
                cha_buf_ok     <= 1'b0;
                cha_dma_ok     <= 1'b0;
                chb_buf_ok     <= 1'b0;
                chb_dma_ok     <= 1'b0;
                cha_rows_left  <= '0;
                chb_rows_left  <= '0;
                st_rows_left   <= '0;
                st_busy        <= 1'b0;
            end
        end
    end

endmodule
