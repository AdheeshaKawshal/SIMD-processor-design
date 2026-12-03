`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Module Name: AGU
//
// Descriptor table + DMA issue engine. All three DMA channels are controlled
// from here, driven only by what the decoder executes (SET_* / VLOAD / VSTORE).
//
//  * 16 descriptors = vector / matrix registers (DESC_ID_W = 4). The program writes
//        SET_DDR_HI/LO  ddr_base   DRAM address of the first element
//        SET_SHAPE      rows, cols (16-bit elements; a row is padded to whole 64-bit words)
//        SET_LBASE      lbase      BRAM word address where the data starts (manual placement);
//                                  it is an address only, the size comes from SET_SHAPE
//        SET_STRIDE     stride     DRAM row pitch in 64-bit words (0 = rows are contiguous)
//    The hardware derives and keeps
//        words = rows * ceil(cols / 4)   footprint in BRAM words
//    and the status bits { valid, pending, ready, busy, computing, shape_busy }.
//  * words is computed ONCE, when SET_SHAPE runs, by a shared shift-and-add unit
//    (no multiplier / DSP): one cycle per bit of `rows`, and it stops early as soon as
//    the total exceeds the buffer depth (the descriptor is then flagged out-of-bounds).
//    While it runs the descriptor is `shape_busy`; an instruction that uses it waits.
//  * The pool is implied by the instruction that uses the descriptor:
//        VLOAD d,pool  -> pool A or B, from the instruction's pool field
//        VLOAD_PAIR    -> descriptor A goes to pool A, descriptor B to pool B
//        VSTORE        -> result pool (only a compute result, see the DFU)
//    and selects the DMA channel:
//        POOL_A      (00) -> channel A : read DMA 0 -> input_buffer A
//        POOL_B      (01) -> channel B : read DMA 1 -> input_buffer B
//        POOL_RESULT (10) -> channel S : output_buffer -> write DMA
//  * Placement is the programmer's: a descriptor occupies [lbase, lbase + words) of the
//    buffer of its pool. The AGU only checks lbase + words <= buffer depth, and holds a
//    request back while its region overlaps what the running compute (or a running store)
//    is using. Overlap between two idle descriptors is allowed on purpose (buffer reuse).
//  * Tiles: with a stride the descriptor is a tile of a bigger DRAM matrix. A load / store is then
//    sequenced row by row: one DMA transaction of cols_words words per tile row, the DRAM address
//    advancing by the pitch (an add, no multiply) and the BRAM address by cols_words, so the tile
//    is packed in the BRAM. Without a stride (0, or stride == cols_words, or a single row) the
//    whole footprint moves in one transaction. A row starts only when the previous one is complete.
//  * Issue engine: the decoder presents one request (VLOAD / VLOAD_PAIR / VSTORE)
//    and holds it until `issue_ack` (accepted this cycle) or `issue_fail`
//    (bad descriptor or transfer size). A request is accepted only when every
//    channel it needs is free; VLOAD_PAIR starts channel A and B in the same cycle.
//  * On accept, the descriptor's DRAM base, word count and BRAM base are latched per
//    channel, so the cfg masters see stable values during the transfer, and a one-cycle
//    start pulse is generated for the channel.
//  * Hardware-maintained status bits per descriptor:
//        valid    set by SET_SHAPE
//        pending  a load is in flight    (set at issue, cleared at in_*_done)
//        ready    the data is in the BRAM (set at in_*_done / compute done, cleared on re-config / new load)
//        busy     a store is in flight   (set at issue, cleared at wr_done)
//        computing the DFU is producing this descriptor (set at compute start, cleared at done)
//  * The DFU reads srcA / srcB / dst through the look_* / l?_* ports and reports
//    compute start / done (dfu_go / dfu_done).
//////////////////////////////////////////////////////////////////////////////////
module AGU #(
    parameter ADDR_WIDTH     = 32,   // DRAM address width
    parameter DESC_ID_W      = 4,    // 16 descriptors (table index width; the instruction id field is wider, see the decoder)
    parameter MEM_ADDR_WIDTH = 10,   // input/output buffer depth = 2**MEM_ADDR_WIDTH words
    parameter WORDS_W        = MEM_ADDR_WIDTH + 1,  // a full-depth transfer needs one more bit
    parameter DATA_WIDTH     = 64,   // BRAM / DMA word width in bits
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
    output logic                         ld_oob,          // dst: its footprint does not fit the buffer
    input  logic [WORDS_W-1:0]           hold_words,      // words the running / starting compute writes at dst
    output logic                         comp_hold,       // the dst region is still being drained by a store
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
    // regions the running compute reads / writes: a load or store must not touch them
    input  logic                         dfu_busy,
    input  logic [MEM_ADDR_WIDTH-1:0]    dfu_a_base,
    input  logic [WORDS_W-1:0]           dfu_a_words,
    input  logic [MEM_ADDR_WIDTH-1:0]    dfu_b_base,
    input  logic [WORDS_W-1:0]           dfu_b_words,
    input  logic [MEM_ADDR_WIDTH-1:0]    dfu_d_base,
    input  logic [WORDS_W-1:0]           dfu_d_words,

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
    localparam [2:0] FIELD_DDR_HI   = 3'd0;
    localparam [2:0] FIELD_DDR_LO   = 3'd1;
    localparam [2:0] FIELD_LBASE    = 3'd2;
    localparam [2:0] FIELD_STRIDE   = 3'd3;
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
    localparam [1:0] POOL_RESULT    = 2'b10;

    localparam NUM_DESC   = 1 << DESC_ID_W;
    localparam LANES_LOG2 = $clog2(LANES);               // log2(elements per word)
    localparam BYTES_LOG2 = $clog2(DATA_WIDTH / 8);      // log2(bytes per word)

    // buffer depth in words; address arithmetic uses 18 bits (lbase is 16 bits, words <= depth)
    localparam [17:0] DEPTH = 18'd1 << MEM_ADDR_WIDTH;

    // two word ranges [lo1, lo1+n1) and [lo2, lo2+n2) share at least one word
    function automatic logic overlap(input logic [17:0] lo1, input logic [17:0] n1,
                                     input logic [17:0] lo2, input logic [17:0] n2);
        overlap = (lo1 < lo2 + n2) && (lo2 < lo1 + n1);
    endfunction

    // ------------------------------------------------------------------
    // Descriptor table
    // ------------------------------------------------------------------
    logic [ADDR_WIDTH-1:0] desc_ddr_base [0:NUM_DESC-1];
    logic [15:0]           desc_lbase    [0:NUM_DESC-1];     // SET_LBASE
    logic [15:0]           desc_stride   [0:NUM_DESC-1];     // SET_STRIDE: DRAM row pitch in words, 0 = contiguous
    logic [1:0]            desc_pool     [0:NUM_DESC-1];     // written at issue
    logic [1:0]            desc_dpool    [0:NUM_DESC-1];     // SET_LBASE [17:16]: where a compute writes this descriptor
    logic [10:0]           desc_rows     [0:NUM_DESC-1];
    logic [10:0]           desc_cols     [0:NUM_DESC-1];
    logic [WORDS_W-1:0]    desc_words    [0:NUM_DESC-1];     // footprint, written by the shape unit

    logic [NUM_DESC-1:0]   desc_valid, desc_pending, desc_ready, desc_busy, desc_computing;
    logic [NUM_DESC-1:0]   desc_res;       // the descriptor's data is a compute result in the output buffer (VSTORE reads it there)
    logic [NUM_DESC-1:0]   desc_sbusy;     // footprint still being computed
    logic [NUM_DESC-1:0]   desc_oob;       // footprint larger than the buffer

    // lookup ports for the DFU
    assign la_valid     = desc_valid[look_a];
    assign la_ready     = desc_ready[look_a];
    assign la_pending   = desc_pending[look_a];
    assign la_sbusy     = desc_sbusy[look_a];
    assign la_computing = desc_computing[look_a];
    assign la_pool      = desc_pool[look_a];
    assign la_base      = desc_lbase[look_a][MEM_ADDR_WIDTH-1:0];
    assign la_rows      = desc_rows[look_a];
    assign la_cols      = desc_cols[look_a];
    assign la_words     = desc_words[look_a];
    assign lb_valid     = desc_valid[look_b];
    assign lb_ready     = desc_ready[look_b];
    assign lb_pending   = desc_pending[look_b];
    assign lb_sbusy     = desc_sbusy[look_b];
    assign lb_computing = desc_computing[look_b];
    assign lb_pool      = desc_pool[look_b];
    assign lb_base      = desc_lbase[look_b][MEM_ADDR_WIDTH-1:0];
    assign lb_rows      = desc_rows[look_b];
    assign lb_cols      = desc_cols[look_b];
    assign lb_words     = desc_words[look_b];
    assign ld_pending   = desc_pending[look_d];
    assign ld_busy      = desc_busy[look_d];
    assign ld_sbusy     = desc_sbusy[look_d];
    assign ld_lbase     = desc_lbase[look_d];
    assign ld_dpool     = desc_dpool[look_d];
    assign ld_words     = desc_words[look_d];
    assign ld_oob       = desc_oob[look_d];

    // ------------------------------------------------------------------
    // Footprint unit: words = rows * ceil(cols / 4), one shared shift-and-add engine
    //   for each set bit i of rows:  words += cw << i       (cw = words per row)
    // One cycle per bit of rows; leaves early when the total no longer fits the buffer.
    // ------------------------------------------------------------------
    logic                  su_busy;
    logic [DESC_ID_W-1:0]  su_id;
    logic [10:0]           su_r;           // rows, shifted right each step
    logic [23:0]           su_cw;          // words per row, shifted left each step
    logic [23:0]           su_acc;

    wire [23:0] su_acc_n = su_acc + (su_r[0] ? su_cw : 24'd0);
    wire        su_over  = (su_acc_n > {6'd0, DEPTH});
    wire        su_last  = (su_r[10:1] == 10'd0);

    assign cfg_busy = su_busy;

    // ------------------------------------------------------------------
    // Issue engine: check the request, pick the channel(s)
    // ------------------------------------------------------------------
    logic  cha_pending, chb_pending, st_busy;     // channel in flight
    // a load channel is free again only when the buffer is filled AND its DMA config master is
    // idle: a new start pulse while the master is still finishing would be lost
    logic  cha_buf_ok, cha_dma_ok, chb_buf_ok, chb_dma_ok;
    wire   cha_fin = cha_pending && (cha_buf_ok || in_a_done) && (cha_dma_ok || dma_a_done);
    wire   chb_fin = chb_pending && (chb_buf_ok || in_b_done) && (chb_dma_ok || dma_b_done);
    logic  [DESC_ID_W-1:0] cha_desc, chb_desc, st_desc;   // descriptor each channel is working on
    // tile sequencing per channel: rows still to transfer (1 for a contiguous transfer), words
    // per transaction and the DRAM pitch in bytes
    logic  [10:0]          cha_rows_left, chb_rows_left, st_rows_left;
    logic  [WORDS_W-1:0]   cha_row_words, chb_row_words, st_row_words;
    logic  [ADDR_WIDTH-1:0] cha_pitch, chb_pitch, st_pitch;
    // the whole region a running store reads (st_base / st_words follow the current row)
    logic  [MEM_ADDR_WIDTH-1:0] st_reg_base;
    logic  [WORDS_W-1:0]        st_reg_words;

    wire        vld_a  = desc_valid[issue_desc_a];
    wire        vld_b  = desc_valid[issue_desc_b];

    // region of the two descriptors a request can name
    wire [17:0] lbase_a = {2'b00, desc_lbase[issue_desc_a]};
    wire [17:0] lbase_b = {2'b00, desc_lbase[issue_desc_b]};
    wire [17:0] words_a = {{(18-WORDS_W){1'b0}}, desc_words[issue_desc_a]};
    wire [17:0] words_b = {{(18-WORDS_W){1'b0}}, desc_words[issue_desc_b]};

    // tile transfers: words per row, and whether the DRAM rows are apart (one transaction per row)
    function automatic logic [9:0] cw_of(input logic [10:0] cols);
        cw_of = ({1'b0, cols} + (LANES - 1)) >> LANES_LOG2;
    endfunction
    wire [9:0]  cw_a = cw_of(desc_cols[issue_desc_a]);
    wire [9:0]  cw_b = cw_of(desc_cols[issue_desc_b]);
    wire [15:0] stride_a = desc_stride[issue_desc_a];
    wire [15:0] stride_b = desc_stride[issue_desc_b];
    wire        strided_a = (desc_rows[issue_desc_a] > 11'd1) && (stride_a != 16'd0) && (stride_a != {6'd0, cw_a});
    wire        strided_b = (desc_rows[issue_desc_b] > 11'd1) && (stride_b != 16'd0) && (stride_b != {6'd0, cw_b});
    // rows of a tile must not overlap in DRAM: the pitch is at least one row
    wire        stride_ok_a = (desc_rows[issue_desc_a] <= 11'd1) || (stride_a == 16'd0) || (stride_a >= {6'd0, cw_a});
    wire        stride_ok_b = (desc_rows[issue_desc_b] <= 11'd1) || (stride_b == 16'd0) || (stride_b >= {6'd0, cw_b});

    wire        len_ok_a = (words_a != 18'd0) && !desc_oob[issue_desc_a] && (lbase_a + words_a <= DEPTH) && stride_ok_a;
    wire        len_ok_b = (words_b != 18'd0) && !desc_oob[issue_desc_b] && (lbase_b + words_b <= DEPTH) && stride_ok_b;

    wire is_pair   = (issue_kind == K_PAIR);
    wire is_vstore = (issue_kind == K_VSTORE);
    wire is_vload  = !is_pair && !is_vstore;

    // a descriptor that still has its footprint under computation is not usable yet: wait
    wire shape_wait = desc_sbusy[issue_desc_a] || (is_pair && desc_sbusy[issue_desc_b]);

    logic req_valid;      // descriptor(s) configured and the pool legal for this request
    logic req_len_ok;     // region(s) within the buffer
    logic req_free;       // every channel the request needs is idle (and, for a store, the result is ready)

    // a load must not overwrite a region the running compute is reading,
    // a store must not read a region the running compute is writing
    wire hz_a_a = dfu_busy && overlap(lbase_a, words_a, {{(18-MEM_ADDR_WIDTH){1'b0}}, dfu_a_base},
                                                         {{(18-WORDS_W){1'b0}}, dfu_a_words});   // desc_a into pool A
    wire hz_b_a = dfu_busy && overlap(lbase_a, words_a, {{(18-MEM_ADDR_WIDTH){1'b0}}, dfu_b_base},
                                                         {{(18-WORDS_W){1'b0}}, dfu_b_words});   // desc_a into pool B (VLOAD)
    wire hz_b_b = dfu_busy && overlap(lbase_b, words_b, {{(18-MEM_ADDR_WIDTH){1'b0}}, dfu_b_base},
                                                         {{(18-WORDS_W){1'b0}}, dfu_b_words});   // desc_b into pool B (pair)
    // the running compute writes its result into input buffer A / B: the DMA of that buffer must not load meanwhile
    wire wr_a = (dfu_wr_pool == 2'b01);
    wire wr_b = (dfu_wr_pool == 2'b10);

    wire hz_st  = dfu_busy && overlap(lbase_a, words_a, {{(18-MEM_ADDR_WIDTH){1'b0}}, dfu_d_base},
                                                         {{(18-WORDS_W){1'b0}}, dfu_d_words});   // store vs compute result

    always_comb begin
        case (issue_kind)
            K_PAIR: begin
                req_valid  = vld_a && vld_b;
                req_len_ok = len_ok_a && len_ok_b;
                req_free   = !cha_pending && !chb_pending && !hz_a_a && !hz_b_b && !wr_a && !wr_b
                          && !desc_computing[issue_desc_a] && !desc_computing[issue_desc_b];
            end
            K_VSTORE: begin
                // only a compute result can be stored: wait while it is still being produced
                req_valid  = vld_a && desc_res[issue_desc_a]
                          && (desc_ready[issue_desc_a] || desc_computing[issue_desc_a]);
                req_len_ok = len_ok_a;
                req_free   = desc_ready[issue_desc_a] && !st_busy && !hz_st;
            end
            default: begin   // K_VLOAD: the pool field decides channel A or B
                req_valid  = vld_a && ((issue_pool == POOL_A) || (issue_pool == POOL_B));
                req_len_ok = len_ok_a;
                req_free   = !desc_computing[issue_desc_a]
                          && ((issue_pool == POOL_A) ? (!cha_pending && !hz_a_a && !wr_a)
                                                     : (!chb_pending && !hz_b_a && !wr_b));
            end
        endcase
    end

    assign issue_fail      = issue_req && !shape_wait && (!req_valid || !req_len_ok);
    assign issue_fail_code = !req_valid ? ERR_DESC : ERR_BOUNDS;
    assign issue_ack       = issue_req && !shape_wait && req_valid && req_len_ok && req_free;

    wire go_a = issue_ack && (is_pair || (is_vload && issue_pool == POOL_A));
    wire go_b = issue_ack && (is_pair || (is_vload && issue_pool == POOL_B));
    assign st_go = issue_ack && is_vstore;

    // channel B takes desc_b for a pair, otherwise the single descriptor
    wire [DESC_ID_W-1:0] src_b = is_pair ? issue_desc_b : issue_desc_a;
    wire                 strided_src_b = is_pair ? strided_b : strided_a;
    wire [9:0]           cw_src_b      = is_pair ? cw_b      : cw_a;
    wire [15:0]          stride_src_b  = is_pair ? stride_b  : stride_a;

    // a compute result may not be written while a store still drains an overlapping region
    assign comp_hold = st_busy && overlap({2'b00, desc_lbase[look_d]},
                                          {{(18-WORDS_W){1'b0}}, hold_words},
                                          {{(18-MEM_ADDR_WIDTH){1'b0}}, st_reg_base},
                                          {{(18-WORDS_W){1'b0}}, st_reg_words});

    assign cha_busy     = cha_pending;
    assign chb_busy     = chb_pending;
    assign any_pending  = cha_pending || chb_pending;
    assign any_busy     = st_busy;
    assign wait_ready   = desc_ready[wait_desc];
    assign wait_pending = desc_pending[wait_desc];
    assign wait_busy    = desc_busy[wait_desc] || desc_computing[wait_desc];

    // ------------------------------------------------------------------
    // Descriptor table + channel state
    // ------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            for (int d = 0; d < NUM_DESC; d = d + 1) begin
                desc_ddr_base[d] <= '0;
                desc_lbase[d]    <= '0;
                desc_stride[d]   <= '0;
                desc_pool[d]     <= POOL_A;
                desc_dpool[d]    <= 2'b00;
                desc_rows[d]     <= 11'd1;      // a plain vector has 1 row
                desc_cols[d]     <= '0;
                desc_words[d]    <= '0;
            end
            desc_valid     <= '0;
            desc_res       <= '0;
            desc_pending   <= '0;
            desc_ready     <= '0;
            desc_busy      <= '0;
            desc_computing <= '0;
            desc_sbusy     <= '0;
            desc_oob       <= '0;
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
            st_reg_base   <= '0;
            st_reg_words  <= '0;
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

            // ---- SET_* writes ----
            if (cfg_we) begin
                case (cfg_field)
                    FIELD_DDR_HI:  desc_ddr_base[cfg_desc][ADDR_WIDTH-1:16] <= cfg_value;
                    FIELD_DDR_LO:  desc_ddr_base[cfg_desc][15:0]            <= cfg_value;
                    FIELD_LBASE: begin
                        desc_lbase[cfg_desc]  <= cfg_value;
                        desc_dpool[cfg_desc]  <= cfg_dpool;
                    end
                    FIELD_STRIDE:  desc_stride[cfg_desc]                    <= cfg_value;
                    FIELD_SHAPE: begin
                        // the decoder only issues SET_SHAPE while the footprint unit is idle
                        desc_rows[cfg_desc]  <= cfg_rows;
                        desc_cols[cfg_desc]  <= cfg_cols;
                        desc_words[cfg_desc] <= '0;
                        desc_oob[cfg_desc]   <= 1'b0;
                        desc_valid[cfg_desc] <= 1'b1;
                        desc_res[cfg_desc]   <= 1'b0;     // a new shape: it is no compute result any more
                        desc_sbusy[cfg_desc] <= 1'b1;
                        su_busy <= 1'b1;
                        su_id   <= cfg_desc;
                        su_r    <= cfg_rows;
                        su_cw   <= ({13'd0, cfg_cols} + (LANES - 1)) >> LANES_LOG2;    // words per row
                        su_acc  <= '0;
                    end
                    default: ;
                endcase
                desc_ready[cfg_desc] <= 1'b0;     // re-configured: old data no longer matches
            end

            // ---- matmul sizing: the result shape is set like a SET_SHAPE and the footprint unit computes
            //      its words (the DFU only asks while the unit is idle and dst is idle) ----
            if (sz_go) begin
                desc_rows[sz_dst]  <= sz_rows;
                desc_cols[sz_dst]  <= sz_cols;
                desc_words[sz_dst] <= '0;
                desc_oob[sz_dst]   <= 1'b0;
                desc_valid[sz_dst] <= 1'b1;
                desc_sbusy[sz_dst] <= 1'b1;
                desc_ready[sz_dst] <= 1'b0;
                su_busy <= 1'b1;
                su_id   <= sz_dst;
                su_r    <= sz_rows;
                su_cw   <= ({13'd0, sz_cols} + (LANES - 1)) >> LANES_LOG2;
                su_acc  <= '0;
            end

            // ---- footprint unit: one bit of rows per cycle ----
            if (su_busy) begin
                if (su_over) begin
                    desc_oob[su_id]   <= 1'b1;            // does not fit the buffer: stop now
                    desc_words[su_id] <= '0;
                    desc_sbusy[su_id] <= 1'b0;
                    su_busy           <= 1'b0;
                end else if (su_last) begin
                    desc_words[su_id] <= su_acc_n[WORDS_W-1:0];
                    desc_sbusy[su_id] <= 1'b0;
                    su_busy           <= 1'b0;
                end else begin
                    su_acc <= su_acc_n;
                    su_r   <= su_r >> 1;
                    su_cw  <= su_cw << 1;
                end
            end

            // ---- completion (a channel only completes what it issued) ----
            // the descriptor is ready as soon as its data is in the buffer; the channel
            // itself stays busy until the DMA config master is idle as well
            // (a tile is ready only when its last row is in the buffer)
            if (in_a_done && cha_pending) begin
                if (cha_rows_left == 11'd1) begin
                    desc_pending[cha_desc]    <= 1'b0;
                    desc_ready[cha_desc]      <= 1'b1;
                end
                cha_buf_ok                <= 1'b1;
            end
            if (in_b_done && chb_pending) begin
                if (chb_rows_left == 11'd1) begin
                    desc_pending[chb_desc]    <= 1'b0;
                    desc_ready[chb_desc]      <= 1'b1;
                end
                chb_buf_ok                <= 1'b1;
            end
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
                    st_busy                   <= 1'b0;
                    desc_busy[st_desc]        <= 1'b0;
                end
            end

            // ---- issue: latch what each started channel needs ----
            if (go_a) begin
                cha_pending                   <= 1'b1;
                cha_desc                      <= issue_desc_a;
                cha_ddr_base                  <= desc_ddr_base[issue_desc_a];
                cha_rows_left                 <= strided_a ? desc_rows[issue_desc_a] : 11'd1;
                cha_row_words                 <= strided_a ? {{(WORDS_W-10){1'b0}}, cw_a} : desc_words[issue_desc_a];
                cha_words                     <= strided_a ? {{(WORDS_W-10){1'b0}}, cw_a} : desc_words[issue_desc_a];
                cha_pitch                     <= {{(ADDR_WIDTH-16-BYTES_LOG2){1'b0}}, stride_a, {BYTES_LOG2{1'b0}}};
                cha_base                      <= desc_lbase[issue_desc_a][MEM_ADDR_WIDTH-1:0];
                desc_pool[issue_desc_a]       <= POOL_A;
                desc_res[issue_desc_a]        <= 1'b0;
                desc_pending[issue_desc_a]    <= 1'b1;
                desc_ready[issue_desc_a]      <= 1'b0;
            end
            if (go_b) begin
                chb_pending                   <= 1'b1;
                chb_desc                      <= src_b;
                chb_ddr_base                  <= desc_ddr_base[src_b];
                chb_rows_left                 <= strided_src_b ? desc_rows[src_b] : 11'd1;
                chb_row_words                 <= strided_src_b ? {{(WORDS_W-10){1'b0}}, cw_src_b} : desc_words[src_b];
                chb_words                     <= strided_src_b ? {{(WORDS_W-10){1'b0}}, cw_src_b} : desc_words[src_b];
                chb_pitch                     <= {{(ADDR_WIDTH-16-BYTES_LOG2){1'b0}}, stride_src_b, {BYTES_LOG2{1'b0}}};
                chb_base                      <= desc_lbase[src_b][MEM_ADDR_WIDTH-1:0];
                desc_pool[src_b]              <= POOL_B;
                desc_res[src_b]               <= 1'b0;
                desc_pending[src_b]           <= 1'b1;
                desc_ready[src_b]             <= 1'b0;
            end
            if (st_go) begin
                st_busy                       <= 1'b1;
                st_desc                       <= issue_desc_a;
                st_ddr_base                   <= desc_ddr_base[issue_desc_a];
                st_rows_left                  <= strided_a ? desc_rows[issue_desc_a] : 11'd1;
                st_row_words                  <= strided_a ? {{(WORDS_W-10){1'b0}}, cw_a} : desc_words[issue_desc_a];
                st_words                      <= strided_a ? {{(WORDS_W-10){1'b0}}, cw_a} : desc_words[issue_desc_a];
                st_pitch                      <= {{(ADDR_WIDTH-16-BYTES_LOG2){1'b0}}, stride_a, {BYTES_LOG2{1'b0}}};
                st_base                       <= desc_lbase[issue_desc_a][MEM_ADDR_WIDTH-1:0];
                st_reg_base                   <= desc_lbase[issue_desc_a][MEM_ADDR_WIDTH-1:0];
                st_reg_words                  <= desc_words[issue_desc_a];
                desc_busy[issue_desc_a]       <= 1'b1;
            end

            // ---- compute (DFU): dst becomes a result descriptor (its base is its own SET_LBASE) ----
            if (dfu_go) begin
                // destination pool 00 (SET_LBASE [17:16]): the result is in the output buffer (VSTORE reads it
                // there); 01 / 10: it is written only into input buffer A / B, the descriptor then lives in that
                // pool and cannot be stored
                desc_res[dfu_go_dst]        <= (desc_dpool[dfu_go_dst] == 2'b00);
                desc_pool[dfu_go_dst]       <= (desc_dpool[dfu_go_dst] == 2'b01) ? POOL_A :
                                               (desc_dpool[dfu_go_dst] == 2'b10) ? POOL_B : POOL_RESULT;
                desc_rows[dfu_go_dst]       <= dfu_go_rows;
                desc_cols[dfu_go_dst]       <= dfu_go_cols;
                desc_words[dfu_go_dst]      <= dfu_go_words;
                desc_oob[dfu_go_dst]        <= 1'b0;
                desc_valid[dfu_go_dst]      <= 1'b1;
                desc_computing[dfu_go_dst]  <= 1'b1;
                desc_ready[dfu_go_dst]      <= 1'b0;
            end
            if (dfu_done) begin
                desc_computing[dfu_done_dst] <= 1'b0;
                desc_ready[dfu_done_dst]     <= 1'b1;
            end

            // ---- new program: forget any in-flight state from an aborted run ----
            if (flags_clr) begin
                desc_pending   <= '0;
                desc_ready     <= '0;
                desc_busy      <= '0;
                desc_computing <= '0;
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
