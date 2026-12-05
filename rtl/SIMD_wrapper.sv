`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Module Name: SIMD_wrapper
// Instruction processor CSRs (run the program stored in instruction memory):
//   0x80  PROC_CTRL        bit0 = START, bit1 = GO, bit3 = CLR_ERR (all self-clearing, write 1)
//                          GO releases a JUMP with the wait bit (sticky until consumed; ignored while idle);
//                          the GO write clears DONE on the same clock edge
//   0x84  PROC_STATUS      bit0=IDLE, bit1=BUSY, bit2=DONE, bit3=ERROR (read-only)
//   0x88  PROC_INST_COUNT  number of valid instructions (R/W, 0..INSTRUCTION_COUNT)
//   0x8C  PROC_PC          current program counter (read-only)
//   0x90  PROC_ERR_CODE    1=illegal opcode, 2=bad descriptor, 3=DMA error,
//                          4=bad transfer size, 5=INST_COUNT too large (read-only)
//
// Three DMA channels, selected by the pool the instruction implies:
//   pool A      -> input A : read DMA  (m_axi_rd_*,  s_axis_rd_*)  -> input_buffer
//                 (VLOAD d,A, or the first descriptor of VLOAD_PAIR)
//   pool B      -> input B : read DMA  (m_axi_rdb_*, s_axis_rdb_*) -> input_buffer_b
//                 (VLOAD d,B, or the second descriptor of VLOAD_PAIR)
//   result pool -> output  : write DMA (m_axi_wr_*,  m_axis_wr_*)  <- output_buffer (VSTORE)
// VLOAD_PAIR starts input A and input B together.
// A vector sits in the BRAM slot of its descriptor id: base = id[1:0] * 256 words.
//////////////////////////////////////////////////////////////////////////////////

module SIMD_wrapper #(
    parameter C_S_AXI_ADDR_WIDTH = 16,  // 64 KB slave window, room for more blocks later
    parameter C_S_AXI_DATA_WIDTH = 32,
    parameter C_M_AXI_ADDR_WIDTH = 32,
    parameter C_M_AXI_DATA_WIDTH = 32,
    parameter INSTRUCTION_COUNT  = 512, // instruction slots: the instruction BRAM (blk_mem_gen_3) is 512 deep, window is 2 KB
    parameter MEM_ADDR_WIDTH     = 10,  // input_buffer/output_buffer depth = 2**MEM_ADDR_WIDTH words
    parameter LANE_W             = 16,  // element width
    parameter CORE_WIDTH         = 256, // BRAM word width; LANES = CORE_WIDTH / LANE_W processing elements (16 for 256 / 16)
    parameter DMA_WIDTH          = 64,  // AXI-Stream beat width of the DMAs (CORE_WIDTH must be a multiple)
    parameter DMA_KEEP_WIDTH     = DMA_WIDTH/8,
    parameter FRAC_BITS          = 15,  // fixed-point format Qm.n of the LANE_W-bit elements: n fraction bits (15 = Q1.15, 8 = Q8.8)
    parameter ROUND_EN           = 1    // 1: round half up when a product / sum is narrowed to 16 bits, 0: truncate
)(
    input  wire                              s_axi_aclk,
    input  wire                              s_axi_aresetn,

    // ---------------- AXI4-Lite SLAVE: config register file from pc -----------------
    input  wire [C_S_AXI_ADDR_WIDTH-1:0]     s_axi_awaddr,
    input  wire [2:0]                        s_axi_awprot,
    input  wire                              s_axi_awvalid,
    output wire                              s_axi_awready,

    input  wire [C_S_AXI_DATA_WIDTH-1:0]     s_axi_wdata,
    input  wire [(C_S_AXI_DATA_WIDTH/8)-1:0] s_axi_wstrb,
    input  wire                              s_axi_wvalid,
    output wire                              s_axi_wready,

    output wire [1:0]                        s_axi_bresp,
    output wire                              s_axi_bvalid,
    input  wire                              s_axi_bready,

    input  wire [C_S_AXI_ADDR_WIDTH-1:0]     s_axi_araddr,
    input  wire [2:0]                        s_axi_arprot,
    input  wire                              s_axi_arvalid,
    output wire                              s_axi_arready,

    output wire [C_S_AXI_DATA_WIDTH-1:0]     s_axi_rdata,
    output wire [1:0]                        s_axi_rresp,
    output wire                              s_axi_rvalid,
    input  wire                              s_axi_rready,

    // ------------- AXI4-Lite MASTER: read (MM2S) DMA controller (input A)-------------
    output wire [C_M_AXI_ADDR_WIDTH-1:0]     m_axi_rd_awaddr,
    output wire                              m_axi_rd_awvalid,
    input  wire                              m_axi_rd_awready,

    output wire [C_M_AXI_DATA_WIDTH-1:0]     m_axi_rd_wdata,
    output wire [(C_M_AXI_DATA_WIDTH/8)-1:0] m_axi_rd_wstrb,
    output wire                              m_axi_rd_wvalid,
    input  wire                              m_axi_rd_wready,

    input  wire [1:0]                        m_axi_rd_bresp,
    input  wire                              m_axi_rd_bvalid,
    output wire                              m_axi_rd_bready,

    output wire [C_M_AXI_ADDR_WIDTH-1:0]     m_axi_rd_araddr,
    output wire                              m_axi_rd_arvalid,
    input  wire                              m_axi_rd_arready,

    input  wire [C_M_AXI_DATA_WIDTH-1:0]     m_axi_rd_rdata,
    input  wire [1:0]                        m_axi_rd_rresp,
    input  wire                              m_axi_rd_rvalid,
    output wire                              m_axi_rd_rready,

    // ---- AXI4-Stream SLAVE: data side of the read (MM2S) DMA -> input_buffer
    input  wire [DMA_WIDTH-1:0]              s_axis_rd_tdata,
    input  wire [DMA_KEEP_WIDTH-1:0]         s_axis_rd_tkeep,
    input  wire                              s_axis_rd_tvalid,
    output wire                              s_axis_rd_tready,
    input  wire                              s_axis_rd_tlast,

    // ------------- AXI4-Lite MASTER: second read (MM2S) DMA controller (input B) -------------
    output wire [C_M_AXI_ADDR_WIDTH-1:0]     m_axi_rdb_awaddr,
    output wire                              m_axi_rdb_awvalid,
    input  wire                              m_axi_rdb_awready,

    output wire [C_M_AXI_DATA_WIDTH-1:0]     m_axi_rdb_wdata,
    output wire [(C_M_AXI_DATA_WIDTH/8)-1:0] m_axi_rdb_wstrb,
    output wire                              m_axi_rdb_wvalid,
    input  wire                              m_axi_rdb_wready,

    input  wire [1:0]                        m_axi_rdb_bresp,
    input  wire                              m_axi_rdb_bvalid,
    output wire                              m_axi_rdb_bready,

    output wire [C_M_AXI_ADDR_WIDTH-1:0]     m_axi_rdb_araddr,
    output wire                              m_axi_rdb_arvalid,
    input  wire                              m_axi_rdb_arready,

    input  wire [C_M_AXI_DATA_WIDTH-1:0]     m_axi_rdb_rdata,
    input  wire [1:0]                        m_axi_rdb_rresp,
    input  wire                              m_axi_rdb_rvalid,
    output wire                              m_axi_rdb_rready,

    // ---- AXI4-Stream SLAVE: data side of the second read (MM2S) DMA -> input_buffer_b
    input  wire [DMA_WIDTH-1:0]              s_axis_rdb_tdata,
    input  wire [DMA_KEEP_WIDTH-1:0]         s_axis_rdb_tkeep,
    input  wire                              s_axis_rdb_tvalid,
    output wire                              s_axis_rdb_tready,
    input  wire                              s_axis_rdb_tlast,

    // ------------- AXI4-Lite MASTER: write (S2MM) DMA controller ------------
    output wire [C_M_AXI_ADDR_WIDTH-1:0]     m_axi_wr_awaddr,
    output wire                              m_axi_wr_awvalid,
    input  wire                              m_axi_wr_awready,

    output wire [C_M_AXI_DATA_WIDTH-1:0]     m_axi_wr_wdata,
    output wire [(C_M_AXI_DATA_WIDTH/8)-1:0] m_axi_wr_wstrb,
    output wire                              m_axi_wr_wvalid,
    input  wire                              m_axi_wr_wready,

    input  wire [1:0]                        m_axi_wr_bresp,
    input  wire                              m_axi_wr_bvalid,
    output wire                              m_axi_wr_bready,

    output wire [C_M_AXI_ADDR_WIDTH-1:0]     m_axi_wr_araddr,
    output wire                              m_axi_wr_arvalid,
    input  wire                              m_axi_wr_arready,

    input  wire [C_M_AXI_DATA_WIDTH-1:0]     m_axi_wr_rdata,
    input  wire [1:0]                        m_axi_wr_rresp,
    input  wire                              m_axi_wr_rvalid,
    output wire                              m_axi_wr_rready,

    // ---- AXI4-Stream MASTER: data side of the write (S2MM) DMA <- output_buffer
    output wire [DMA_WIDTH-1:0]              m_axis_wr_tdata,
    output wire [DMA_KEEP_WIDTH-1:0]         m_axis_wr_tkeep,
    output wire                              m_axis_wr_tvalid,
    input  wire                              m_axis_wr_tready,
    output wire                              m_axis_wr_tlast
);

    // ------------------------------------------------------------------
    // The AXI4-Lite slave, the CSRs and the instruction memory live in host_interface.
    // ------------------------------------------------------------------
    localparam WORD_IDX_W   = 9;                            // word index width of one 2 KB register block
    localparam INSTR_IDX_W  = $clog2(INSTRUCTION_COUNT);
    localparam CNT_W        = WORD_IDX_W + 1;               // inst_count / pc width (0..512)
    localparam DESC_ID_W    = 5;                            // width of the descriptor id FIELD in the instructions (see architecture/simd_memory_isa.md)
    localparam TAB_ID_W     = 4;                            // descriptor TABLE index width: 16 descriptors (a bigger id raises ERR_DESC in the decoder)
    localparam WORDS_W      = MEM_ADDR_WIDTH + 1;           // word count of a transfer (a full-depth one needs one more bit)
    localparam LANES        = CORE_WIDTH / LANE_W;          // elements (PEs) per BRAM word
    localparam BYTES_LOG2   = $clog2(CORE_WIDTH / 8);       // log2(bytes per BRAM word)

    // instruction processor (control from / status to host_interface)
    wire [CNT_W-1:0]             inst_count;                // program length
    wire                         proc_start, proc_go, proc_clr_err;
    wire                         proc_busy, proc_done, proc_error;
    wire [2:0]                   proc_err_code;
    wire [CNT_W-1:0]             proc_pc;


    // start pulses from the AGU, one per DMA channel
    wire cha_start, chb_start, st_start;

    // status of the DMA config masters (done pulses, errors)
    wire rd_busy, rd_done, rd_error;
    wire wr_busy, wr_done, wr_error;
    wire rdb_busy, rdb_done, rdb_error;                   // second read DMA (input B)

    // memory_design <-> compute engine handshake
    wire                        in_a_xfer_done;      // input buffer A filled
    wire                        in_b_xfer_done;    // input buffer B filled
    wire                        out_xfer_done;
    wire [WORDS_W-1:0]          in_a_loaded, in_b_loaded;   // words written into input buffer A / B since its load was issued
    wire                        compute_busy, compute_done, compute_start;   // from the DFU


    // decoder <-> AGU
    wire                   cfg_we;
    wire [TAB_ID_W-1:0]    cfg_desc;
    wire [2:0]             cfg_field;
    wire [15:0]            cfg_value;
    wire [10:0]            cfg_rows, cfg_cols;
    wire                   cfg_busy;
    wire [1:0]             issue_pool;
    wire                   issue_req, issue_ack, issue_fail;
    wire [1:0]             issue_kind;
    wire [TAB_ID_W-1:0]    issue_desc_a, issue_desc_b, wait_desc;
    wire [2:0]             issue_fail_code;
    // per-channel DMA parameters latched by the AGU at issue (A, B = inputs, S = output)
    wire [C_M_AXI_ADDR_WIDTH-1:0] cha_ddr_base, chb_ddr_base, st_ddr_base;
    wire [WORDS_W-1:0]            cha_words,    chb_words,    st_words;
    wire [MEM_ADDR_WIDTH-1:0]     cha_base,     chb_base,     st_base;    // BRAM slot of each transfer
    wire                   any_pending, any_busy, agu_any_busy;

    // decoder <-> DFU
    wire                   comp_req, comp_ack, comp_fail;
    wire [2:0]             comp_op;
    wire                   comp_mat;
    wire                   comp_sa;                // VMUL with a scalar srcA
    wire [TAB_ID_W-1:0]    comp_dst, comp_a, comp_b;
    wire [2:0]             comp_fail_code;

    // DFU <-> AGU descriptor lookups and compute status
    wire                   la_valid, la_ready, la_pending, la_sbusy, lb_valid, lb_ready, lb_pending, lb_sbusy;
    wire [1:0]             la_pool, lb_pool;
    wire [MEM_ADDR_WIDTH-1:0] la_base, lb_base;
    wire [10:0]            la_rows, la_cols, lb_rows, lb_cols;
    wire [WORDS_W-1:0]     la_words, lb_words;
    wire                   ld_pending, ld_busy, ld_sbusy;
    wire                   la_computing, lb_computing;      // a source is a result still being computed
    wire                   cha_busy, chb_busy;              // a load into input buffer A / B is in flight
    wire [1:0]             cfg_dpool, ld_dpool;             // destination pool (SET_LBASE [17:16]) of the descriptor being written / of dst
    wire [1:0]             wr_pool;                         // input buffer the running compute writes (01 A, 10 B)
    wire [15:0]            ld_lbase;
    wire [WORDS_W-1:0]     ld_words;
    // matmul: the DFU asks the AGU's footprint unit for the result size
    wire                   sz_go;
    wire [TAB_ID_W-1:0]    sz_dst;
    wire [10:0]            sz_rows, sz_cols;
    wire [TAB_ID_W-1:0]    dfu_go_dst, dfu_done_dst;
    wire [10:0]            dfu_go_rows, dfu_go_cols;
    wire [WORDS_W-1:0]     dfu_go_words;
    wire                   dpu_in_valid;
    wire [2:0]             dpu_op;
    wire                   dpu_first, dpu_last, dpu_a_load, dpu_bcast_a;
    wire [LANES-1:0]       dpu_mask;
    wire [((LANES > 1) ? $clog2(LANES) : 1)-1:0] dpu_sel;   // transpose: lane of the A word taken by the DPU
    wire                   wait_ready, wait_pending, wait_busy;
    wire                   st_go;

    // instruction fetch: combinational read of the instruction memory
    wire [INSTR_IDX_W-1:0]        instr_addr;
    wire [C_S_AXI_DATA_WIDTH-1:0] instr_data;

    // DMA programming values come straight from the AGU's latched descriptors.
    // bytes = words * (CORE_WIDTH/8)
    wire [C_M_AXI_DATA_WIDTH-1:0] cha_dma_len = {{(C_M_AXI_DATA_WIDTH-WORDS_W-BYTES_LOG2){1'b0}}, cha_words, {BYTES_LOG2{1'b0}}};
    wire [C_M_AXI_DATA_WIDTH-1:0] chb_dma_len = {{(C_M_AXI_DATA_WIDTH-WORDS_W-BYTES_LOG2){1'b0}}, chb_words, {BYTES_LOG2{1'b0}}};
    wire [C_M_AXI_DATA_WIDTH-1:0] st_dma_len  = {{(C_M_AXI_DATA_WIDTH-WORDS_W-BYTES_LOG2){1'b0}}, st_words,  {BYTES_LOG2{1'b0}}};

    // fill -> compute -> drain + write, all started by the instructions:
    //   VLOAD / VLOAD_PAIR -> cha_start / chb_start (input buffer + read DMA)
    //   VADD / VSUB        -> DFU walks the BRAM addresses, DPU computes
    //   VSTORE             -> st_start (output buffer drains and write DMA starts)
    // All starts are the registered pulses, so the AGU's latched word counts
    // are already valid when the buffers and cfg masters sample them.
    wire in_a_xfer_start   = cha_start;
    wire in_b_xfer_start = chb_start;
    wire out_xfer_start  = st_start;

    // ------------------------------------------------------------------
    // Instruction decoder: fetches and decodes the program, writes the
    // descriptors and issues VLOAD/VSTORE to the AGU.
    // ------------------------------------------------------------------
    decoder #(
        .INSTR_COUNT (INSTRUCTION_COUNT),
        .CNT_W       (CNT_W),
        .DESC_ID_W   (DESC_ID_W),
        .TAB_ID_W    (TAB_ID_W)
    ) u_decoder (
        .clk          (s_axi_aclk),
        .rst_n        (s_axi_aresetn),

        .start        (proc_start),
        .go           (proc_go),
        .clr_err      (proc_clr_err),
        .inst_count   (inst_count),
        .busy         (proc_busy),
        .done         (proc_done),
        .error        (proc_error),
        .err_code     (proc_err_code),
        .pc_out       (proc_pc),

        .instr_addr   (instr_addr),
        .instr_data   (instr_data),

        .cfg_we       (cfg_we),
        .cfg_desc     (cfg_desc),
        .cfg_field    (cfg_field),
        .cfg_value    (cfg_value),
        .cfg_dpool    (cfg_dpool),
        .cfg_rows     (cfg_rows),
        .cfg_cols     (cfg_cols),
        .cfg_busy     (cfg_busy),

        .issue_req       (issue_req),
        .issue_kind      (issue_kind),
        .issue_desc_a    (issue_desc_a),
        .issue_desc_b    (issue_desc_b),
        .issue_pool      (issue_pool),
        .issue_ack       (issue_ack),
        .issue_fail      (issue_fail),
        .issue_fail_code (issue_fail_code),
        .wait_desc       (wait_desc),

        .comp_req        (comp_req),
        .comp_op         (comp_op),
        .comp_mat        (comp_mat),
        .comp_sa         (comp_sa),
        .comp_dst        (comp_dst),
        .comp_a          (comp_a),
        .comp_b          (comp_b),
        .comp_ack        (comp_ack),
        .comp_fail       (comp_fail),
        .comp_fail_code  (comp_fail_code),

        .any_pending  (any_pending),
        .any_busy     (any_busy),
        .wait_ready   (wait_ready),
        .wait_pending (wait_pending),
        .wait_busy    (wait_busy),
        .dma_error    (rd_error || rdb_error || wr_error)
    );

    // ------------------------------------------------------------------
    // Descriptor table: written by the decoder (SET_*), the DFU (compute) and the AGU (issue / finish),
    // read by the DFU (srcA, srcB, dst), the AGU (the descriptors of a VLOAD / VSTORE) and WAIT.
    // ------------------------------------------------------------------
    wire                      ia_valid, ia_ready, ia_sbusy, ia_computing, ia_res;
    wire [MEM_ADDR_WIDTH-1:0] ia_base;
    wire [10:0]               ia_rows, ia_cols;
    wire [WORDS_W-1:0]        ia_words;
    wire [15:0]               ia_stride;
    wire [C_M_AXI_ADDR_WIDTH-1:0] ia_ddr;
    wire                      ib_valid, ib_sbusy, ib_computing;
    wire [MEM_ADDR_WIDTH-1:0] ib_base;
    wire [10:0]               ib_rows, ib_cols;
    wire [WORDS_W-1:0]        ib_words;
    wire [15:0]               ib_stride;
    wire [C_M_AXI_ADDR_WIDTH-1:0] ib_ddr;
    wire                      go_a, go_b, fin_a, fin_b, fin_s, fp_done;
    wire [TAB_ID_W-1:0]       go_b_id, fin_a_id, fin_b_id, fin_s_id, fp_id;
    wire [WORDS_W-1:0]        fp_words;

    desc_table #(
        .ADDR_WIDTH     (C_M_AXI_ADDR_WIDTH),
        .DESC_ID_W      (TAB_ID_W),
        .MEM_ADDR_WIDTH (MEM_ADDR_WIDTH),
        .WORDS_W        (WORDS_W)
    ) u_desc_table (
        .clk            (s_axi_aclk),
        .rst_n          (s_axi_aresetn),
        .flags_clr      (proc_start && !proc_busy),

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

        .fp_done        (fp_done),
        .fp_id          (fp_id),
        .fp_words       (fp_words),

        .go_a           (go_a),
        .go_a_id        (issue_desc_a),
        .go_b           (go_b),
        .go_b_id        (go_b_id),
        .go_s           (st_go),
        .go_s_id        (issue_desc_a),

        .fin_a          (fin_a),
        .fin_a_id       (fin_a_id),
        .fin_b          (fin_b),
        .fin_b_id       (fin_b_id),
        .fin_s          (fin_s),
        .fin_s_id       (fin_s_id),

        .dfu_go         (compute_start),
        .dfu_go_dst     (dfu_go_dst),
        .dfu_go_rows    (dfu_go_rows),
        .dfu_go_cols    (dfu_go_cols),
        .dfu_go_words   (dfu_go_words),
        .dfu_done       (compute_done),
        .dfu_done_dst   (dfu_done_dst),

        .look_a         (comp_a),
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

        .look_b         (comp_b),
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

        .look_d         (comp_dst),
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

    // The DMA issue engine and the footprint unit live in the AGU; it reads the table through ia_* / ib_*.
    AGU #(
        .ADDR_WIDTH     (C_M_AXI_ADDR_WIDTH),
        .DESC_ID_W      (TAB_ID_W),
        .MEM_ADDR_WIDTH (MEM_ADDR_WIDTH),
        .DATA_WIDTH     (CORE_WIDTH),
        .LANE_W         (LANE_W)
    ) u_agu (
        .clk           (s_axi_aclk),
        .rst_n         (s_axi_aresetn),

        .cfg_we        (cfg_we),
        .cfg_desc      (cfg_desc),
        .cfg_field     (cfg_field),
        .cfg_rows      (cfg_rows),
        .cfg_cols      (cfg_cols),
        .cfg_busy      (cfg_busy),

        .flags_clr       (proc_start && !proc_busy),
        .issue_req       (issue_req),
        .issue_kind      (issue_kind),
        .issue_desc_a    (issue_desc_a),
        .issue_desc_b    (issue_desc_b),
        .issue_pool      (issue_pool),
        .issue_ack       (issue_ack),
        .issue_fail      (issue_fail),
        .issue_fail_code (issue_fail_code),

        .cha_ddr_base  (cha_ddr_base),
        .cha_words     (cha_words),
        .chb_ddr_base  (chb_ddr_base),
        .chb_words     (chb_words),
        .st_ddr_base   (st_ddr_base),
        .st_words      (st_words),

        .cha_base      (cha_base),
        .chb_base      (chb_base),
        .st_base       (st_base),

        .ia_valid      (ia_valid),
        .ia_ready      (ia_ready),
        .ia_sbusy      (ia_sbusy),
        .ia_computing  (ia_computing),
        .ia_res        (ia_res),
        .ia_base       (ia_base),
        .ia_rows       (ia_rows),
        .ia_cols       (ia_cols),
        .ia_words      (ia_words),
        .ia_stride     (ia_stride),
        .ia_ddr        (ia_ddr),
        .ib_valid      (ib_valid),
        .ib_sbusy      (ib_sbusy),
        .ib_computing  (ib_computing),
        .ib_base       (ib_base),
        .ib_rows       (ib_rows),
        .ib_cols       (ib_cols),
        .ib_words      (ib_words),
        .ib_stride     (ib_stride),
        .ib_ddr        (ib_ddr),

        .go_a          (go_a),
        .go_b          (go_b),
        .go_b_id       (go_b_id),
        .fin_a         (fin_a),
        .fin_a_id      (fin_a_id),
        .fin_b         (fin_b),
        .fin_b_id      (fin_b_id),
        .fin_s         (fin_s),
        .fin_s_id      (fin_s_id),
        .fp_done       (fp_done),
        .fp_id         (fp_id),
        .fp_words      (fp_words),

        .sz_go         (sz_go),
        .sz_dst        (sz_dst),
        .sz_rows       (sz_rows),
        .sz_cols       (sz_cols),
        .dfu_wr_pool   (wr_pool),

        .cha_start     (cha_start),
        .chb_start     (chb_start),
        .st_go         (st_go),
        .st_start      (st_start),

        .in_a_done     (in_a_xfer_done),
        .in_b_done     (in_b_xfer_done),
        .dma_a_done    (rd_done),
        .dma_b_done    (rdb_done),
        .wr_done       (wr_done),

        .cha_busy      (cha_busy),
        .chb_busy      (chb_busy),
        .any_pending   (any_pending),
        .any_busy      (agu_any_busy)
    );

    // the program is not finished while a store or a compute is still running
    assign any_busy = agu_any_busy || compute_busy;

    // ------------------------------------------------------------------
    // host_interface: AXI4-Lite slave, CSRs (PROC_CTRL / STATUS / INST_COUNT / PC / ERR_CODE)
    // and the instruction memory.
    // ------------------------------------------------------------------
    host_interface #(
        .C_S_AXI_ADDR_WIDTH (C_S_AXI_ADDR_WIDTH),
        .C_S_AXI_DATA_WIDTH (C_S_AXI_DATA_WIDTH),
        .INSTRUCTION_COUNT  (INSTRUCTION_COUNT),
        .CNT_W              (CNT_W)
    ) u_host_interface (
        .clk            (s_axi_aclk),
        .rst_n          (s_axi_aresetn),

        .s_axi_awaddr   (s_axi_awaddr),
        .s_axi_awvalid  (s_axi_awvalid),
        .s_axi_awready  (s_axi_awready),
        .s_axi_wdata    (s_axi_wdata),
        .s_axi_wstrb    (s_axi_wstrb),
        .s_axi_wvalid   (s_axi_wvalid),
        .s_axi_wready   (s_axi_wready),
        .s_axi_bresp    (s_axi_bresp),
        .s_axi_bvalid   (s_axi_bvalid),
        .s_axi_bready   (s_axi_bready),
        .s_axi_araddr   (s_axi_araddr),
        .s_axi_arvalid  (s_axi_arvalid),
        .s_axi_arready  (s_axi_arready),
        .s_axi_rdata    (s_axi_rdata),
        .s_axi_rresp    (s_axi_rresp),
        .s_axi_rvalid   (s_axi_rvalid),
        .s_axi_rready   (s_axi_rready),

        .proc_start     (proc_start),
        .proc_go        (proc_go),
        .proc_clr_err   (proc_clr_err),
        .inst_count     (inst_count),
        .proc_busy      (proc_busy),
        .proc_done      (proc_done),
        .proc_error     (proc_error),
        .proc_err_code  (proc_err_code),
        .proc_pc        (proc_pc),
        .instr_addr     (instr_addr),
        .instr_data     (instr_data)
    );

    // ------------------------------------------------------------------
    // memory_design: input_buffer (filled from S_AXIS) / output_buffer
    // (drained to M_AXIS), plus the compute-core side ports used below.
    // ------------------------------------------------------------------
    wire [MEM_ADDR_WIDTH-1:0] core_in_a_addr;
    wire [CORE_WIDTH-1:0]     core_in_a_data;
    wire [MEM_ADDR_WIDTH-1:0] core_in_b_addr;
    wire [CORE_WIDTH-1:0]     core_in_b_data;
    wire                      core_out_we;
    wire [MEM_ADDR_WIDTH-1:0] core_out_addr;
    wire [CORE_WIDTH-1:0]     core_out_data;

    // the DFU generates the BRAM addresses of the running compute (slot base included)

    memory_design #(
        .ADDR_WIDTH (MEM_ADDR_WIDTH),
        .CORE_WIDTH (CORE_WIDTH),
        .DMA_WIDTH  (DMA_WIDTH)
    ) u_memory_design (
        .clk            (s_axi_aclk),
        .rst_n          (s_axi_aresetn),

        .s_axis_a_tdata   (s_axis_rd_tdata),
        .s_axis_a_tkeep   (s_axis_rd_tkeep),
        .s_axis_a_tvalid  (s_axis_rd_tvalid),
        .s_axis_a_tready  (s_axis_rd_tready),
        .s_axis_a_tlast   (s_axis_rd_tlast),

        .s_axis_b_tdata  (s_axis_rdb_tdata),
        .s_axis_b_tkeep  (s_axis_rdb_tkeep),
        .s_axis_b_tvalid (s_axis_rdb_tvalid),
        .s_axis_b_tready (s_axis_rdb_tready),
        .s_axis_b_tlast  (s_axis_rdb_tlast),

        .m_axis_tdata   (m_axis_wr_tdata),
        .m_axis_tkeep   (m_axis_wr_tkeep),
        .m_axis_tvalid  (m_axis_wr_tvalid),
        .m_axis_tready  (m_axis_wr_tready),
        .m_axis_tlast   (m_axis_wr_tlast),

        .in_a_xfer_len    (cha_words),
        .in_a_xfer_base   (cha_base),
        .in_a_xfer_start  (in_a_xfer_start),
        .in_a_xfer_done   (in_a_xfer_done),
        .in_a_clr         (go_a),
        .in_a_loaded      (in_a_loaded),

        .in_b_xfer_len   (chb_words),
        .in_b_xfer_base  (chb_base),
        .in_b_xfer_start (in_b_xfer_start),
        .in_b_xfer_done  (in_b_xfer_done),
        .in_b_clr        (go_b),
        .in_b_loaded     (in_b_loaded),

        .out_xfer_len   (st_words),
        .out_xfer_base  (st_base),
        .out_xfer_start (out_xfer_start),
        .out_xfer_done  (out_xfer_done),

        .core_in_a_addr   (core_in_a_addr),
        .core_in_a_data   (core_in_a_data),

        .core_in_b_addr (core_in_b_addr),
        .core_in_b_data (core_in_b_data),

        .core_out_we    (core_out_we),
        .core_out_addr  (core_out_addr),
        .core_out_data  (core_out_data),

        .core_wr_pool   (wr_pool)
    );

    // ------------------------------------------------------------------
    // DFU: compute address / dataflow unit. VADD / VSUB dst,srcA,srcB come
    // from the decoder; the descriptors come from the AGU table. It starts
    // when srcA and srcB are loaded, so it overlaps with later loads/stores.
    // ------------------------------------------------------------------
    DFU #(
        .DESC_ID_W      (TAB_ID_W),
        .MEM_ADDR_WIDTH (MEM_ADDR_WIDTH),
        .LANES          (LANES)
    ) u_dfu (
        .clk            (s_axi_aclk),
        .rst_n          (s_axi_aresetn),
        .flags_clr      (proc_start && !proc_busy),

        .comp_req       (comp_req),
        .comp_op        (comp_op),
        .comp_mat       (comp_mat),
        .comp_sa        (comp_sa),
        .comp_dst       (comp_dst),
        .comp_a         (comp_a),
        .comp_b         (comp_b),
        .comp_ack       (comp_ack),
        .comp_fail      (comp_fail),
        .comp_fail_code (comp_fail_code),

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
        .ld_pending     (ld_pending),
        .ld_busy        (ld_busy),
        .ld_sbusy       (ld_sbusy),
        .ld_lbase       (ld_lbase),
        .ld_dpool       (ld_dpool),
        .ld_words       (ld_words),
        .su_busy        (cfg_busy),
        .cha_busy       (cha_busy),
        .chb_busy       (chb_busy),
        .a_wr_cnt       (in_a_loaded),
        .b_wr_cnt       (in_b_loaded),

        .sz_go          (sz_go),
        .sz_dst         (sz_dst),
        .sz_rows        (sz_rows),
        .sz_cols        (sz_cols),
        .wr_pool        (wr_pool),
        .go             (compute_start),
        .go_dst         (dfu_go_dst),
        .go_rows        (dfu_go_rows),
        .go_cols        (dfu_go_cols),
        .go_words       (dfu_go_words),
        .done           (compute_done),
        .done_dst       (dfu_done_dst),
        .busy           (compute_busy),

        .rd_a_addr      (core_in_a_addr),
        .rd_b_addr      (core_in_b_addr),
        .wr_addr        (core_out_addr),

        .dpu_in_valid   (dpu_in_valid),
        .dpu_op         (dpu_op),
        .dpu_first      (dpu_first),
        .dpu_last       (dpu_last),
        .dpu_a_load     (dpu_a_load),
        .dpu_bcast_a    (dpu_bcast_a),
        .dpu_mask       (dpu_mask),
        .dpu_sel        (dpu_sel),
        .dpu_out_valid  (core_out_we)
    );

    // ------------------------------------------------------------------
    // DPU: pure datapath, out = A (op) B. Reads input_buffer / input_buffer_b
    // via core_in_*, writes output_buffer via core_out_*; addresses and
    // timing come from the DFU. A word is LANES independent LANE_W-bit lanes.
    // ------------------------------------------------------------------
    DPU #(
        .DATA_WIDTH (CORE_WIDTH),
        .LANE_W     (LANE_W),
        .FRAC_BITS  (FRAC_BITS),
        .ROUND_EN   (ROUND_EN)
    ) u_dpu (
        .clk       (s_axi_aclk),
        .rst_n     (s_axi_aresetn),

        .in_valid  (dpu_in_valid),
        .op        (dpu_op),
        .in_first  (dpu_first),
        .in_last   (dpu_last),
        .in_a_load (dpu_a_load),
        .in_bcast_a (dpu_bcast_a),
        .in_mask   (dpu_mask),
        .in_sel    (dpu_sel),
        .a         (core_in_a_data),
        .b         (core_in_b_data),

        .out_valid (core_out_we),
        .out_data  (core_out_data)
    );

    // ------------------------------------------------------------------
    // DMA config masters: program the DMA controllers' own registers over
    // AXI4-Lite with the address / length the AGU latched for each channel.
    // ------------------------------------------------------------------
    axil_dma_cfg_master #(
        .C_M_AXI_ADDR_WIDTH (C_M_AXI_ADDR_WIDTH),
        .C_M_AXI_DATA_WIDTH (C_M_AXI_DATA_WIDTH),
        .CR_OFFSET          (32'h00),
        .SR_OFFSET          (32'h04),
        .ADDR_REG_OFFSET    (32'h18),
        .LEN_REG_OFFSET     (32'h28)
    ) u_rda_dma_cfg (
        .clk            (s_axi_aclk),
        .rst_n          (s_axi_aresetn),
        .start          (cha_start),
        .dram_addr      (cha_ddr_base),
        .length         (cha_dma_len),
        .busy           (rd_busy),
        .done           (rd_done),
        .error          (rd_error),
        .m_axi_awaddr   (m_axi_rd_awaddr),
        .m_axi_awvalid  (m_axi_rd_awvalid),
        .m_axi_awready  (m_axi_rd_awready),
        .m_axi_wdata    (m_axi_rd_wdata),
        .m_axi_wstrb    (m_axi_rd_wstrb),
        .m_axi_wvalid   (m_axi_rd_wvalid),
        .m_axi_wready   (m_axi_rd_wready),
        .m_axi_bresp    (m_axi_rd_bresp),
        .m_axi_bvalid   (m_axi_rd_bvalid),
        .m_axi_bready   (m_axi_rd_bready),
        .m_axi_araddr   (m_axi_rd_araddr),
        .m_axi_arvalid  (m_axi_rd_arvalid),
        .m_axi_arready  (m_axi_rd_arready),
        .m_axi_rdata    (m_axi_rd_rdata),
        .m_axi_rresp    (m_axi_rd_rresp),
        .m_axi_rvalid   (m_axi_rd_rvalid),
        .m_axi_rready   (m_axi_rd_rready)
    );

    // second read DMA (input B): a separate AXI DMA IP, so its MM2S registers
    // sit at the same offsets as the first read DMA
    axil_dma_cfg_master #(
        .C_M_AXI_ADDR_WIDTH (C_M_AXI_ADDR_WIDTH),
        .C_M_AXI_DATA_WIDTH (C_M_AXI_DATA_WIDTH),
        .CR_OFFSET          (32'h00),
        .SR_OFFSET          (32'h04),
        .ADDR_REG_OFFSET    (32'h18),
        .LEN_REG_OFFSET     (32'h28)
    ) u_rdb_dma_cfg (
        .clk            (s_axi_aclk),
        .rst_n          (s_axi_aresetn),
        .start          (chb_start),
        .dram_addr      (chb_ddr_base),
        .length         (chb_dma_len),
        .busy           (rdb_busy),
        .done           (rdb_done),
        .error          (rdb_error),
        .m_axi_awaddr   (m_axi_rdb_awaddr),
        .m_axi_awvalid  (m_axi_rdb_awvalid),
        .m_axi_awready  (m_axi_rdb_awready),
        .m_axi_wdata    (m_axi_rdb_wdata),
        .m_axi_wstrb    (m_axi_rdb_wstrb),
        .m_axi_wvalid   (m_axi_rdb_wvalid),
        .m_axi_wready   (m_axi_rdb_wready),
        .m_axi_bresp    (m_axi_rdb_bresp),
        .m_axi_bvalid   (m_axi_rdb_bvalid),
        .m_axi_bready   (m_axi_rdb_bready),
        .m_axi_araddr   (m_axi_rdb_araddr),
        .m_axi_arvalid  (m_axi_rdb_arvalid),
        .m_axi_arready  (m_axi_rdb_arready),
        .m_axi_rdata    (m_axi_rdb_rdata),
        .m_axi_rresp    (m_axi_rdb_rresp),
        .m_axi_rvalid   (m_axi_rdb_rvalid),
        .m_axi_rready   (m_axi_rdb_rready)
    );

    axil_dma_cfg_master #(
        .C_M_AXI_ADDR_WIDTH (C_M_AXI_ADDR_WIDTH),
        .C_M_AXI_DATA_WIDTH (C_M_AXI_DATA_WIDTH),
        .CR_OFFSET          (32'h30),
        .SR_OFFSET          (32'h34),
        .ADDR_REG_OFFSET    (32'h48),
        .LEN_REG_OFFSET     (32'h58)
    ) u_wr_dma_cfg (
        .clk            (s_axi_aclk),
        .rst_n          (s_axi_aresetn),
        .start          (st_start),
        .dram_addr      (st_ddr_base),
        .length         (st_dma_len),
        .busy           (wr_busy),
        .done           (wr_done),
        .error          (wr_error),
        .m_axi_awaddr   (m_axi_wr_awaddr),
        .m_axi_awvalid  (m_axi_wr_awvalid),
        .m_axi_awready  (m_axi_wr_awready),
        .m_axi_wdata    (m_axi_wr_wdata),
        .m_axi_wstrb    (m_axi_wr_wstrb),
        .m_axi_wvalid   (m_axi_wr_wvalid),
        .m_axi_wready   (m_axi_wr_wready),
        .m_axi_bresp    (m_axi_wr_bresp),
        .m_axi_bvalid   (m_axi_wr_bvalid),
        .m_axi_bready   (m_axi_wr_bready),
        .m_axi_araddr   (m_axi_wr_araddr),
        .m_axi_arvalid  (m_axi_wr_arvalid),
        .m_axi_arready  (m_axi_wr_arready),
        .m_axi_rdata    (m_axi_wr_rdata),
        .m_axi_rresp    (m_axi_wr_rresp),
        .m_axi_rvalid   (m_axi_wr_rvalid),
        .m_axi_rready   (m_axi_wr_rready)
    );

endmodule
