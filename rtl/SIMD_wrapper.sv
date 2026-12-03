`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Module Name: SIMD_wrapper
//
// AXI4-Lite SLAVE (software-facing) with an instruction memory and a few
// processor CSRs. Software writes a program, sets PROC_INST_COUNT and
// PROC_CTRL.START; from then on everything is driven by the instructions:
//   - decoder : fetches and decodes the program
//   - AGU     : descriptor table (DRAM address, shape, pool, BRAM slot) + DMA issue engine
//   - three AXI4-Lite MASTER ports that program the "register mode" DMA
//     controllers (e.g. Xilinx AXI DMA in Register Direct Mode)
//   - memory_design: input_buffer A / input_buffer B / output_buffer and their
//     AXI4-Stream ports (MM2S / S2MM data side of the same DMA controllers)
//   - DFU     : compute address generator, runs VADD / VSUB dst,srcA,srcB on the
//               descriptors independently of the load/store engine
//   - DPU     : four processing elements (16-bit lanes), out = A (op) B
//
// There are no software-written DMA address / length / start registers: the
// DRAM address and size of every transfer come from the descriptors that the
// SET_* instructions fill in, and VLOAD / VLOAD_PAIR / VSTORE start the DMAs.
//
// Data flow of a typical program:
//   1. VLOAD_PAIR dA,dB -> AGU latches both descriptors, starts input DMA A and B
//   2. VADD dr,dA,dB    -> once both loads are done the DFU/DPU compute dA + dB into
//                          the output buffer slot of dr
//   3. VSTORE dr        -> after the compute is done, that slot drains to the
//                          write DMA, which stores it at the descriptor's address
//
// Address map (16-bit byte address, 32-bit word accesses):
//   0x0000-0x07FF  CSR block          (addr[15:11] == 0, word index = addr[10:2])
//   0x0800-...     Instruction memory (addr[15:11] == 1, INSTRUCTION_COUNT words,
//                                      instruction i at 0x800 + 4*i)
//   0x1000-0xFFFF  reserved for future blocks (reads return 0, writes ignored)
//
// CSR block (byte offsets), debug registers, all read-only:
//   0x24  RD_DMA_SR / 0x28 WR_DMA_SR / 0x30 RDB_DMA_SR  raw status of the DMA IPs
//   0x2C  DEBUG_STATUS    handshake / FSM snapshot
//   0x40..0x5C  RX_CAPTURE[0..7]  low 32 bits of the first 8 beats of input A
//                                 (cleared when a load of channel A starts)
//
// Instruction processor CSRs (run the program stored in instruction memory):
//   0x80  PROC_CTRL        bit0 = START, bit3 = CLR_ERR (both self-clearing, write 1)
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
    parameter INSTRUCTION_COUNT  = 32,  // instruction slots (max 512, window is 2 KB)
    parameter MEM_ADDR_WIDTH     = 10,  // input_buffer/output_buffer depth = 2**MEM_ADDR_WIDTH words
    parameter MEM_DATA_WIDTH     = 64,
    parameter MEM_KEEP_WIDTH     = MEM_DATA_WIDTH/8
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
    input  wire [MEM_DATA_WIDTH-1:0]         s_axis_rd_tdata,
    input  wire [MEM_KEEP_WIDTH-1:0]         s_axis_rd_tkeep,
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
    input  wire [MEM_DATA_WIDTH-1:0]         s_axis_rdb_tdata,
    input  wire [MEM_KEEP_WIDTH-1:0]         s_axis_rdb_tkeep,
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
    output wire [MEM_DATA_WIDTH-1:0]         m_axis_wr_tdata,
    output wire [MEM_KEEP_WIDTH-1:0]         m_axis_wr_tkeep,
    output wire                              m_axis_wr_tvalid,
    input  wire                              m_axis_wr_tready,
    output wire                              m_axis_wr_tlast
);

    // ------------------------------------------------------------------
    // Address map: the top address bits pick a block, the low bits pick a
    // 32-bit word inside it. Everything above BLOCK_SEL_LSB is reserved.
    // ------------------------------------------------------------------
    localparam BLOCK_SEL_LSB  = 11;  // 2 KB blocks
    localparam BLOCK_CSR      = 1'd0;
    localparam BLOCK_INSTR    = 1'd1;
    localparam WORD_IDX_W     = BLOCK_SEL_LSB - 2;       // 9: word index within a block
    localparam INSTR_IDX_W    = $clog2(INSTRUCTION_COUNT);

    // CSR word indices (byte offset = index * 4)
    localparam [WORD_IDX_W-1:0] CSR_RD_DMA_SR      = 'd9;   // 0x24 raw SR readback from the read DMA IP (debug)
    localparam [WORD_IDX_W-1:0] CSR_WR_DMA_SR      = 'd10;  // 0x28 raw SR readback from the write DMA IP (debug)
    localparam [WORD_IDX_W-1:0] CSR_DEBUG_STATUS   = 'd11;  // 0x2C internal handshake/FSM snapshot (debug)
    localparam [WORD_IDX_W-1:0] CSR_RDB_DMA_SR     = 'd12;  // 0x30 raw SR readback from the second read DMA IP (input B, debug)
    localparam [WORD_IDX_W-1:0] CSR_RX_CAPTURE     = 'd16;  // 0x40..0x5C first 8 S_AXIS beats
    localparam [WORD_IDX_W-1:0] CSR_PROC_CTRL       = 'd32; // 0x80
    localparam [WORD_IDX_W-1:0] CSR_PROC_STATUS     = 'd33; // 0x84
    localparam [WORD_IDX_W-1:0] CSR_PROC_INST_COUNT = 'd34; // 0x88
    localparam [WORD_IDX_W-1:0] CSR_PROC_PC         = 'd35; // 0x8C
    localparam [WORD_IDX_W-1:0] CSR_PROC_ERR_CODE   = 'd36; // 0x90
    localparam RX_CAP_N     = 8;
    localparam CNT_W        = WORD_IDX_W + 1;               // inst_count / pc width (0..512)
    localparam DESC_ID_W    = 5;                            // width of the descriptor id FIELD in the instructions (see architecture/simd_memory_isa.md)
    localparam TAB_ID_W     = 4;                            // descriptor TABLE index width: 16 descriptors (a bigger id raises ERR_DESC in the decoder)
    localparam WORDS_W      = MEM_ADDR_WIDTH + 1;           // word count of a transfer (a full-depth one needs one more bit)
    localparam LANE_W       = 16;                           // element width
    localparam LANES        = MEM_DATA_WIDTH / LANE_W;      // elements (PEs) per BRAM word
    localparam BYTES_LOG2   = $clog2(MEM_DATA_WIDTH / 8);   // log2(bytes per BRAM word)

    // read-only capture of the low 32 bits of the first RX_CAP_N S_AXIS beats
    reg [C_S_AXI_DATA_WIDTH-1:0] rx_capture_reg [0:RX_CAP_N-1];
    reg [3:0] cap_cnt;          // beats captured so far (0..RX_CAP_N)

    // instruction memory: no reset, written over AXI-Lite, one word per slot
    reg [C_S_AXI_DATA_WIDTH-1:0] instr_mem [0:INSTRUCTION_COUNT-1];

    // instruction processor
    reg  [CNT_W-1:0]             inst_count_reg;    // program length
    wire                         proc_busy, proc_done, proc_error;
    wire [2:0]                   proc_err_code;
    wire [CNT_W-1:0]             proc_pc;

    // ------------------------------------------------------------------
    // AXI4-Lite slave write channel
    // ------------------------------------------------------------------
    reg axi_awready, axi_wready, axi_bvalid;
    reg [1:0] axi_bresp;

    wire                                        wr_en       = axi_wready && s_axi_wvalid && axi_awready && s_axi_awvalid;
    wire [WORD_IDX_W-1:0]                       waddr_idx   = s_axi_awaddr[BLOCK_SEL_LSB-1:2];
    wire [C_S_AXI_ADDR_WIDTH-BLOCK_SEL_LSB-1:0] waddr_block = s_axi_awaddr[C_S_AXI_ADDR_WIDTH-1:BLOCK_SEL_LSB];

    wire csr_wr_en   = wr_en && (waddr_block == BLOCK_CSR);
    wire instr_wr_en = wr_en && (waddr_block == BLOCK_INSTR)
                             && (waddr_idx < INSTRUCTION_COUNT)
                             && (&s_axi_wstrb)       // whole-word writes only
                             && !proc_busy;          // program is frozen while it runs

    assign s_axi_awready = axi_awready;
    assign s_axi_wready  = axi_wready;
    assign s_axi_bresp   = axi_bresp;
    assign s_axi_bvalid  = axi_bvalid;

    // start pulses from the AGU, one per DMA channel
    wire cha_start, chb_start, st_start;

    // status of the DMA config masters (done pulses, errors, debug)
    wire rd_busy, rd_done, rd_error;
    wire wr_busy, wr_done, wr_error;
    wire rdb_busy, rdb_done, rdb_error;                   // second read DMA (input B)
    wire [C_M_AXI_DATA_WIDTH-1:0] rd_dma_sr, wr_dma_sr, rdb_dma_sr;   // raw status registers of the DMA IPs
    wire [2:0] rd_dbg_state, wr_dbg_state, rdb_dbg_state;

    // memory_design <-> compute engine handshake
    wire                        in_xfer_done;      // input buffer A filled
    wire                        in_b_xfer_done;    // input buffer B filled
    wire                        out_xfer_done;
    wire                        compute_busy, compute_done, compute_start;   // from the DFU

    // processor control pulses from the PROC_CTRL write
    wire proc_start   = csr_wr_en && waddr_idx == CSR_PROC_CTRL && s_axi_wstrb[0] && s_axi_wdata[0];
    wire proc_clr_err = csr_wr_en && waddr_idx == CSR_PROC_CTRL && s_axi_wstrb[0] && s_axi_wdata[3];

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
    wire                   ld_pending, ld_busy, ld_sbusy, comp_hold, ld_oob;
    wire                   la_computing, lb_computing;      // a source is a result still being computed
    wire                   cha_busy, chb_busy;              // a load into input buffer A / B is in flight
    wire [1:0]             cfg_dpool, ld_dpool;             // destination pool (SET_LBASE [17:16]) of the descriptor being written / of dst
    wire [1:0]             wr_pool;                         // input buffer the running compute writes (01 A, 10 B)
    wire [15:0]            ld_lbase;
    wire [WORDS_W-1:0]     ld_words, hold_words;
    // matmul: the DFU asks the AGU's footprint unit for the result size
    wire                   sz_go;
    wire [TAB_ID_W-1:0]    sz_dst;
    wire [10:0]            sz_rows, sz_cols;
    wire [TAB_ID_W-1:0]    dfu_go_dst, dfu_done_dst;
    wire [10:0]            dfu_go_rows, dfu_go_cols;
    wire [WORDS_W-1:0]     dfu_go_words, dfu_a_words, dfu_b_words, dfu_d_words;
    wire [MEM_ADDR_WIDTH-1:0] dfu_a_base, dfu_b_base, dfu_d_base;
    wire                   dpu_in_valid;
    wire [2:0]             dpu_op;
    wire                   dpu_first, dpu_last, dpu_a_load, dpu_bcast_a;
    wire [LANES-1:0]       dpu_mask;
    wire                   wait_ready, wait_pending, wait_busy;
    wire                   st_go;

    // instruction fetch: combinational read of the instruction memory
    wire [INSTR_IDX_W-1:0]        instr_addr;
    wire [C_S_AXI_DATA_WIDTH-1:0] instr_data = instr_mem[instr_addr];

    // DMA programming values come straight from the AGU's latched descriptors.
    // bytes = words * (MEM_DATA_WIDTH/8)
    wire [C_M_AXI_DATA_WIDTH-1:0] cha_dma_len = {{(C_M_AXI_DATA_WIDTH-WORDS_W-BYTES_LOG2){1'b0}}, cha_words, {BYTES_LOG2{1'b0}}};
    wire [C_M_AXI_DATA_WIDTH-1:0] chb_dma_len = {{(C_M_AXI_DATA_WIDTH-WORDS_W-BYTES_LOG2){1'b0}}, chb_words, {BYTES_LOG2{1'b0}}};
    wire [C_M_AXI_DATA_WIDTH-1:0] st_dma_len  = {{(C_M_AXI_DATA_WIDTH-WORDS_W-BYTES_LOG2){1'b0}}, st_words,  {BYTES_LOG2{1'b0}}};

    // fill -> compute -> drain + write, all started by the instructions:
    //   VLOAD / VLOAD_PAIR -> cha_start / chb_start (input buffer + read DMA)
    //   VADD / VSUB        -> DFU walks the BRAM addresses, DPU computes
    //   VSTORE             -> st_start (output buffer drains and write DMA starts)
    // All starts are the registered pulses, so the AGU's latched word counts
    // are already valid when the buffers and cfg masters sample them.
    wire in_xfer_start   = cha_start;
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
        .clr_err      (proc_clr_err),
        .inst_count   (inst_count_reg),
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

    // The descriptor table and the DMA issue engine live in the AGU.
    AGU #(
        .ADDR_WIDTH     (C_M_AXI_ADDR_WIDTH),
        .DESC_ID_W      (TAB_ID_W),
        .MEM_ADDR_WIDTH (MEM_ADDR_WIDTH),
        .DATA_WIDTH     (MEM_DATA_WIDTH),
        .LANE_W         (LANE_W)
    ) u_agu (
        .clk           (s_axi_aclk),
        .rst_n         (s_axi_aresetn),

        .cfg_we        (cfg_we),
        .cfg_desc      (cfg_desc),
        .cfg_field     (cfg_field),
        .cfg_value     (cfg_value),
        .cfg_dpool     (cfg_dpool),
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
        .wait_desc       (wait_desc),

        .cha_ddr_base  (cha_ddr_base),
        .cha_words     (cha_words),
        .chb_ddr_base  (chb_ddr_base),
        .chb_words     (chb_words),
        .st_ddr_base   (st_ddr_base),
        .st_words      (st_words),

        .cha_base      (cha_base),
        .chb_base      (chb_base),
        .st_base       (st_base),

        .look_a        (comp_a),
        .look_b        (comp_b),
        .look_d        (comp_dst),
        .la_valid      (la_valid),
        .la_ready      (la_ready),
        .la_pending    (la_pending),
        .la_sbusy      (la_sbusy),
        .la_computing  (la_computing),
        .la_pool       (la_pool),
        .la_base       (la_base),
        .la_rows       (la_rows),
        .la_cols       (la_cols),
        .la_words      (la_words),
        .lb_valid      (lb_valid),
        .lb_ready      (lb_ready),
        .lb_pending    (lb_pending),
        .lb_sbusy      (lb_sbusy),
        .lb_computing  (lb_computing),
        .lb_pool       (lb_pool),
        .lb_base       (lb_base),
        .lb_rows       (lb_rows),
        .lb_cols       (lb_cols),
        .lb_words      (lb_words),
        .ld_pending    (ld_pending),
        .ld_busy       (ld_busy),
        .ld_sbusy      (ld_sbusy),
        .ld_lbase      (ld_lbase),
        .ld_dpool      (ld_dpool),
        .ld_words      (ld_words),
        .ld_oob        (ld_oob),
        .hold_words    (hold_words),
        .comp_hold     (comp_hold),
        .sz_go         (sz_go),
        .sz_dst        (sz_dst),
        .sz_rows       (sz_rows),
        .sz_cols       (sz_cols),
        .dfu_go        (compute_start),
        .dfu_go_dst    (dfu_go_dst),
        .dfu_go_rows   (dfu_go_rows),
        .dfu_go_cols   (dfu_go_cols),
        .dfu_go_words  (dfu_go_words),
        .dfu_wr_pool   (wr_pool),
        .cha_busy      (cha_busy),
        .chb_busy      (chb_busy),
        .dfu_done      (compute_done),
        .dfu_done_dst  (dfu_done_dst),
        .dfu_busy      (compute_busy),
        .dfu_a_base    (dfu_a_base),
        .dfu_a_words   (dfu_a_words),
        .dfu_b_base    (dfu_b_base),
        .dfu_b_words   (dfu_b_words),
        .dfu_d_base    (dfu_d_base),
        .dfu_d_words   (dfu_d_words),

        .cha_start     (cha_start),
        .chb_start     (chb_start),
        .st_go         (st_go),
        .st_start      (st_start),

        .in_a_done     (in_xfer_done),
        .in_b_done     (in_b_xfer_done),
        .dma_a_done    (rd_done),
        .dma_b_done    (rdb_done),
        .wr_done       (wr_done),

        .any_pending   (any_pending),
        .any_busy      (agu_any_busy),
        .wait_ready    (wait_ready),
        .wait_pending  (wait_pending),
        .wait_busy     (wait_busy)
    );

    // the program is not finished while a store or a compute is still running
    assign any_busy = agu_any_busy || compute_busy;

    integer j;
    always @(posedge s_axi_aclk) begin
        if (!s_axi_aresetn) begin
            cap_cnt         <= 4'd0;
            axi_awready     <= 1'b0;
            axi_wready      <= 1'b0;
            axi_bvalid      <= 1'b0;
            axi_bresp       <= 2'b00;
            inst_count_reg  <= '0;
            for (j = 0; j < RX_CAP_N; j = j + 1)
                rx_capture_reg[j] <= '0;
        end else begin
            // single-beat write handshake
            if (!axi_awready && s_axi_awvalid && s_axi_wvalid) begin
                axi_awready <= 1'b1;
                axi_wready  <= 1'b1;
            end else begin
                axi_awready <= 1'b0;
                axi_wready  <= 1'b0;
            end

            if (csr_wr_en) begin
                case (waddr_idx)
                    CSR_PROC_INST_COUNT: inst_count_reg <= s_axi_wdata[CNT_W-1:0];
                    default: ; // PROC_CTRL is decoded into proc_start / proc_clr_err above
                endcase
            end

            // RX capture: low 32 bits of the first RX_CAP_N accepted beats of input A
            // go to rx_capture_reg[]; cleared whenever a channel-A load starts
            if (cha_start) begin
                cap_cnt <= 4'd0;
                for (j = 0; j < RX_CAP_N; j = j + 1)
                    rx_capture_reg[j] <= '0;
            end else if (s_axis_rd_tvalid && s_axis_rd_tready && cap_cnt < RX_CAP_N) begin
                rx_capture_reg[cap_cnt[2:0]] <= s_axis_rd_tdata[31:0];
                cap_cnt <= cap_cnt + 4'd1;
            end

            // write response
            if (wr_en && !axi_bvalid) begin
                axi_bvalid <= 1'b1;
                axi_bresp  <= 2'b00;
            end else if (s_axi_bready && axi_bvalid) begin
                axi_bvalid <= 1'b0;
            end
        end
    end

    // Instruction memory write port (no reset: software loads it before START;
    // writes are ignored while the processor is BUSY, see instr_wr_en).
    always @(posedge s_axi_aclk) begin
        if (instr_wr_en)
            instr_mem[waddr_idx[INSTR_IDX_W-1:0]] <= s_axi_wdata;
    end

    // ------------------------------------------------------------------
    // Debug status snapshot (read-only, 0x2C): a software-visible stand-in
    // for an ILA, since every handshake point worth probing is bundled
    // into one register. bit layout:
    //   0  s_axis_rd_tready   4  rd_busy   8  wr_busy   12 in_xfer_done
    //   1  s_axis_rd_tvalid   5  rd_done   9  wr_done    13 out_xfer_done
    //   2  m_axis_wr_tvalid   6  rd_error 10  wr_error   14 compute_busy
    //   3  m_axis_wr_tready   7  (rsvd)   11  (rsvd)     15 compute_done
    //   [18:16] rd_dbg_state (axil_dma_cfg_master FSM, read DMA)
    //   [22:20] wr_dbg_state (axil_dma_cfg_master FSM, write DMA)
    // ------------------------------------------------------------------
    wire [C_S_AXI_DATA_WIDTH-1:0] debug_status = {
        10'b0,
        wr_dbg_state,                 // [22:20]
        rd_dbg_state,                 // [18:16]
        compute_done, compute_busy, out_xfer_done, in_xfer_done, // [15:12]
        1'b0, wr_error, wr_done, wr_busy,                        // [11:8]
        1'b0, rd_error, rd_done, rd_busy,                        // [7:4]
        m_axis_wr_tready, m_axis_wr_tvalid, s_axis_rd_tvalid, s_axis_rd_tready // [3:0]
    };

    // ------------------------------------------------------------------
    // AXI4-Lite slave read channel
    // ------------------------------------------------------------------
    reg axi_arready, axi_rvalid;
    reg [C_S_AXI_DATA_WIDTH-1:0] axi_rdata;

    assign s_axi_arready = axi_arready;
    assign s_axi_rvalid  = axi_rvalid;
    assign s_axi_rdata   = axi_rdata;
    assign s_axi_rresp   = 2'b00;

    wire [WORD_IDX_W-1:0]                       raddr_idx       = s_axi_araddr[BLOCK_SEL_LSB-1:2];
    wire [C_S_AXI_ADDR_WIDTH-BLOCK_SEL_LSB-1:0] raddr_block     = s_axi_araddr[C_S_AXI_ADDR_WIDTH-1:BLOCK_SEL_LSB];
    wire [WORD_IDX_W-1:0]                       rx_capture_idx  = raddr_idx - CSR_RX_CAPTURE;

    reg [C_S_AXI_DATA_WIDTH-1:0] rdata_mux;
    always @(*) begin
        rdata_mux = '0;   // reserved words and unmapped blocks read as 0
        if (raddr_block == BLOCK_CSR) begin
            case (raddr_idx)
                CSR_RD_DMA_SR       : rdata_mux = rd_dma_sr;
                CSR_WR_DMA_SR       : rdata_mux = wr_dma_sr;
                CSR_RDB_DMA_SR      : rdata_mux = rdb_dma_sr;
                CSR_DEBUG_STATUS    : rdata_mux = debug_status;
                CSR_PROC_STATUS     : rdata_mux = {{(C_S_AXI_DATA_WIDTH-4){1'b0}}, proc_error, proc_done, proc_busy, !proc_busy};
                CSR_PROC_INST_COUNT : rdata_mux = inst_count_reg;
                CSR_PROC_PC         : rdata_mux = proc_pc;
                CSR_PROC_ERR_CODE   : rdata_mux = proc_err_code;
                default: begin
                    if (raddr_idx >= CSR_RX_CAPTURE && rx_capture_idx < RX_CAP_N)
                        rdata_mux = rx_capture_reg[rx_capture_idx[2:0]];
                end
            endcase
        end else if (raddr_block == BLOCK_INSTR && raddr_idx < INSTRUCTION_COUNT) begin
            rdata_mux = instr_mem[raddr_idx[INSTR_IDX_W-1:0]];
        end
    end

    always @(posedge s_axi_aclk) begin
        if (!s_axi_aresetn) begin
            axi_arready <= 1'b0;
            axi_rvalid  <= 1'b0;
            axi_rdata   <= '0;
        end else begin
            if (!axi_arready && s_axi_arvalid) begin
                axi_arready <= 1'b1;
                axi_rdata   <= rdata_mux;
                axi_rvalid  <= 1'b1;
            end else begin
                axi_arready <= 1'b0;
                if (axi_rvalid && s_axi_rready)
                    axi_rvalid <= 1'b0;
            end
        end
    end

    // ------------------------------------------------------------------
    // memory_design: input_buffer (filled from S_AXIS) / output_buffer
    // (drained to M_AXIS), plus the compute-core side ports used below.
    // ------------------------------------------------------------------
    wire [MEM_ADDR_WIDTH-1:0] core_in_addr;
    wire [MEM_DATA_WIDTH-1:0] core_in_data;
    wire [MEM_ADDR_WIDTH-1:0] core_in_b_addr;
    wire [MEM_DATA_WIDTH-1:0] core_in_b_data;
    wire                      core_out_we;
    wire [MEM_ADDR_WIDTH-1:0] core_out_addr;
    wire [MEM_DATA_WIDTH-1:0] core_out_data;

    // the DFU generates the BRAM addresses of the running compute (slot base included)

    memory_design #(
        .ADDR_WIDTH (MEM_ADDR_WIDTH),
        .DATA_WIDTH (MEM_DATA_WIDTH)
    ) u_memory_design (
        .clk            (s_axi_aclk),
        .rst_n          (s_axi_aresetn),

        .s_axis_tdata   (s_axis_rd_tdata),
        .s_axis_tkeep   (s_axis_rd_tkeep),
        .s_axis_tvalid  (s_axis_rd_tvalid),
        .s_axis_tready  (s_axis_rd_tready),
        .s_axis_tlast   (s_axis_rd_tlast),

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

        .in_xfer_len    (cha_words),
        .in_xfer_base   (cha_base),
        .in_xfer_start  (in_xfer_start),
        .in_xfer_done   (in_xfer_done),

        .in_b_xfer_len   (chb_words),
        .in_b_xfer_base  (chb_base),
        .in_b_xfer_start (in_b_xfer_start),
        .in_b_xfer_done  (in_b_xfer_done),

        .out_xfer_len   (st_words),
        .out_xfer_base  (st_base),
        .out_xfer_start (out_xfer_start),
        .out_xfer_done  (out_xfer_done),

        .core_in_addr   (core_in_addr),
        .core_in_data   (core_in_data),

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
        .ld_oob         (ld_oob),
        .comp_hold      (comp_hold),
        .su_busy        (cfg_busy),
        .cha_busy       (cha_busy),
        .chb_busy       (chb_busy),

        .sz_go          (sz_go),
        .sz_dst         (sz_dst),
        .sz_rows        (sz_rows),
        .sz_cols        (sz_cols),
        .hold_words     (hold_words),
        .wr_pool        (wr_pool),
        .go             (compute_start),
        .go_dst         (dfu_go_dst),
        .go_rows        (dfu_go_rows),
        .go_cols        (dfu_go_cols),
        .go_words       (dfu_go_words),
        .done           (compute_done),
        .done_dst       (dfu_done_dst),
        .busy           (compute_busy),
        .a_base         (dfu_a_base),
        .a_words        (dfu_a_words),
        .b_base         (dfu_b_base),
        .b_words        (dfu_b_words),
        .d_base         (dfu_d_base),
        .d_words        (dfu_d_words),

        .rd_a_addr      (core_in_addr),
        .rd_b_addr      (core_in_b_addr),
        .wr_addr        (core_out_addr),

        .dpu_in_valid   (dpu_in_valid),
        .dpu_op         (dpu_op),
        .dpu_first      (dpu_first),
        .dpu_last       (dpu_last),
        .dpu_a_load     (dpu_a_load),
        .dpu_bcast_a    (dpu_bcast_a),
        .dpu_mask       (dpu_mask),
        .dpu_out_valid  (core_out_we)
    );

    // ------------------------------------------------------------------
    // DPU: pure datapath, out = A (op) B. Reads input_buffer / input_buffer_b
    // via core_in_*, writes output_buffer via core_out_*; addresses and
    // timing come from the DFU. A word is four independent 16-bit lanes.
    // ------------------------------------------------------------------
    DPU #(
        .DATA_WIDTH (MEM_DATA_WIDTH),
        .LANE_W     (LANE_W)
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
        .a         (core_in_data),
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
        .status_reg     (rd_dma_sr),
        .dbg_state      (rd_dbg_state),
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
        .status_reg     (rdb_dma_sr),
        .dbg_state      (rdb_dbg_state),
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
        .status_reg     (wr_dma_sr),
        .dbg_state      (wr_dbg_state),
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
