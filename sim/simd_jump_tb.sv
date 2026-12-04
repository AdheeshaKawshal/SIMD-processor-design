`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Testbench: SIMD_wrapper, full flow, only for the JUMP instruction and the PS handshake (GO)
//
// Same environment as simd_program_tb (PS = AXI-Lite master, three behavioural DMA models with random
// stalls, DRAM array, the project's blk_mem_gen IPs, monitors on the output stream and the internal
// modules), but the only things tested are:
//
//   JUMP target, wait   (opcode 11110, wait = bit 26, target = bits [9:0])
//     wait = 0   pc = target at once
//     wait = 1   drain, raise DONE (BUSY stays 1), wait for PROC_CTRL.GO (bit 1), consume it, jump
//   PROC_CTRL.GO        sticky until a wait consumes it, ignored while the decoder is idle,
//                       the GO write clears DONE on the same clock edge
//
//   test_jump_plain   JUMP without wait skips an illegal instruction; a GO while idle is ignored
//   test_jump_sync    program: setup once, then loop { VLOAD_PAIR, VADD, VSTORE, JUMP loop,wait }
//                     PS model per round: see DONE (status BUSY and DONE both set), check the result in DRAM,
//                     write new random input, write GO, DONE must be clear when the GO write returns, wait for
//                     DONE again. Checks the number of computes (no round without a GO) and go_pend.
//                     early_go: the first GO is written right after START, before the program reaches the
//                     wait; it must be remembered, so the first wait passes without DONE.
//   test_err          JUMP target beyond the program (with and without the wait bit): ERR_OVERRUN
//
//   The sync loop never ends by itself, so each loop test ends with a reset (recover_reset).
//   Cycle-accurate decoder-only checks of the same instruction: sim/decoder_jump_tb.sv.
//
// Uses the project's blk_mem_gen_0/1/2 IPs (blk_mem_gen_2 = same settings as _0).
//////////////////////////////////////////////////////////////////////////////////

// =============================================================================
// MM2S (read) DMA model: AXI-Lite config slave + AXI-Stream source
// =============================================================================
module mm2s_dma_model #(
    parameter [31:0] CR_OFF  = 32'h00,
    parameter [31:0] SR_OFF  = 32'h04,
    parameter [31:0] SA_OFF  = 32'h18,
    parameter [31:0] LEN_OFF = 32'h28,
    parameter        NAME    = "mm2s"
)(
    input  logic        clk,
    input  logic        rst_n,
    input  int          p_gap,      // % chance of a tvalid bubble before each beat
    input  int          p_lite,     // % chance an AXI-Lite ready is low in a cycle

    input  logic [31:0] awaddr, input logic awvalid, output logic awready,
    input  logic [31:0] wdata,  input logic [3:0] wstrb, input logic wvalid, output logic wready,
    output logic [1:0]  bresp,  output logic bvalid, input logic bready,
    input  logic [31:0] araddr, input logic arvalid, output logic arready,
    output logic [31:0] rdata,  output logic [1:0] rresp, output logic rvalid, input logic rready,

    output logic [63:0] tdata,
    output logic [7:0]  tkeep,
    output logic        tvalid,
    input  logic        tready,
    output logic        tlast
);
    function automatic bit rnd(input int pct);
        return ($urandom_range(0, 99) < pct);
    endfunction

    logic [31:0] cr_q, sa_q, sr_q;
    logic [31:0] aw_q, w_q;
    logic        aw_got, w_got;
    logic        running;
    int          total, sent;

    always @(posedge clk) begin
        if (!rst_n) begin
            awready <= 0; wready <= 0; bvalid <= 0; bresp <= 0;
            arready <= 0; rvalid <= 0; rresp <= 0; rdata <= 0;
            aw_got <= 0; w_got <= 0; aw_q <= 0; w_q <= 0;
            cr_q <= 0; sa_q <= 0; sr_q <= 32'h1; running <= 0;
            tvalid <= 0; tdata <= 0; tkeep <= 0; tlast <= 0;
            total = 0; sent = 0;
        end else begin
            // ---------------- AXI-Lite slave ----------------
            awready <= !rnd(p_lite);
            wready  <= !rnd(p_lite);
            arready <= !rnd(p_lite);

            if (awvalid && awready) begin aw_q <= awaddr; aw_got <= 1; end
            if (wvalid  && wready ) begin w_q  <= wdata;  w_got  <= 1; end

            if (aw_got && w_got && !bvalid) begin
                aw_got <= 0; w_got <= 0; bvalid <= 1; bresp <= 0;
                case (aw_q)
                    CR_OFF: cr_q <= w_q;
                    SA_OFF: sa_q <= w_q;
                    LEN_OFF: begin
                        if (!cr_q[0])               $display("[%0t] %0s: WARNING LENGTH written before CR run bit", $time, NAME);
                        if (running)                simd_jump_tb.fail($sformatf("%0s: LENGTH written while a transfer is running", NAME));
                        if (w_q == 0 || w_q[2:0] != 0) simd_jump_tb.fail($sformatf("%0s: bad LENGTH %0d bytes", NAME, w_q));
                        total = w_q >> 3;
                        sent  = 0;
                        running <= 1;
                        sr_q    <= 0;                  // busy: IDLE bit low until the stream is finished
                        $display("[%0t] %0s: transfer start  sa=0x%08h  %0d bytes (%0d words)", $time, NAME, sa_q, w_q, w_q >> 3);
                    end
                    default: simd_jump_tb.fail($sformatf("%0s: write to unknown register 0x%02h", NAME, aw_q));
                endcase
            end
            if (bvalid && bready) bvalid <= 0;

            if (arvalid && arready && !rvalid) begin
                rvalid <= 1; rresp <= 0;
                rdata  <= (araddr == SR_OFF) ? sr_q : 32'h0;
            end
            if (rvalid && rready) rvalid <= 0;

            // ---------------- AXI-Stream source ----------------
            if (running) begin
                if (tvalid && tready) begin
                    sent = sent + 1;
                    tvalid <= 0;
                end
                if (!tvalid || tready) begin           // slot free: bubble or next word
                    if (sent == total) begin
                        running <= 0;
                        tvalid  <= 0;
                        tlast   <= 0;
                        sr_q    <= 32'h0000_1002;      // IDLE + IOC
                        $display("[%0t] %0s: transfer done   (%0d words sent)", $time, NAME, sent);
                    end else if (rnd(p_gap)) begin
                        tvalid <= 0;
                        tdata  <= {$urandom, $urandom};   // garbage while invalid
                        tlast  <= $urandom;
                        tkeep  <= $urandom;
                    end else begin
                        tvalid <= 1;
                        tdata  <= simd_jump_tb.dma_get_beat((sa_q >> 3) + sent);
                        tkeep  <= 8'hFF;
                        tlast  <= (sent == total - 1);
                    end
                end
            end
        end
    end
endmodule

// =============================================================================
// S2MM (write) DMA model: AXI-Lite config slave + AXI-Stream sink
// =============================================================================
module s2mm_dma_model #(
    parameter [31:0] CR_OFF  = 32'h30,
    parameter [31:0] SR_OFF  = 32'h34,
    parameter [31:0] DA_OFF  = 32'h48,
    parameter [31:0] LEN_OFF = 32'h58,
    parameter        NAME    = "s2mm"
)(
    input  logic        clk,
    input  logic        rst_n,
    input  int          p_ready_lo, // % chance tready is low in a cycle
    input  int          p_lite,     // % chance an AXI-Lite ready is low in a cycle

    input  logic [31:0] awaddr, input logic awvalid, output logic awready,
    input  logic [31:0] wdata,  input logic [3:0] wstrb, input logic wvalid, output logic wready,
    output logic [1:0]  bresp,  output logic bvalid, input logic bready,
    input  logic [31:0] araddr, input logic arvalid, output logic arready,
    output logic [31:0] rdata,  output logic [1:0] rresp, output logic rvalid, input logic rready,

    input  logic [63:0] tdata,
    input  logic [7:0]  tkeep,
    input  logic        tvalid,
    output logic        tready,
    input  logic        tlast
);
    function automatic bit rnd(input int pct);
        return ($urandom_range(0, 99) < pct);
    endfunction

    logic [31:0] cr_q, da_q, sr_q;
    logic [31:0] aw_q, w_q;
    logic        aw_got, w_got;
    logic        running;
    logic        fin;
    int          total, recv;

    always @(posedge clk) begin
        if (!rst_n) begin
            awready <= 0; wready <= 0; bvalid <= 0; bresp <= 0;
            arready <= 0; rvalid <= 0; rresp <= 0; rdata <= 0;
            aw_got <= 0; w_got <= 0; aw_q <= 0; w_q <= 0;
            cr_q <= 0; da_q <= 0; sr_q <= 32'h1; running <= 0;
            tready <= 0; fin = 0;
            total = 0; recv = 0;
        end else begin
            // ---------------- AXI-Lite slave ----------------
            awready <= !rnd(p_lite);
            wready  <= !rnd(p_lite);
            arready <= !rnd(p_lite);

            if (awvalid && awready) begin aw_q <= awaddr; aw_got <= 1; end
            if (wvalid  && wready ) begin w_q  <= wdata;  w_got  <= 1; end

            if (aw_got && w_got && !bvalid) begin
                aw_got <= 0; w_got <= 0; bvalid <= 1; bresp <= 0;
                case (aw_q)
                    CR_OFF: cr_q <= w_q;
                    DA_OFF: da_q <= w_q;
                    LEN_OFF: begin
                        if (!cr_q[0])               $display("[%0t] %0s: WARNING LENGTH written before CR run bit", $time, NAME);
                        if (running)                simd_jump_tb.fail($sformatf("%0s: LENGTH written while a transfer is running", NAME));
                        if (w_q == 0 || w_q[2:0] != 0) simd_jump_tb.fail($sformatf("%0s: bad LENGTH %0d bytes", NAME, w_q));
                        total = w_q >> 3;
                        recv  = 0;
                        running <= 1;
                        sr_q    <= 0;
                        $display("[%0t] %0s: transfer start  da=0x%08h  %0d bytes (%0d words)", $time, NAME, da_q, w_q, w_q >> 3);
                    end
                    default: simd_jump_tb.fail($sformatf("%0s: write to unknown register 0x%02h", NAME, aw_q));
                endcase
            end
            if (bvalid && bready) bvalid <= 0;

            if (arvalid && arready && !rvalid) begin
                rvalid <= 1; rresp <= 0;
                rdata  <= (araddr == SR_OFF) ? sr_q : 32'h0;
            end
            if (rvalid && rready) rvalid <= 0;

            // ---------------- AXI-Stream sink ----------------
            fin = 0;
            if (running) begin
                if (tvalid && tready) begin
                    if (recv >= total) begin
                        simd_jump_tb.fail($sformatf("%0s: more beats than the programmed length", NAME));
                    end else begin
                        simd_jump_tb.dma_put_beat((da_q >> 3) + recv, tdata);
                        if (tkeep !== 8'hFF)
                            simd_jump_tb.fail($sformatf("%0s: beat %0d tkeep=%b, expected all ones", NAME, recv, tkeep));
                        if (tlast !== (recv == total - 1))
                            simd_jump_tb.fail($sformatf("%0s: beat %0d of %0d tlast=%b", NAME, recv, total, tlast));
                    end
                    recv = recv + 1;
                    if (tlast || recv >= total) begin
                        fin = 1;
                        running <= 0;
                        sr_q    <= 32'h0000_1002;
                        $display("[%0t] %0s: transfer done   (%0d words received)", $time, NAME, recv);
                    end
                end
                tready <= !fin && !rnd(p_ready_lo);
            end else begin
                tready <= 0;                               // not programmed: DMA is not ready
            end
        end
    end
endmodule

// =============================================================================
// Testbench top
// =============================================================================
module simd_jump_tb;

    localparam CLK_PERIOD = 10;

    // ---- word geometry: everything follows from the element width, the BRAM word width and the DMA beat width ----
    localparam int LANE_W = 16;                        // element width
    localparam int CORE_W = 256;                       // BRAM word width
    localparam int DMA_W  = 64;                        // AXI-Stream beat width of the DMAs
    localparam int LANES  = CORE_W / LANE_W;           // elements per BRAM word
    localparam int RATIO  = CORE_W / DMA_W;            // DMA beats per BRAM word
    localparam int WB     = CORE_W / 8;                // bytes per BRAM word
    typedef logic [CORE_W-1:0] cw_t;                   // one BRAM word
    localparam cw_t GUARD = {(CORE_W/32){32'hDEAD_BEEF}};   // pre-fill of the result regions

    // ---- DRAM model: an array of BRAM words (the DMA models cut a word into RATIO beats), byte addresses below.
    //      A "word" in this testbench is always one BRAM word (LANES elements, WB bytes); the byte addresses and
    //      offsets are 4x the 4-lane ones, so every test keeps its word counts, bases and padding pattern.
    //      Column counts in the test names are the 4-lane ones; the calls use the same pattern in LANES terms.
    localparam int DRAM_WORDS = 16384;                 // 16384 words = 512 KB
    localparam [31:0] A_BASE = 32'h0000_0000;
    localparam [31:0] B_BASE = 32'h0001_0000;
    localparam [31:0] R_BASE = 32'h0002_0000;
    localparam [31:0] E_BASE = 32'h0004_0000;          // extra operands of the chained / written-back tests
    localparam int    SCR_W  = 12288;                  // DRAM word of a scratch area (expected intermediate results)
    cw_t dram [0:DRAM_WORDS-1];

    // one DMA beat of the DRAM model (beat index = byte address / 8)
    function automatic logic [DMA_W-1:0] dma_get_beat(input int bi);
        return dram[bi / RATIO][(bi % RATIO) * DMA_W +: DMA_W];
    endfunction
    task automatic dma_put_beat(input int bi, input logic [DMA_W-1:0] d);
        dram[bi / RATIO][(bi % RATIO) * DMA_W +: DMA_W] = d;
    endtask

    // ---- CSR byte addresses ----
    localparam [15:0] CSR_PROC_CTRL   = 16'h0080;      // bit0 START, bit1 GO, bit3 CLR_ERR
    localparam [15:0] CSR_PROC_STATUS = 16'h0084;      // bit0 IDLE, bit1 BUSY, bit2 DONE, bit3 ERROR
    localparam [15:0] CSR_INST_COUNT  = 16'h0088;
    localparam [15:0] CSR_PROC_PC     = 16'h008C;
    localparam [15:0] CSR_ERR_CODE    = 16'h0090;
    localparam [15:0] INSTR_BASE      = 16'h0800;

    // ---- opcodes / pools (architecture/simd_memory_isa.md) ----
    localparam [4:0] OP_VADD = 5'b00000, OP_VSUB = 5'b00001,     // vector ops: flat over the footprint
                     OP_MADD = 5'b00010, OP_MSUB = 5'b00011,     // matrix ops: row by row, padding lanes = 0
                     OP_VMUL = 5'b00101,                         // element-wise product; bit 14 = scalar srcA (VMUL.S)
                     OP_VDOT = 5'b00110,                         // dot product, one 16-bit scalar
                     OP_MMUL = 5'b00100,                         // matrix multiply C = A x B
                     OP_RESERVED_UNIMPL = 5'b00111, // reserved compute opcode, not implemented: illegal opcode
                     OP_ILLEGAL_UNIMPL  = 5'b01000, // reserved compute opcode, not implemented: illegal opcode
                     OP_SET_DDR_HI  = 5'b10000, OP_SET_DDR_LO  = 5'b10001, OP_SET_SHAPE = 5'b10100,
                     OP_SET_LBASE   = 5'b10010,
                     OP_SET_STRIDE  = 5'b10011,
                     OP_SET_SCALAR_UNIMPL = 5'b10101, // SET_SCALAR_HI is not implemented: illegal opcode
                     OP_VLOAD       = 5'b11000, OP_VLOAD_PAIR  = 5'b11001, OP_VSTORE    = 5'b11010,
                     OP_WAIT        = 5'b11101,
                     OP_JUMP        = 5'b11110;   // pc = target; bit 26 = wait for the PS trigger (GO) first
    localparam [1:0] POOL_A = 2'b00, POOL_B = 2'b01, POOL_R = 2'b10;

    // fixed-point format of the data and the narrowing of a product / sum: must equal the FRAC_BITS and
    // ROUND_EN parameters of the DUT (default 15 = Q1.15, rounding on: add 0.5, then drop the low bits)
    localparam int FRAC_BITS = 15;
    localparam int ROUND_EN  = 1;
    localparam logic signed [47:0] RND = ((ROUND_EN != 0) && (FRAC_BITS > 0)) ? (48'sd1 <<< (FRAC_BITS > 0 ? FRAC_BITS - 1 : 0)) : 48'sd0;

    // ---- clock / reset ----
    logic clk = 0, rstn = 0;
    always #(CLK_PERIOD/2) clk = ~clk;

    // ---- random-behaviour knobs (percent per cycle) ----
    int p_src_gap = 0;     // read DMAs: chance of a tvalid bubble before each beat
    int p_sink_lo = 0;     // write DMA: chance tready is low in a cycle
    int p_lite    = 0;     // all DMAs: chance an AXI-Lite ready is low in a cycle

    // ---- DUT-side signals ----
    logic [15:0] s_awaddr = 0; logic s_awvalid = 0; wire s_awready;
    logic [31:0] s_wdata  = 0; logic s_wvalid  = 0; wire s_wready;
    wire  [1:0]  s_bresp;      wire  s_bvalid;      logic s_bready = 1;
    logic [15:0] s_araddr = 0; logic s_arvalid = 0; wire s_arready;
    wire  [31:0] s_rdata;      wire [1:0] s_rresp;  wire s_rvalid;  logic s_rready = 1;

    // read DMA A
    wire [31:0] rd_awaddr; wire rd_awvalid; wire rd_awready;
    wire [31:0] rd_wdata;  wire [3:0] rd_wstrb; wire rd_wvalid; wire rd_wready;
    wire [1:0]  rd_bresp;  wire rd_bvalid; wire rd_bready;
    wire [31:0] rd_araddr; wire rd_arvalid; wire rd_arready;
    wire [31:0] rd_rdata;  wire [1:0] rd_rresp; wire rd_rvalid; wire rd_rready;
    wire [DMA_W-1:0] rd_tdata;  wire [DMA_W/8-1:0] rd_tkeep; wire rd_tvalid; wire rd_tready; wire rd_tlast;

    // read DMA B
    wire [31:0] rdb_awaddr; wire rdb_awvalid; wire rdb_awready;
    wire [31:0] rdb_wdata;  wire [3:0] rdb_wstrb; wire rdb_wvalid; wire rdb_wready;
    wire [1:0]  rdb_bresp;  wire rdb_bvalid; wire rdb_bready;
    wire [31:0] rdb_araddr; wire rdb_arvalid; wire rdb_arready;
    wire [31:0] rdb_rdata;  wire [1:0] rdb_rresp; wire rdb_rvalid; wire rdb_rready;
    wire [DMA_W-1:0] rdb_tdata;  wire [DMA_W/8-1:0] rdb_tkeep; wire rdb_tvalid; wire rdb_tready; wire rdb_tlast;

    // write DMA
    wire [31:0] wr_awaddr; wire wr_awvalid; wire wr_awready;
    wire [31:0] wr_wdata;  wire [3:0] wr_wstrb; wire wr_wvalid; wire wr_wready;
    wire [1:0]  wr_bresp;  wire wr_bvalid; wire wr_bready;
    wire [31:0] wr_araddr; wire wr_arvalid; wire wr_arready;
    wire [31:0] wr_rdata;  wire [1:0] wr_rresp; wire wr_rvalid; wire wr_rready;
    wire [DMA_W-1:0] wr_tdata;  wire [DMA_W/8-1:0] wr_tkeep; wire wr_tvalid; wire wr_tready; wire wr_tlast;

    SIMD_wrapper #(.INSTRUCTION_COUNT(64), .LANE_W(LANE_W), .CORE_WIDTH(CORE_W), .DMA_WIDTH(DMA_W)) dut (
        .s_axi_aclk(clk), .s_axi_aresetn(rstn),
        .s_axi_awaddr(s_awaddr), .s_axi_awprot(3'b0), .s_axi_awvalid(s_awvalid), .s_axi_awready(s_awready),
        .s_axi_wdata(s_wdata), .s_axi_wstrb(4'hF), .s_axi_wvalid(s_wvalid), .s_axi_wready(s_wready),
        .s_axi_bresp(s_bresp), .s_axi_bvalid(s_bvalid), .s_axi_bready(s_bready),
        .s_axi_araddr(s_araddr), .s_axi_arprot(3'b0), .s_axi_arvalid(s_arvalid), .s_axi_arready(s_arready),
        .s_axi_rdata(s_rdata), .s_axi_rresp(s_rresp), .s_axi_rvalid(s_rvalid), .s_axi_rready(s_rready),

        .m_axi_rd_awaddr(rd_awaddr), .m_axi_rd_awvalid(rd_awvalid), .m_axi_rd_awready(rd_awready),
        .m_axi_rd_wdata(rd_wdata), .m_axi_rd_wstrb(rd_wstrb), .m_axi_rd_wvalid(rd_wvalid), .m_axi_rd_wready(rd_wready),
        .m_axi_rd_bresp(rd_bresp), .m_axi_rd_bvalid(rd_bvalid), .m_axi_rd_bready(rd_bready),
        .m_axi_rd_araddr(rd_araddr), .m_axi_rd_arvalid(rd_arvalid), .m_axi_rd_arready(rd_arready),
        .m_axi_rd_rdata(rd_rdata), .m_axi_rd_rresp(rd_rresp), .m_axi_rd_rvalid(rd_rvalid), .m_axi_rd_rready(rd_rready),
        .s_axis_rd_tdata(rd_tdata), .s_axis_rd_tkeep(rd_tkeep), .s_axis_rd_tvalid(rd_tvalid),
        .s_axis_rd_tready(rd_tready), .s_axis_rd_tlast(rd_tlast),

        .m_axi_rdb_awaddr(rdb_awaddr), .m_axi_rdb_awvalid(rdb_awvalid), .m_axi_rdb_awready(rdb_awready),
        .m_axi_rdb_wdata(rdb_wdata), .m_axi_rdb_wstrb(rdb_wstrb), .m_axi_rdb_wvalid(rdb_wvalid), .m_axi_rdb_wready(rdb_wready),
        .m_axi_rdb_bresp(rdb_bresp), .m_axi_rdb_bvalid(rdb_bvalid), .m_axi_rdb_bready(rdb_bready),
        .m_axi_rdb_araddr(rdb_araddr), .m_axi_rdb_arvalid(rdb_arvalid), .m_axi_rdb_arready(rdb_arready),
        .m_axi_rdb_rdata(rdb_rdata), .m_axi_rdb_rresp(rdb_rresp), .m_axi_rdb_rvalid(rdb_rvalid), .m_axi_rdb_rready(rdb_rready),
        .s_axis_rdb_tdata(rdb_tdata), .s_axis_rdb_tkeep(rdb_tkeep), .s_axis_rdb_tvalid(rdb_tvalid),
        .s_axis_rdb_tready(rdb_tready), .s_axis_rdb_tlast(rdb_tlast),

        .m_axi_wr_awaddr(wr_awaddr), .m_axi_wr_awvalid(wr_awvalid), .m_axi_wr_awready(wr_awready),
        .m_axi_wr_wdata(wr_wdata), .m_axi_wr_wstrb(wr_wstrb), .m_axi_wr_wvalid(wr_wvalid), .m_axi_wr_wready(wr_wready),
        .m_axi_wr_bresp(wr_bresp), .m_axi_wr_bvalid(wr_bvalid), .m_axi_wr_bready(wr_bready),
        .m_axi_wr_araddr(wr_araddr), .m_axi_wr_arvalid(wr_arvalid), .m_axi_wr_arready(wr_arready),
        .m_axi_wr_rdata(wr_rdata), .m_axi_wr_rresp(wr_rresp), .m_axi_wr_rvalid(wr_rvalid), .m_axi_wr_rready(wr_rready),
        .m_axis_wr_tdata(wr_tdata), .m_axis_wr_tkeep(wr_tkeep), .m_axis_wr_tvalid(wr_tvalid),
        .m_axis_wr_tready(wr_tready), .m_axis_wr_tlast(wr_tlast)
    );

    // ---- DMA models ----
    mm2s_dma_model #(.NAME("read DMA A (MM2S)")) u_dma_a (
        .clk(clk), .rst_n(rstn), .p_gap(p_src_gap), .p_lite(p_lite),
        .awaddr(rd_awaddr), .awvalid(rd_awvalid), .awready(rd_awready),
        .wdata(rd_wdata), .wstrb(rd_wstrb), .wvalid(rd_wvalid), .wready(rd_wready),
        .bresp(rd_bresp), .bvalid(rd_bvalid), .bready(rd_bready),
        .araddr(rd_araddr), .arvalid(rd_arvalid), .arready(rd_arready),
        .rdata(rd_rdata), .rresp(rd_rresp), .rvalid(rd_rvalid), .rready(rd_rready),
        .tdata(rd_tdata), .tkeep(rd_tkeep), .tvalid(rd_tvalid), .tready(rd_tready), .tlast(rd_tlast)
    );

    mm2s_dma_model #(.NAME("read DMA B (MM2S)")) u_dma_b (
        .clk(clk), .rst_n(rstn), .p_gap(p_src_gap), .p_lite(p_lite),
        .awaddr(rdb_awaddr), .awvalid(rdb_awvalid), .awready(rdb_awready),
        .wdata(rdb_wdata), .wstrb(rdb_wstrb), .wvalid(rdb_wvalid), .wready(rdb_wready),
        .bresp(rdb_bresp), .bvalid(rdb_bvalid), .bready(rdb_bready),
        .araddr(rdb_araddr), .arvalid(rdb_arvalid), .arready(rdb_arready),
        .rdata(rdb_rdata), .rresp(rdb_rresp), .rvalid(rdb_rvalid), .rready(rdb_rready),
        .tdata(rdb_tdata), .tkeep(rdb_tkeep), .tvalid(rdb_tvalid), .tready(rdb_tready), .tlast(rdb_tlast)
    );

    s2mm_dma_model #(.NAME("write DMA (S2MM)")) u_dma_w (
        .clk(clk), .rst_n(rstn), .p_ready_lo(p_sink_lo), .p_lite(p_lite),
        .awaddr(wr_awaddr), .awvalid(wr_awvalid), .awready(wr_awready),
        .wdata(wr_wdata), .wstrb(wr_wstrb), .wvalid(wr_wvalid), .wready(wr_wready),
        .bresp(wr_bresp), .bvalid(wr_bvalid), .bready(wr_bready),
        .araddr(wr_araddr), .arvalid(wr_arvalid), .arready(wr_arready),
        .rdata(wr_rdata), .rresp(wr_rresp), .rvalid(wr_rvalid), .rready(wr_rready),
        .tdata(wr_tdata), .tkeep(wr_tkeep), .tvalid(wr_tvalid), .tready(wr_tready), .tlast(wr_tlast)
    );

    // =========================================================================
    // helpers
    // =========================================================================
    // =========================================================================
    // operand data: bounded Q1.15 values, so a sum or product stays inside the 16-bit range (no overflow, no wrap)
    //   and the truncation of the low 15 bits only changes a result by less than 1 LSB per product.
    //   qmag = largest magnitude of a random element (32768 = 1.0): 8191 = +-0.25 for plain ops, smaller for
    //   accumulating ops (a dot product / matmul over N terms uses about 1/sqrt(N)). qmag = 0 gives the full
    //   16-bit range (wrap-around checks).
    // =========================================================================
    localparam int QMAG_DEF = 8191;
    int qmag = QMAG_DEF;
    int show_max = 8;                       // words of an operand / result printed in the log

    function automatic int isqrt(input int n);
        int r;
        begin
            r = 0;
            while ((r + 1) * (r + 1) <= n) r = r + 1;
            return r;
        end
    endfunction

    // magnitude that keeps the sum of `terms` products below full scale: about 1/(sqrt(terms)+1)
    function automatic int qmag_for(input int terms);
        int m;
        begin
            m = 32768 / (isqrt(terms) + 1);
            return (m > QMAG_DEF) ? QMAG_DEF : m;
        end
    endfunction

    function automatic logic [15:0] rq();
        int v;
        begin
            if (qmag == 0) return $urandom;
            v = $urandom_range(2 * qmag, 0) - qmag;
            return v[15:0];
        end
    endfunction

    function automatic cw_t rword();
        cw_t w;
        begin
            for (int l = 0; l < LANES; l++) w[LANE_W*l +: LANE_W] = rq();
            return w;
        end
    endfunction

    // a 16-bit element as a Q1.15 number, e.g. "+0.5000"
    function automatic string q15str(input logic [15:0] v);
        int a, m, fr;
        bit neg;
        begin
            a   = $signed(v);
            neg = (a < 0);
            m   = neg ? -a : a;
            fr  = (m % 32768) * 10000 / 32768;
            return $sformatf("%s%0d.%04d", neg ? "-" : "+", m / 32768, fr);
        end
    endfunction

    function automatic string lanes_hex(input cw_t w);
        string s;
        begin
            s = "";
            for (int l = 0; l < LANES; l++) s = {s, $sformatf("%04h ", w[LANE_W*l +: LANE_W])};
            return s;
        end
    endfunction

    function automatic string word_str(input cw_t w);
        return $sformatf("%0s  %s %s %s %s ...", lanes_hex(w), q15str(w[15:0]), q15str(w[31:16]), q15str(w[47:32]), q15str(w[63:48]));
    endfunction

    // the input operands of a test, as the DUT reads them from DRAM: lanes 0..3 of every word, hex then Q1.15
    task automatic show_in(input string what, input int dram_word, input int n);
        begin
            $display("     input %0s: %0d words, all lanes in hex, then Q1.15 of lanes 0..3 (rows padded to whole words)", what, n);
            for (int i = 0; i < n && i < show_max; i++)
                $display("       [%3d] %0s", i, word_str(dram[dram_word + i]));
            if (n > show_max) $display("       ... %0d more words", n - show_max);
        end
    endtask

    int errors = 0;
    int test_id = 0;

    task automatic fail(input string msg);
        begin errors = errors + 1; $display("[%0t] ERROR: %s", $time, msg); end
    endtask

    // ---- AXI-Lite master (PS side) ----
    task automatic axil_write(input [15:0] a, input [31:0] d);
        begin
            s_awaddr <= a; s_wdata <= d; s_awvalid <= 1; s_wvalid <= 1;
            do @(posedge clk); while (!(s_awready && s_wready));
            s_awvalid <= 0; s_wvalid <= 0;
            do @(posedge clk); while (!s_bvalid);
        end
    endtask

    task automatic axil_read(input [15:0] a, output logic [31:0] d);
        bit got;
        begin
            got = 0;
            s_araddr <= a; s_arvalid <= 1;
            do begin
                @(posedge clk);
                if (s_rvalid && s_rready) begin d = s_rdata; got = 1; end
                if (s_arready) s_arvalid <= 0;
            end while (!got);
        end
    endtask

    // ---- instruction builders ----
    // 32 descriptors: the id is 5 bits, [26:22]; the field under it starts at bit 21
    function automatic [31:0] i_set(input [4:0] op, input [4:0] d, input [15:0] v);
        i_set = {op, d, 6'b0, v};
    endfunction
    function automatic [31:0] i_shape(input [4:0] d, input [10:0] rows, input [10:0] cols);
        i_shape = {OP_SET_SHAPE, d, rows, cols};
    endfunction
    function automatic [31:0] i_vload(input [4:0] d, input [1:0] pool);
        i_vload = {OP_VLOAD, d, pool, 20'b0};
    endfunction
    function automatic [31:0] i_vload_pair(input [4:0] da, input [4:0] db);
        i_vload_pair = {OP_VLOAD_PAIR, da, db, 17'b0};
    endfunction
    function automatic [31:0] i_vstore(input [4:0] d);
        i_vstore = {OP_VSTORE, d, 22'b0};
    endfunction
    function automatic [31:0] i_wait(input [4:0] d, input mode);
        i_wait = {OP_WAIT, d, mode, 21'b0};
    endfunction
    // JUMP: wait bit [26], target instruction index [9:0]
    function automatic [31:0] i_jump(input [9:0] target, input w);
        i_jump = {OP_JUMP, w, 16'b0, target};
    endfunction
    // compute: dst [26:22], srcA [21:17], srcB [16:12]
    function automatic [31:0] i_comp(input [4:0] op, input [4:0] dst, input [4:0] sa, input [4:0] sb);
        i_comp = {op, dst, sa, sb, 12'b0};
    endfunction

    // same, with bit 11 set: srcA is a 1 x 1 scalar (VMUL.S)
    function automatic [31:0] i_comp_s(input [4:0] op, input [4:0] dst, input [4:0] sa, input [4:0] sb);
        i_comp_s = i_comp(op, dst, sa, sb) | 32'h0000_0800;
    endfunction

    // SET_LBASE with the destination pool of a compute result in bits [17:16]: 00 output buffer, 01 pool A, 10 pool B
    function automatic [31:0] i_set_lbase(input [4:0] d, input [15:0] base, input [1:0] dpool);
        i_set_lbase = {OP_SET_LBASE, d, 4'b0, dpool, base};
    endfunction

    function automatic string disasm(input [31:0] ir);
        case (ir[31:27])
            OP_SET_DDR_HI:  return $sformatf("SET_DDR_HI   d%0d, 0x%04h", ir[26:22], ir[15:0]);
            OP_SET_DDR_LO:  return $sformatf("SET_DDR_LO   d%0d, 0x%04h", ir[26:22], ir[15:0]);
            OP_SET_LBASE:   return $sformatf("SET_LBASE    d%0d, base=%0d%0s", ir[26:22], ir[15:0],
                                             (ir[17:16] == 2'b00) ? "" :
                                             (ir[17:16] == 2'b01) ? "   (result into pool A)" :
                                             (ir[17:16] == 2'b10) ? "   (result into pool B)" : "   (pool 11: illegal)");
            OP_SET_STRIDE:  return $sformatf("SET_STRIDE   d%0d, pitch=%0d words", ir[26:22], ir[15:0]);
            OP_SET_SHAPE:   return $sformatf("SET_SHAPE    d%0d, rows=%0d, cols=%0d", ir[26:22], ir[21:11], ir[10:0]);
            OP_VLOAD:       return $sformatf("VLOAD        d%0d, pool=%0d", ir[26:22], ir[21:20]);
            OP_VLOAD_PAIR:  return $sformatf("VLOAD_PAIR   d%0d, d%0d", ir[26:22], ir[21:17]);
            OP_VADD:        return $sformatf("VADD         d%0d, d%0d, d%0d", ir[26:22], ir[21:17], ir[16:12]);
            OP_VSUB:        return $sformatf("VSUB         d%0d, d%0d, d%0d", ir[26:22], ir[21:17], ir[16:12]);
            OP_MADD:        return $sformatf("MADD         d%0d, d%0d, d%0d", ir[26:22], ir[21:17], ir[16:12]);
            OP_MSUB:        return $sformatf("MSUB         d%0d, d%0d, d%0d", ir[26:22], ir[21:17], ir[16:12]);
            OP_VMUL:        return $sformatf("%0s d%0d, d%0d, d%0d", ir[11] ? "VMUL.S      " : "VMUL        ",
                                             ir[26:22], ir[21:17], ir[16:12]);
            OP_VDOT:        return $sformatf("VDOT         d%0d, d%0d, d%0d", ir[26:22], ir[21:17], ir[16:12]);
            OP_MMUL:        return $sformatf("MMUL         d%0d, d%0d, d%0d", ir[26:22], ir[21:17], ir[16:12]);
            OP_VSTORE:      return $sformatf("VSTORE       d%0d", ir[26:22]);
            OP_WAIT:        return $sformatf("WAIT         d%0d, mode %0d", ir[26:22], ir[21]);
            OP_JUMP:        return $sformatf("JUMP         %0d%0s", ir[9:0], ir[26] ? "   (wait for the PS: DONE, then GO)" : "");
            default:        return $sformatf("??? (opcode %b)", ir[31:27]);
        endcase
    endfunction

    // DPU operation symbol for the event log
    function automatic string op_sym(input [2:0] op);
        case (op)
            3'd0:    return "+";
            3'd1:    return "-";
            3'd2:    return "dot";
            3'd4:    return "matmul";
            default: return "*";
        endcase
    endfunction

    // ---- program under construction ----
    logic [31:0] prog [0:63];
    int          plen;

    task automatic emit(input [31:0] w);
        begin prog[plen] = w; plen = plen + 1; end
    endtask

    // a matrix descriptor: DRAM address, BRAM placement, shape (rows x cols 16-bit elements).
    // SET_SHAPE is last on purpose: the next instruction may use the descriptor right away,
    // so the footprint unit's per-descriptor wait is exercised.
    task automatic emit_mat(input [4:0] d, input [31:0] ddr, input int rows, input int cols, input int base,
                            input int stride = 0);
        begin
            emit(i_set(OP_SET_DDR_HI, d, ddr[31:16]));
            emit(i_set(OP_SET_DDR_LO, d, ddr[15:0]));
            emit(i_set(OP_SET_LBASE, d, base[15:0]));
            emit(i_set(OP_SET_STRIDE, d, stride[15:0]));     // 0 = contiguous rows (descriptors keep their stride)
            emit(i_shape(d, rows[10:0], cols[10:0]));
        end
    endtask

    // a compute result: only where it is stored in DRAM and where it lives in the output buffer,
    // its shape comes from the compute
    task automatic emit_dst(input [4:0] d, input [31:0] ddr, input int base, input int stride = 0,
                            input [1:0] dpool = 2'b00);       // dpool: 00 output buffer, 01 result into pool A, 10 into pool B
        begin
            emit(i_set(OP_SET_DDR_HI, d, ddr[31:16]));
            emit(i_set(OP_SET_DDR_LO, d, ddr[15:0]));
            emit(i_set_lbase(d, base[15:0], dpool));
            emit(i_set(OP_SET_STRIDE, d, stride[15:0]));
        end
    endtask

    // a vector of `len` 64-bit words (= LANES * len 16-bit elements), placed at BRAM word 0
    task automatic emit_desc(input [4:0] d, input [31:0] ddr, input int len);
        emit_mat(d, ddr, 1, LANES * len, 0);
    endtask

    task automatic print_program(input string name);
        begin
            $display("---- program '%0s' (%0d instructions) ----", name, plen);
            for (int i = 0; i < plen; i++)
                $display("   [%2d] %08h  %0s", i, prog[i], disasm(prog[i]));
        end
    endtask

    // PS writes the program + length into the DUT over AXI-Lite
    task automatic load_program(input int count);
        begin
            for (int i = 0; i < plen; i++)
                axil_write(INSTR_BASE + 4 * i, prog[i]);
            axil_write(CSR_INST_COUNT, count);
        end
    endtask

    // After a timeout the DUT is still busy and would ignore the next program:
    // reset the DUT and the DMA models so the following tests start clean.
    task automatic recover_reset();
        begin
            $display("[%0t] TB        resetting DUT and DMA models after a timeout", $time);
            rstn = 0;
            repeat (5) @(posedge clk);
            rstn = 1;
            repeat (5) @(posedge clk);
        end
    endtask

    // poll PROC_STATUS until DONE or ERROR (or timeout)
    task automatic wait_proc(input int max_polls, output logic [31:0] st, output bit timed_out);
        int n;
        begin
            n = 0; timed_out = 0;
            do begin
                axil_read(CSR_PROC_STATUS, st);
                n = n + 1;
                if (!(st[2] || st[3])) repeat (20) @(posedge clk);
            end while (!(st[2] || st[3]) && n < max_polls);
            if (!(st[2] || st[3])) timed_out = 1;
        end
    endtask

    // ---- scoreboard storage ----
    cw_t exp_r [0:1023];

    // =========================================================================
    // monitors: DUT output stream rules + event log of the internal modules
    // =========================================================================
    logic        out_prev_stall = 0;
    logic [63:0] out_prev_data;
    logic        out_prev_last;
    logic [7:0]  out_prev_keep;
    int          stall_in_a = 0, stall_in_b = 0, stall_out = 0;
    int          n_start_a = 0, n_start_b = 0, n_start_w = 0;     // DMA transactions started per channel

    always @(posedge clk) if (rstn) begin
        // AXIS: once tvalid is up the DUT must hold everything until it is accepted
        if (out_prev_stall && !(wr_tvalid && wr_tdata === out_prev_data &&
                                wr_tlast === out_prev_last && wr_tkeep === out_prev_keep))
            fail("m_axis_wr: tvalid/tdata/tlast/tkeep changed while tready was low");
        out_prev_stall <= wr_tvalid && !wr_tready;
        out_prev_data  <= wr_tdata;
        out_prev_last  <= wr_tlast;
        out_prev_keep  <= wr_tkeep;

        if (rd_tvalid  && !rd_tready)  stall_in_a = stall_in_a + 1;   // DUT back-pressures DMA A
        if (rdb_tvalid && !rdb_tready) stall_in_b = stall_in_b + 1;   // DUT back-pressures DMA B
        if (wr_tvalid  && !wr_tready)  stall_out  = stall_out  + 1;   // write DMA back-pressures DUT
    end

    always @(posedge clk) if (rstn) begin
        if (dut.cha_start) n_start_a = n_start_a + 1;
        if (dut.chb_start) n_start_b = n_start_b + 1;
        if (dut.st_start)  n_start_w = n_start_w + 1;
    end

    // event log: follow the program through decoder, AGU, DMA cfg masters, buffers, DPU
    always @(posedge clk) if (rstn) begin
        if (dut.u_decoder.state == 3'd2)                      // S_EXEC: one cycle per instruction
            $display("[%0t] DECODER   pc=%0d  %08h  %0s", $time, dut.u_decoder.pc, dut.u_decoder.ir,
                     disasm(dut.u_decoder.ir));
        if (dut.u_agu.go_a)
            $display("[%0t] AGU       issue load  -> input A   desc %0d  ddr=0x%08h  base=%0d  words=%0d", $time,
                     dut.u_agu.issue_desc_a, dut.u_agu.desc_ddr_base[dut.u_agu.issue_desc_a],
                     dut.u_agu.desc_lbase[dut.u_agu.issue_desc_a], dut.u_agu.desc_words[dut.u_agu.issue_desc_a]);
        if (dut.u_agu.go_b)
            $display("[%0t] AGU       issue load  -> input B   desc %0d  ddr=0x%08h  base=%0d  words=%0d", $time,
                     dut.u_agu.src_b, dut.u_agu.desc_ddr_base[dut.u_agu.src_b],
                     dut.u_agu.desc_lbase[dut.u_agu.src_b], dut.u_agu.desc_words[dut.u_agu.src_b]);
        if (dut.u_agu.st_go)
            $display("[%0t] AGU       issue store -> output    desc %0d  ddr=0x%08h  base=%0d  words=%0d", $time,
                     dut.u_agu.issue_desc_a, dut.u_agu.desc_ddr_base[dut.u_agu.issue_desc_a],
                     dut.u_agu.desc_lbase[dut.u_agu.issue_desc_a], dut.u_agu.desc_words[dut.u_agu.issue_desc_a]);
        if (dut.issue_fail)
            $display("[%0t] AGU       REJECTS request, code %0d", $time, dut.issue_fail_code);
        if (dut.cha_start)   $display("[%0t] CFG MASTER read A  start (programs DMA A)", $time);
        if (dut.chb_start)  $display("[%0t] CFG MASTER read B  start (programs DMA B)", $time);
        if (dut.st_start)   $display("[%0t] CFG MASTER write   start (programs write DMA)", $time);
        if (dut.in_a_xfer_done)   $display("[%0t] MEMORY    input buffer A filled", $time);
        if (dut.in_b_xfer_done) $display("[%0t] MEMORY    input buffer B filled", $time);
        if (dut.rd_done)        $display("[%0t] CFG MASTER read A  done (DMA A idle)", $time);
        if (dut.rdb_done)       $display("[%0t] CFG MASTER read B  done (DMA B idle)", $time);
        if (dut.compute_start)  $display("[%0t] DFU       start  (%0s d%0d = d%0d %0s d%0d%0s, %0d result words)", $time,
                                         (dut.comp_op == 3'd4) ? "matrix multiply:" :
                                         dut.comp_mat ? "matrix / row by row:" : "vector, flat:",
                                         dut.comp_dst, dut.comp_a, op_sym(dut.comp_op), dut.comp_b,
                                         dut.comp_sa ? " (scalar srcA)" : "", dut.dfu_go_words);
        if (dut.compute_done)   $display("[%0t] DFU       done   (d%0d result in output buffer)", $time, dut.dfu_done_dst);
        if (dut.out_xfer_start) $display("[%0t] MEMORY    output buffer starts draining to write DMA", $time);
        if (dut.out_xfer_done)  $display("[%0t] MEMORY    last output word accepted by write DMA", $time);
        if (dut.wr_done)        $display("[%0t] CFG MASTER write   done (write DMA idle)", $time);
    end

    // =========================================================================
    // write-back rules: while a compute writes input buffer A / B nothing else may use that buffer's write
    // port, and such a compute only starts once the load channel of that buffer is finished
    // =========================================================================
    always @(posedge clk) if (rstn) begin
        if (dut.u_agu.go_a && dut.wr_pool == 2'b01)
            fail("a load into pool A was issued while a compute writes pool A");
        if (dut.u_agu.go_b && dut.wr_pool == 2'b10)
            fail("a load into pool B was issued while a compute writes pool B");
        if (dut.compute_start && dut.ld_dpool == 2'b01 && dut.cha_busy)
            fail("a compute writing pool A started while a load into pool A was in flight");
        if (dut.compute_start && dut.ld_dpool == 2'b10 && dut.chb_busy)
            fail("a compute writing pool B started while a load into pool B was in flight");
        if (dut.wr_pool == 2'b01 && dut.u_memory_design.in_a_busy)
            fail("the stream of pool A is active while a compute writes pool A");
        if (dut.wr_pool == 2'b10 && dut.u_memory_design.in_b_busy)
            fail("the stream of pool B is active while a compute writes pool B");
    end

    // =========================================================================
    // footprint unit monitor: words = rows * ceil(cols/LANES), one cycle per bit of rows
    // =========================================================================
    int su_cycles = 0;
    int su_rows_q = 0;
    int su_cols_q = 0;

    function automatic int bitlen(input int r);
        int n;
        begin
            n = 0;
            while (r > 0) begin n = n + 1; r = r >> 1; end
            return (n == 0) ? 1 : n;
        end
    endfunction

    always @(posedge clk) if (rstn) begin
        if (dut.u_agu.cfg_we && dut.u_agu.cfg_field == 3'd4) begin
            su_cycles = 0;
            su_rows_q = dut.u_agu.cfg_rows;
            su_cols_q = dut.u_agu.cfg_cols;
        end else if (dut.u_agu.sz_go) begin          // matmul: the DFU asks for the result's footprint
            su_cycles = 0;
            su_rows_q = dut.u_agu.sz_rows;
            su_cols_q = dut.u_agu.sz_cols;
        end
        if (dut.u_agu.su_busy) begin
            su_cycles = su_cycles + 1;
            if (dut.u_agu.su_over) begin
                $display("[%0t] AGU       footprint d%0d: rows=%0d cols=%0d does not fit the buffer, stopped after %0d cycle(s)",
                         $time, dut.u_agu.su_id, su_rows_q, su_cols_q, su_cycles);
                if (su_cycles > bitlen(su_rows_q))
                    fail($sformatf("footprint unit took %0d cycles for rows=%0d (bit length %0d)", su_cycles, su_rows_q, bitlen(su_rows_q)));
            end else if (dut.u_agu.su_last) begin
                $display("[%0t] AGU       footprint d%0d: rows=%0d cols=%0d -> %0d words in %0d cycle(s)",
                         $time, dut.u_agu.su_id, su_rows_q, su_cols_q, dut.u_agu.su_acc_n, su_cycles);
                if (su_cycles != bitlen(su_rows_q))
                    fail($sformatf("footprint unit took %0d cycles for rows=%0d, expected %0d", su_cycles, su_rows_q, bitlen(su_rows_q)));
                if (dut.u_agu.su_acc_n !== su_rows_q * ((su_cols_q + LANES - 1) / LANES))
                    fail($sformatf("footprint %0d words for rows=%0d cols=%0d, expected %0d", dut.u_agu.su_acc_n,
                                   su_rows_q, su_cols_q, su_rows_q * ((su_cols_q + LANES - 1) / LANES)));
            end
        end
    end

    // =========================================================================
    // lane-wise reference: a buffer word is LANES independent 16-bit lanes
    // =========================================================================
    function automatic cw_t lane_op(input cw_t a, input cw_t b, input bit sub);
        cw_t r;
        begin
            for (int l = 0; l < LANES; l++)
                r[16*l +: 16] = sub ? (a[16*l +: 16] - b[16*l +: 16]) : (a[16*l +: 16] + b[16*l +: 16]);
            return r;
        end
    endfunction

    // matrix reference: only the first `nvalid` lanes of the word belong to a column, the rest of the
    // row padding is written as 0
    function automatic cw_t lane_op_m(input cw_t a, input cw_t b, input bit sub, input int nvalid);
        cw_t r;
        begin
            r = lane_op(a, b, sub);
            for (int l = 0; l < LANES; l++)
                if (l >= nvalid) r[16*l +: 16] = 16'h0000;
            return r;
        end
    endfunction

    // valid lanes of word k of a row of `cols` elements (cw words per row)
    function automatic int nvalid_of(input int k, input int cols);
        int cw;
        begin
            cw = (cols + LANES - 1) / LANES;
            return (k == cw - 1) ? cols - LANES * (cw - 1) : LANES;
        end
    endfunction

    // =========================================================================
    // multiply / dot product references
    //   a product of two signed 16-bit elements is 32 bits, sums of products are 48 bits (the accumulator width);
    //   0.5 (RND) is added, the low FRAC_BITS bits are dropped (arithmetic shift) and the next 16 bits are the
    //   result lane: round half up, no saturation
    // =========================================================================
    function automatic [15:0] narrow_p(input logic signed [47:0] p);
        logic signed [47:0] s;
        begin
            s = (p + RND) >>> FRAC_BITS;
            return s[15:0];
        end
    endfunction

    // element-wise product of the LANES lanes; bcast: lane 0 of a goes to every lane (scalar srcA)
    function automatic cw_t lane_mul(input cw_t a, input cw_t b, input bit bcast);
        cw_t                r;
        logic signed [15:0] ea, eb;
        logic signed [31:0] p;
        begin
            for (int l = 0; l < LANES; l++) begin
                ea = bcast ? a[15:0] : a[16*l +: 16];
                eb = b[16*l +: 16];
                p  = ea * eb;
                r[16*l +: 16] = narrow_p(p);
            end
            return r;
        end
    endfunction

    // dot product of the rows x cols matrices at A_BASE / B_BASE in the DRAM model: only the lanes that
    // belong to a column count; the 48-bit sum wraps like the hardware accumulators
    function automatic cw_t ref_dot(input int rows, input int cols);
        logic signed [47:0] sum;
        logic signed [31:0] p;
        logic signed [15:0] ea, eb;
        cw_t                wa, wb;
        int                 cw, nv;
        begin
            cw  = (cols + LANES - 1) / LANES;
            sum = 0;
            for (int r = 0; r < rows; r++)
                for (int k = 0; k < cw; k++) begin
                    wa = dram[A_BASE/WB + r * cw + k];
                    wb = dram[B_BASE/WB + r * cw + k];
                    nv = nvalid_of(k, cols);
                    for (int l = 0; l < LANES; l++)
                        if (l < nv) begin
                            ea  = wa[16*l +: 16];
                            eb  = wb[16*l +: 16];
                            p   = ea * eb;
                            sum = sum + p;
                        end
                end
            return cw_t'(narrow_p(sum));
        end
    endfunction

    // matrix multiply reference: C = A x B for the m x k matrix at A_BASE and the k x n matrix at B_BASE of the
    // DRAM model (rows padded to whole words). The result words are packed row-major into exp_r, the padding
    // lanes of the last word of a C row are 0. Every element is a 48-bit wrapping sum of 16 x 16 products, then
    // narrowed like the hardware (add 0.5, drop FRAC_BITS low bits, keep 16).
    task automatic fill_exp_matmul(input int m, input int k, input int n);
        exp_matmul_gen(A_BASE/WB, B_BASE/WB, m, k, n, 0);
    endtask

    // the same for operands at any DRAM-model word: A at word aw (m x k), B at word bw (k x n); the result words
    // are written to exp_r starting at index off
    task automatic exp_matmul_gen(input int aw, input int bw, input int m, input int k, input int n, input int off);
        int                 cwa, cwb;
        logic signed [47:0] sum;
        logic signed [31:0] p;
        logic signed [15:0] ea, eb;
        cw_t                wa, wb, w;
        begin
            cwa = (k + LANES - 1) / LANES;
            cwb = (n + LANES - 1) / LANES;
            for (int i = 0; i < m; i++)
                for (int j = 0; j < cwb; j++) begin
                    w = '0;
                    for (int pl = 0; pl < LANES; pl++)
                        if (LANES * j + pl < n) begin
                            sum = 0;
                            for (int kk = 0; kk < k; kk++) begin
                                wa  = dram[aw + i * cwa + kk / LANES];
                                ea  = wa[16 * (kk % LANES) +: 16];
                                wb  = dram[bw + kk * cwb + j];
                                eb  = wb[16 * pl +: 16];
                                p   = ea * eb;
                                sum = sum + p;
                            end
                            w[16 * pl +: 16] = narrow_p(sum);
                        end
                    exp_r[off + i * cwb + j] = w;
                end
        end
    endtask

    // =========================================================================
    // common program run: load, start, wait for DONE
    // =========================================================================
    task automatic run_prog(input string name, input int max_polls, output bit ok);
        logic [31:0] st, v;
        bit          to;
        realtime     t0;
        begin
            ok = 0;
            print_program(name);
            load_program(plen);
            axil_read(CSR_INST_COUNT, v);
            if (v !== plen) fail($sformatf("INST_COUNT readback %0d, expected %0d", v, plen));
            axil_read(INSTR_BASE + 4 * (plen - 1), v);   // readback check of the last instruction
            if (v !== prog[plen-1]) fail($sformatf("instruction readback %08h, expected %08h", v, prog[plen-1]));

            $display("[%0t] PS        START", $time);
            t0 = $realtime;
            axil_write(CSR_PROC_CTRL, 32'h1);
            wait_proc(max_polls, st, to);
            if (to) begin
                fail($sformatf("TIMEOUT waiting for DONE, status=%08h", st));
                recover_reset();
            end else if (st[3]) begin
                axil_read(CSR_ERR_CODE, v);
                fail($sformatf("program raised ERROR, code %0d", v));
            end else begin
                $display("[%0t] PS        DONE after %0d cycles (status=%08h)", $time,
                         ($realtime - t0) / CLK_PERIOD, st);
                ok = 1;
            end
        end
    endtask

    // compare n result words in DRAM with the scoreboard; the word after them must be untouched
    task automatic check_result(input string what, input int dram_word, input int exp_off, input int n);
        int bad;
        begin
            // the result as the hardware wrote it, next to the expected value ('*' marks a differing word)
            $display("     output %0s: %0d words, hardware | expected (all lanes in hex, then Q1.15 of lanes 0..3 of the hardware word)", what, n);
            for (int i = 0; i < n && i < show_max; i++)
                $display("       [%3d] %0s | %0s%0s", i, word_str(dram[dram_word + i]), lanes_hex(exp_r[exp_off + i]),
                         (dram[dram_word + i] !== exp_r[exp_off + i]) ? "  <-- MISMATCH" : "");
            if (n > show_max) $display("       ... %0d more words", n - show_max);
            bad = 0;
            for (int i = 0; i < n; i++)
                if (dram[dram_word + i] !== exp_r[exp_off + i]) begin
                    bad = bad + 1;
                    if (bad <= 8)
                        fail($sformatf("%0s[%0d] = %h, expected %h", what, i, dram[dram_word + i], exp_r[exp_off + i]));
                end
            if (bad > 8) fail($sformatf("%0s: ... %0d result mismatches in total", what, bad));
            if (dram[dram_word + n] !== GUARD) fail($sformatf("%0s: write DMA wrote past the end of the result", what));
            if (bad == 0) $display("     %0s OK: %0d words", what, n);
        end
    endtask

    // descriptor table after a run: pool, placement, shape, footprint
    task automatic check_desc(input [4:0] d, input [1:0] pool, input int base, input int rows, input int cols, input int words);
        begin
            if (dut.u_agu.desc_pool[d] !== pool)
                fail($sformatf("d%0d: pool=%0d, expected %0d", d, dut.u_agu.desc_pool[d], pool));
            if (dut.u_agu.desc_lbase[d] !== base)
                fail($sformatf("d%0d: lbase=%0d, expected %0d", d, dut.u_agu.desc_lbase[d], base));
            if (dut.u_agu.desc_rows[d] !== rows || dut.u_agu.desc_cols[d] !== cols)
                fail($sformatf("d%0d: shape %0dx%0d, expected %0dx%0d", d, dut.u_agu.desc_rows[d], dut.u_agu.desc_cols[d], rows, cols));
            if (dut.u_agu.desc_words[d] !== words)
                fail($sformatf("d%0d: footprint %0d words, expected %0d", d, dut.u_agu.desc_words[d], words));
            if (dut.u_agu.desc_sbusy[d] !== 1'b0 || dut.u_agu.desc_computing[d] !== 1'b0)
                fail($sformatf("d%0d: still shape_busy / computing after the program", d));
        end
    endtask

    // =========================================================================
    // JUMP: plain jump, and the sync loop with the PS (JUMP with the wait bit)
    // =========================================================================
    localparam int JS_N = 4;           // sync-loop test: one row of JS_N words

    int   n_comp = 0;                  // computes finished (rising edges of the DFU done pulse)
    logic comp_done_q = 0;
    always @(posedge clk) begin
        comp_done_q <= dut.compute_done;
        if (dut.compute_done && !comp_done_q) n_comp = n_comp + 1;
    end

    // PS side: new random input in DRAM, cleared result region (+ guard word), expected result
    task automatic jump_refill();
        begin
            for (int i = 0; i < JS_N; i++) begin
                dram[A_BASE/WB + i] = rword();
                dram[B_BASE/WB + i] = rword();
            end
            for (int i = 0; i <= JS_N; i++) dram[R_BASE/WB + i] = GUARD;
            for (int i = 0; i < JS_N; i++)
                exp_r[i] = lane_op(dram[A_BASE/WB + i], dram[B_BASE/WB + i], 1'b0);
        end
    endtask

    // JUMP without the wait bit skips an instruction; a GO while the decoder is idle is ignored
    task automatic test_jump_plain();
        bit          ok;
        logic [31:0] st;
        begin
            test_id = test_id + 1;
            $display("\n==== test %0d: JUMP (no wait) skips an instruction, GO while idle is ignored ====", test_id);
            p_src_gap = 0; p_sink_lo = 0; p_lite = 0;
            plen = 0;
            emit(i_jump(10'd2, 1'b0));
            emit({OP_ILLEGAL_UNIMPL, 27'd0});                     // must be skipped
            emit(i_set(OP_SET_DDR_HI, 5'd0, 16'h1234));
            run_prog("JUMP skips an instruction", 100, ok);
            if (ok) begin
                if (dut.u_agu.desc_ddr_base[0][31:16] !== 16'h1234)
                    fail($sformatf("SET_DDR_HI after the jump did not run: %08h", dut.u_agu.desc_ddr_base[0]));
                axil_write(CSR_PROC_CTRL, 32'h2);                 // GO while idle
                repeat (4) @(posedge clk);
                if (dut.u_decoder.go_pend !== 1'b0) fail("a GO while idle was remembered");
                axil_read(CSR_PROC_STATUS, st);
                if (!st[2]) fail("DONE cleared by a GO while idle");
            end
            repeat (10) @(posedge clk);
        end
    endtask

    // Program: setup once, then loop { VLOAD_PAIR, VADD, VSTORE, JUMP loop,wait }. PS model per iteration:
    // see DONE (program waiting, busy and done), check the result in DRAM, new input, write GO, DONE must be
    // clear on return from the write, wait for DONE again. early_go: the first GO is written right after START,
    // before the program reaches the wait: it must be remembered, so the first wait passes without DONE and
    // the program runs one more iteration.
    task automatic test_jump_sync(input string name, input int iters, input bit early_go,
                                  input int src_gap, input int sink_lo);
        int          loop_pc, want;
        bit          to;
        logic [31:0] st;
        begin
            test_id = test_id + 1;
            $display("\n==== test %0d: %0s ====", test_id, name);
            p_src_gap = src_gap; p_sink_lo = sink_lo; p_lite = 0;
            stall_in_a = 0; stall_in_b = 0; stall_out = 0;

            plen = 0;
            emit_mat(4'd0, A_BASE, 1, JS_N * LANES, 0);
            emit_mat(4'd1, B_BASE, 1, JS_N * LANES, 0);
            emit_dst(4'd2, R_BASE, 0);
            loop_pc = plen;
            emit(i_vload_pair(4'd0, 4'd1));
            emit(i_comp(OP_VADD, 4'd2, 4'd0, 4'd1));
            emit(i_vstore(4'd2));
            emit(i_jump(loop_pc[9:0], 1'b1));
            print_program(name);
            load_program(plen);

            n_comp = 0;
            want   = 0;
            for (int it = 0; it < iters; it++) begin
                jump_refill();
                if (it == 0) begin
                    $display("[%0t] PS        START", $time);
                    axil_write(CSR_PROC_CTRL, 32'h1);
                    if (early_go) axil_write(CSR_PROC_CTRL, 32'h2);       // GO before the program reaches the wait
                end else begin
                    $display("[%0t] PS        GO (iteration %0d)", $time, it);
                    axil_write(CSR_PROC_CTRL, 32'h2);
                    if (dut.proc_done !== 1'b0) fail("DONE still set right after the GO write");
                end
                wait_proc(600, st, to);
                if (to) begin
                    fail($sformatf("TIMEOUT waiting for DONE in iteration %0d, status=%08h", it, st));
                    recover_reset();
                    return;
                end
                if (st[3]) begin
                    fail($sformatf("ERROR in iteration %0d, status=%08h", it, st));
                    recover_reset();
                    return;
                end
                want = early_go ? it + 2 : it + 1;
                if (!(st[1] && st[2])) fail($sformatf("waiting for the PS: BUSY and DONE expected, status=%08h", st));
                if (n_comp != want) fail($sformatf("computes finished: %0d, expected %0d", n_comp, want));
                if (dut.u_decoder.go_pend !== 1'b0) fail("GO still pending after the wait passed");
                check_result($sformatf("R iteration %0d", it), R_BASE/WB, 0, JS_N);
            end
            repeat (100) @(posedge clk);
            if (n_comp != want) fail($sformatf("the program ran on without a GO: %0d computes, expected %0d", n_comp, want));
            recover_reset();                    // the loop never ends by itself
        end
    endtask

    // =========================================================================
    // one error program: must stop with the expected error code
    // =========================================================================
    task automatic test_err(input string name, input int expected_code, input int count_override);
        logic [31:0] st, v;
        bit          to;
        begin
            test_id = test_id + 1;
            $display("\n==== test %0d (error case): %0s ====", test_id, name);
            p_src_gap = 0; p_sink_lo = 0; p_lite = 0;
            print_program(name);
            load_program(count_override >= 0 ? count_override : plen);
            $display("[%0t] PS        START", $time);
            axil_write(CSR_PROC_CTRL, 32'h1);
            wait_proc(100, st, to);
            if (to) begin
                fail($sformatf("TIMEOUT, no error raised, status=%08h", st));
                recover_reset();
            end else if (!st[3])    fail($sformatf("expected ERROR, status=%08h", st));
            else begin
                axil_read(CSR_ERR_CODE, v);
                if (v !== expected_code) fail($sformatf("ERR_CODE=%0d, expected %0d", v, expected_code));
                else $display("     ERROR raised as expected, ERR_CODE=%0d", v);
            end
            axil_write(CSR_PROC_CTRL, 32'h8);                   // CLR_ERR
            repeat (4) @(posedge clk);
            axil_read(CSR_PROC_STATUS, st);
            if (st[3]) fail("ERROR bit still set after CLR_ERR");
            axil_read(CSR_ERR_CODE, v);
            if (v !== 0) fail($sformatf("ERR_CODE=%0d after CLR_ERR", v));
            repeat (10) @(posedge clk);
        end
    endtask

    // =========================================================================
    // main
    // =========================================================================
    initial begin
        $dumpfile("simd_jump_tb.vcd");
        $dumpvars(0, simd_jump_tb);
        for (int i = 0; i < DRAM_WORDS; i++) dram[i] = '0;
        plen = 0;

        repeat (10) @(posedge clk);
        rstn = 1;
        repeat (5) @(posedge clk);

        // ---- JUMP without the wait bit; GO while idle ----
        test_jump_plain();

        // ---- JUMP with the wait bit: the PS handshake ----
        //                name                                                      iters early_go gap lo
        test_jump_sync("sync loop: wait for DONE, GO, 3 rounds",                       3, 1'b0,   0,  0);
        test_jump_sync("sync loop with DMA stalls, 4 rounds",                          4, 1'b0,  30, 40);
        test_jump_sync("sync loop, 6 rounds, heavy stalls",                            6, 1'b0,  50, 60);
        test_jump_sync("early GO is remembered: the first wait passes",                1, 1'b1,   0,  0);
        test_jump_sync("early GO with DMA stalls, then 2 more rounds",                 3, 1'b1,  30, 40);

        // ---- bad programs ----
        recover_reset();
        plen = 0; emit(i_jump(10'd5, 1'b0));
        test_err("JUMP target beyond the program", 5, -1);

        plen = 0; emit(i_jump(10'd1, 1'b1));
        test_err("JUMP (wait) target beyond the program", 5, -1);

        plen = 0; emit(i_set(OP_SET_DDR_LO, 5'd0, 16'h0001)); emit(i_jump(10'd2, 1'b0));
        test_err("JUMP target equal to the program length", 5, -1);

        $display("");
        if (errors == 0) $display("*** TEST PASSED: %0d tests ***", test_id);
        else             $display("*** TEST FAILED: %0d errors in %0d tests ***", errors, test_id);
        $finish;
    end

    initial begin
        #200_000_000;
        $display("*** GLOBAL TIMEOUT ***");
        $finish;
    end

endmodule
