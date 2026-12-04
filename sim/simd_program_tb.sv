`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Testbench: SIMD_wrapper, instruction-program flow (3 DMAs)
//
//   PS (this TB, AXI-Lite master)
//     1. writes a program into instruction memory (0x800 + 4*i),
//     2. writes PROC_INST_COUNT and PROC_CTRL.START,
//     3. polls PROC_STATUS until DONE / ERROR.
//   The program configures descriptors (SET_DDR, SET_LBASE, SET_SHAPE rows x cols), loads
//   matrix A and matrix B (VLOAD_PAIR, or two VLOADs + WAIT), a compute instruction produces the
//   result (the DFU generates the BRAM addresses, the DPU works on LANES 16-bit lanes per
//   word), VSTORE writes it back to "DRAM".
//   Compute instructions covered, each on scalars (1x1), vectors (1 row) and matrices:
//     VADD VSUB (flat), MADD MSUB (row by row, padding lanes 0), VMUL (element-wise product),
//     VMUL.S (scalar x vector / matrix, bit 14: srcA is a 1x1 scalar broadcast to every lane),
//     VDOT (dot product, one 16-bit scalar).
//   Products are narrowed by dropping the low FRAC_BITS bits (see the localparam below).
//
//   DMA side (behavioral models of the three AXI DMA IPs, with random behaviour):
//     mm2s_dma_model x2 : AXI-Lite slave (CR/SA/LENGTH/SR) + AXI-Stream source that
//                         reads vector data from the DRAM array. Random tvalid bubbles.
//     s2mm_dma_model    : AXI-Lite slave + AXI-Stream sink that writes into the DRAM
//                         array. Random tready drops, not ready until programmed.
//     All three also stall their AXI-Lite ready signals at random (p_lite).
//
//   Checks: result in DRAM == A (+/-) B lane by lane (16-bit wrap) for every word, nothing
//   written past the end, AXIS rules on the DUT's output stream, error codes for bad programs,
//   footprint unit (cycles and word count), manual placement and buffer-overwrite hazards.
//   A log of the key internal events (decode, issue, DMA start/done, compute) is printed
//   so you can follow how each module reacts.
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
                        if (running)                simd_program_tb.fail($sformatf("%0s: LENGTH written while a transfer is running", NAME));
                        if (w_q == 0 || w_q[2:0] != 0) simd_program_tb.fail($sformatf("%0s: bad LENGTH %0d bytes", NAME, w_q));
                        total = w_q >> 3;
                        sent  = 0;
                        running <= 1;
                        sr_q    <= 0;                  // busy: IDLE bit low until the stream is finished
                        $display("[%0t] %0s: transfer start  sa=0x%08h  %0d bytes (%0d words)", $time, NAME, sa_q, w_q, w_q >> 3);
                    end
                    default: simd_program_tb.fail($sformatf("%0s: write to unknown register 0x%02h", NAME, aw_q));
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
                        tdata  <= simd_program_tb.dma_get_beat((sa_q >> 3) + sent);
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
                        if (running)                simd_program_tb.fail($sformatf("%0s: LENGTH written while a transfer is running", NAME));
                        if (w_q == 0 || w_q[2:0] != 0) simd_program_tb.fail($sformatf("%0s: bad LENGTH %0d bytes", NAME, w_q));
                        total = w_q >> 3;
                        recv  = 0;
                        running <= 1;
                        sr_q    <= 0;
                        $display("[%0t] %0s: transfer start  da=0x%08h  %0d bytes (%0d words)", $time, NAME, da_q, w_q, w_q >> 3);
                    end
                    default: simd_program_tb.fail($sformatf("%0s: write to unknown register 0x%02h", NAME, aw_q));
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
                        simd_program_tb.fail($sformatf("%0s: more beats than the programmed length", NAME));
                    end else begin
                        simd_program_tb.dma_put_beat((da_q >> 3) + recv, tdata);
                        if (tkeep !== 8'hFF)
                            simd_program_tb.fail($sformatf("%0s: beat %0d tkeep=%b, expected all ones", NAME, recv, tkeep));
                        if (tlast !== (recv == total - 1))
                            simd_program_tb.fail($sformatf("%0s: beat %0d of %0d tlast=%b", NAME, recv, total, tlast));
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
module simd_program_tb;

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
    localparam [15:0] CSR_PROC_CTRL   = 16'h0080;      // bit0 START, bit3 CLR_ERR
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
                     OP_WAIT        = 5'b11101;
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
    // one R = A (+/-) B program on a rows x cols matrix, placed by SET_LBASE
    //   words per row = ceil(cols/4), footprint = rows * words per row
    // =========================================================================
    task automatic test_mat(input string name, input int rows, input int cols, input bit use_pair,
                            input int src_gap, input int sink_lo, input int lite,
                            input [4:0] da, input [4:0] db, input [4:0] dr, input bit sub,
                            input int ba, input int bb, input int br, input bit tight = 1'b0,
                            input int opmode = -1);          // -1: matrix op if rows > 1, 0: vector op, 1: matrix op
        int  cw, n;
        bit  ok, use_mat;
        begin
            test_id = test_id + 1;
            cw = (cols + LANES - 1) / LANES;
            n  = rows * cw;
            use_mat = (opmode < 0) ? (rows > 1) : (opmode == 1);
            $display("\n==== test %0d: %0s ====", test_id, name);
            $display("     %0dx%0d elements = %0d words (%0d per row)  %0s  %0s  src_gap=%0d%%  sink_lo=%0d%%  axi-lite stall=%0d%%",
                     rows, cols, n, cw, use_pair ? "VLOAD_PAIR" : "VLOAD x2 + WAIT",
                     use_mat ? (sub ? "MSUB" : "MADD") : (sub ? "VSUB" : "VADD"),
                     src_gap, sink_lo, lite);
            $display("     desc A=d%0d@%0d B=d%0d@%0d R=d%0d@%0d", da, ba, db, bb, dr, br);
            p_src_gap = src_gap; p_sink_lo = sink_lo; p_lite = lite;
            stall_in_a = 0; stall_in_b = 0; stall_out = 0;
            n_start_a = 0; n_start_b = 0; n_start_w = 0;

            // matrices in DRAM; the result region is pre-filled so a missing write is visible
            for (int i = 0; i < n; i++) begin
                dram[A_BASE/WB + i] = rword();
                dram[B_BASE/WB + i] = rword();
                dram[R_BASE/WB + i] = GUARD;
                // matrix op: the unused lanes at the end of every row are written as 0
                exp_r[i]           = use_mat ? lane_op_m(dram[A_BASE/WB + i], dram[B_BASE/WB + i], sub, nvalid_of(i % cw, cols))
                                             : lane_op(dram[A_BASE/WB + i], dram[B_BASE/WB + i], sub);
            end
            dram[R_BASE/WB + n] = GUARD;      // guard word: must stay untouched
            show_in("A", A_BASE/WB, n);
            show_in("B", B_BASE/WB, n);

            plen = 0;
            if (tight) begin
                // two SET_SHAPE back to back: the second one has to wait for the footprint unit
                emit_dst(da, A_BASE, ba);
                emit_dst(db, B_BASE, bb);
                emit_dst(dr, R_BASE, br);
                emit(i_shape(da, rows[10:0], cols[10:0]));
                emit(i_shape(db, rows[10:0], cols[10:0]));
            end else begin
                emit_mat(da, A_BASE, rows, cols, ba);
                emit_mat(db, B_BASE, rows, cols, bb);
                emit_dst(dr, R_BASE, br);                      // the result shape comes from the compute
            end
            if (use_pair) begin
                emit(i_vload_pair(da, db));
            end else begin
                emit(i_vload(da, POOL_A));
                emit(i_vload(db, POOL_B));
                emit(i_wait(da, 1'b0));         // wait until A is ready
                emit(i_wait(db, 1'b0));         // wait until B is ready
            end
            emit(i_comp(use_mat ? (sub ? OP_MSUB : OP_MADD) : (sub ? OP_VSUB : OP_VADD), dr, da, db));   // issues once both are loaded
            emit(i_vstore(dr));
            emit(i_wait(dr, 1'b1));             // wait until the store finished

            run_prog(name, 300 + n * 40, ok);

            check_result("R", R_BASE/WB, 0, n);
            if (ok) begin
                check_desc(da, POOL_A, ba, rows, cols, n);
                check_desc(db, POOL_B, bb, rows, cols, n);
                check_desc(dr, POOL_R, br, rows, cols, n);
                if (n_start_a != 1 || n_start_b != 1 || n_start_w != 1)
                    fail($sformatf("contiguous matrix used %0d / %0d / %0d DMA transactions (A / B / store), expected 1 each",
                                   n_start_a, n_start_b, n_start_w));
            end
            $display("     stall cycles: DMA A back-pressured %0d, DMA B back-pressured %0d, write DMA not ready %0d",
                     stall_in_a, stall_in_b, stall_out);
            repeat (20) @(posedge clk);
        end
    endtask

    // vector of n 64-bit words at BRAM word 0 (the pre-matrix interface)
    task automatic test_ab(input string name, input int n, input bit use_pair,
                           input int src_gap, input int sink_lo, input int lite,
                           input [4:0] da = 5'd0, input [4:0] db = 5'd1, input [4:0] dr = 5'd2,
                           input bit sub = 1'b0);
        // cols is an 11-bit field: a row holds at most 127 words; a longer vector is n rows of one word, run as a
        // vector op (flat over the footprint)
        if (n <= 127) test_mat(name, 1, LANES * n, use_pair, src_gap, sink_lo, lite, da, db, dr, sub, 0, 0, 0);
        else          test_mat(name, n, LANES,     use_pair, src_gap, sink_lo, lite, da, db, dr, sub, 0, 0, 0, 1'b0, 0);
    endtask

    // =========================================================================
    // tiles of a bigger DRAM matrix: rows are `pitch` words apart in DRAM, the tile is packed in the BRAM
    //   The big matrices are 32 rows x `pitch` words. A and R are strided; B and / or R can be a packed
    //   (contiguous) copy instead. Every word outside the tile must stay untouched in DRAM.
    //   One DMA transaction per tile row when the pitch is larger than a row, one in total otherwise.
    // =========================================================================
    cw_t exp_big [0:2047];

    task automatic test_tile(input string name, input int rows, input int cols, input int r0, input int c0w,
                             input int pitch, input bit b_contig, input bit r_contig, input bit sub,
                             input int src_gap, input int sink_lo, input int lite);
        int  cw, n, tw, bign, bad, exp_a, exp_b, exp_w, ai, bi, ri, a_str, b_str, r_str;
        bit  ok;
        begin
            test_id = test_id + 1;
            cw   = (cols + LANES - 1) / LANES;
            n    = rows * cw;
            tw   = r0 * pitch + c0w;                 // first tile word inside the big matrix
            bign = 32 * pitch;
            a_str = pitch;
            b_str = b_contig ? 0 : pitch;
            r_str = r_contig ? 0 : pitch;
            exp_a = (rows > 1 && a_str != 0 && a_str != cw) ? rows : 1;
            exp_b = (rows > 1 && b_str != 0 && b_str != cw) ? rows : 1;
            exp_w = (rows > 1 && r_str != 0 && r_str != cw) ? rows : 1;
            $display("\n==== test %0d: %0s ====", test_id, name);
            $display("     tile %0dx%0d elements = %0d words (%0d per row) at big-matrix row %0d, word %0d, pitch %0d words  %0s",
                     rows, cols, n, cw, r0, c0w, pitch, sub ? "VSUB" : "VADD");
            $display("     A %0s, B %0s, R %0s   expected DMA transactions A / B / store = %0d / %0d / %0d",
                     "strided", b_contig ? "packed" : "strided", r_contig ? "packed" : "strided", exp_a, exp_b, exp_w);
            p_src_gap = src_gap; p_sink_lo = sink_lo; p_lite = lite;
            stall_in_a = 0; stall_in_b = 0; stall_out = 0;
            n_start_a = 0; n_start_b = 0; n_start_w = 0;

            for (int i = 0; i < bign; i++) begin
                dram[A_BASE/WB + i] = rword();
                dram[B_BASE/WB + i] = rword();
                dram[R_BASE/WB + i] = GUARD;
                exp_big[i]         = GUARD;
            end
            dram[R_BASE/WB + bign] = GUARD;
            for (int r = 0; r < rows; r++)
                for (int k = 0; k < cw; k++) begin
                    ai = tw + r * pitch + k;
                    bi = b_contig ? (r * cw + k) : ai;
                    ri = r_contig ? (r * cw + k) : ai;
                    exp_big[ri] = lane_op_m(dram[A_BASE/WB + ai], dram[B_BASE/WB + bi], sub, nvalid_of(k, cols));
                end

            plen = 0;
            emit_mat(4'd0, A_BASE + WB * tw,                   rows, cols, 0, a_str);
            emit_mat(4'd1, B_BASE + (b_contig ? 0 : WB * tw),  rows, cols, 0, b_str);
            emit_dst(4'd2, R_BASE + (r_contig ? 0 : WB * tw),  0, r_str);
            emit(i_vload_pair(4'd0, 4'd1));
            emit(i_comp(sub ? OP_MSUB : OP_MADD, 4'd2, 4'd0, 4'd1));
            emit(i_vstore(4'd2));
            emit(i_wait(4'd2, 1'b1));

            run_prog(name, 800 + n * 80 + rows * 300, ok);

            bad = 0;
            for (int i = 0; i < bign; i++)
                if (dram[R_BASE/WB + i] !== exp_big[i]) begin
                    bad = bad + 1;
                    if (bad <= 8)
                        fail($sformatf("R big[%0d] (row %0d, word %0d) = %h, expected %h", i, i / pitch, i % pitch,
                                       dram[R_BASE/WB + i], exp_big[i]));
                end
            if (bad > 8) fail($sformatf("... %0d mismatches in the result matrix in total", bad));
            if (dram[R_BASE/WB + bign] !== GUARD) fail("write DMA wrote past the end of the result matrix");
            if (bad == 0) $display("     result matrix OK: %0d tile words stored, the other %0d words untouched", n, bign - n);
            if (ok) begin
                check_desc(4'd0, POOL_A, 0, rows, cols, n);
                check_desc(4'd1, POOL_B, 0, rows, cols, n);
                check_desc(4'd2, POOL_R, 0, rows, cols, n);
                if (n_start_a != exp_a || n_start_b != exp_b || n_start_w != exp_w)
                    fail($sformatf("DMA transactions A / B / store = %0d / %0d / %0d, expected %0d / %0d / %0d",
                                   n_start_a, n_start_b, n_start_w, exp_a, exp_b, exp_w));
                else
                    $display("     DMA transactions A / B / store = %0d / %0d / %0d as expected", n_start_a, n_start_b, n_start_w);
            end
            repeat (20) @(posedge clk);
        end
    endtask

    // =========================================================================
    // two independent operations packed side by side in the same buffers
    // =========================================================================
    task automatic test_two_ops(input int src_gap, input int sink_lo, input int lite);
        localparam int N = 8;                 // 4 rows x 2 words = 8 words
        localparam [31:0] OFS = 32'h0000_1000;
        bit ok;
        begin
            test_id = test_id + 1;
            $display("\n==== test %0d: two operations packed in the same buffers (bases 0 and 8) ====", test_id);
            p_src_gap = src_gap; p_sink_lo = sink_lo; p_lite = lite;
            for (int i = 0; i < N; i++) begin
                dram[A_BASE/WB + i]       = rword();
                dram[B_BASE/WB + i]       = rword();
                dram[A_BASE/WB + 128 + i] = rword();
                dram[B_BASE/WB + 128 + i] = rword();
                dram[R_BASE/WB + i]       = GUARD;
                dram[R_BASE/WB + 128 + i] = GUARD;
                exp_r[i]     = lane_op(dram[A_BASE/WB + i],       dram[B_BASE/WB + i],       1'b0);
                exp_r[N + i] = lane_op(dram[A_BASE/WB + 128 + i], dram[B_BASE/WB + 128 + i], 1'b1);
            end
            dram[R_BASE/WB + N]       = GUARD;
            dram[R_BASE/WB + 128 + N] = GUARD;

            plen = 0;
            emit_mat(4'd0, A_BASE,       4, 2 * LANES, 0);          // op 1: A in pool A word 0
            emit_mat(4'd1, B_BASE,       4, 2 * LANES, 0);          //       B in pool B word 0
            emit_mat(4'd3, A_BASE + OFS, 4, 2 * LANES, 8);          // op 2: A in pool A word 8
            emit_mat(4'd4, B_BASE + OFS, 4, 2 * LANES, 8);          //       B in pool B word 8
            emit_dst(4'd2, R_BASE,       0);                // results: output buffer word 0 and 8
            emit_dst(4'd5, R_BASE + OFS, 8);
            emit(i_vload_pair(4'd0, 4'd1));
            emit(i_vload_pair(4'd3, 4'd4));
            emit(i_comp(OP_MADD, 4'd2, 4'd0, 4'd1));        // d2 = d0 + d1
            emit(i_comp(OP_MSUB, 4'd5, 4'd3, 4'd4));        // d5 = d3 - d4
            emit(i_vstore(4'd2));
            emit(i_vstore(4'd5));
            emit(i_wait(4'd5, 1'b1));

            run_prog("two packed operations", 600, ok);
            check_result("R1 (add)", R_BASE/WB,       0, N);
            check_result("R2 (sub)", R_BASE/WB + 128, N, N);
            if (ok) begin
                check_desc(4'd0, POOL_A, 0, 4, 2 * LANES, N);
                check_desc(4'd3, POOL_A, 8, 4, 2 * LANES, N);
                check_desc(4'd1, POOL_B, 0, 4, 2 * LANES, N);
                check_desc(4'd4, POOL_B, 8, 4, 2 * LANES, N);
                check_desc(4'd2, POOL_R, 0, 4, 2 * LANES, N);
                check_desc(4'd5, POOL_R, 8, 4, 2 * LANES, N);
            end
            repeat (20) @(posedge clk);
        end
    endtask

    // =========================================================================
    // buffer reuse: a second matrix is loaded over the region a compute is still reading
    //   d3 (words 100..299) overlaps the part of d0 (words 0..199) the compute has not read yet,
    //   so the VLOAD must wait for the first compute or the DMA would overtake the DFU
    // =========================================================================
    task automatic test_reuse_input(input int src_gap, input int sink_lo, input int lite);
        localparam int ROWS = 10, COLS = 20 * LANES, N = 200;       // 200 words: the compute outlasts the DMA
        localparam [31:0] OFS = 32'h0000_4000;
        bit ok;
        begin
            test_id = test_id + 1;
            $display("\n==== test %0d: overwrite an input region right after the compute that reads it ====", test_id);
            p_src_gap = src_gap; p_sink_lo = sink_lo; p_lite = lite;
            for (int i = 0; i < N; i++) begin
                dram[A_BASE/WB + i]       = rword();
                dram[A_BASE/WB + 512 + i] = rword();      // OFS / WB = 512
                dram[B_BASE/WB + i]       = rword();
                dram[R_BASE/WB + i]       = GUARD;
                dram[R_BASE/WB + 512 + i] = GUARD;
                exp_r[i]     = lane_op(dram[A_BASE/WB + i],       dram[B_BASE/WB + i], 1'b0);
                exp_r[N + i] = lane_op(dram[A_BASE/WB + 512 + i], dram[B_BASE/WB + i], 1'b0);
            end
            dram[R_BASE/WB + N]       = GUARD;
            dram[R_BASE/WB + 512 + N] = GUARD;

            plen = 0;
            emit_mat(4'd0, A_BASE,       ROWS, COLS, 0);    // first A, pool A word 0
            emit_mat(4'd1, B_BASE,       ROWS, COLS, 0);    // B stays loaded for both computes
            emit_mat(4'd3, A_BASE + OFS, ROWS, COLS, 100);  // second A: overlaps the upper half of d0's region
            emit_dst(4'd2, R_BASE,       0);
            emit_dst(4'd4, R_BASE + OFS, N);                // second result right behind the first
            emit(i_vload_pair(4'd0, 4'd1));
            emit(i_comp(OP_MADD, 4'd2, 4'd0, 4'd1));
            emit(i_vload(4'd3, POOL_A));                    // overwrites d0: has to wait for the compute above
            emit(i_comp(OP_MADD, 4'd4, 4'd3, 4'd1));
            emit(i_vstore(4'd2));
            emit(i_vstore(4'd4));
            emit(i_wait(4'd4, 1'b1));

            run_prog("overwrite an input region", 1500, ok);
            check_result("R1 = A1 + B", R_BASE/WB,       0, N);
            check_result("R2 = A2 + B", R_BASE/WB + 512, N, N);
            repeat (20) @(posedge clk);
        end
    endtask

    // =========================================================================
    // buffer reuse: a second compute writes over the output region a store is still draining
    // =========================================================================
    task automatic test_reuse_output(input int src_gap, input int sink_lo, input int lite);
        localparam int ROWS = 10, COLS = 20 * LANES, N = 200;
        localparam [31:0] OFS = 32'h0000_4000;
        bit ok;
        begin
            test_id = test_id + 1;
            $display("\n==== test %0d: second result written over the region a store is still draining ====", test_id);
            p_src_gap = src_gap; p_sink_lo = sink_lo; p_lite = lite;
            for (int i = 0; i < N; i++) begin
                dram[A_BASE/WB + i]       = rword();
                dram[B_BASE/WB + i]       = rword();
                dram[A_BASE/WB + 512 + i] = rword();
                dram[B_BASE/WB + 512 + i] = rword();
                dram[R_BASE/WB + i]       = GUARD;
                dram[R_BASE/WB + 512 + i] = GUARD;
                exp_r[i]     = lane_op(dram[A_BASE/WB + i],       dram[B_BASE/WB + i],       1'b0);
                exp_r[N + i] = lane_op(dram[A_BASE/WB + 512 + i], dram[B_BASE/WB + 512 + i], 1'b1);
            end
            dram[R_BASE/WB + N]       = GUARD;
            dram[R_BASE/WB + 512 + N] = GUARD;

            plen = 0;
            emit_mat(4'd0, A_BASE,       ROWS, COLS, 0);
            emit_mat(4'd1, B_BASE,       ROWS, COLS, 0);
            emit_mat(4'd3, A_BASE + OFS, ROWS, COLS, N);    // second operands behind the first ones
            emit_mat(4'd4, B_BASE + OFS, ROWS, COLS, N);
            emit_dst(4'd2, R_BASE,       0);                // both results use output words 0..199
            emit_dst(4'd5, R_BASE + OFS, 0);
            emit(i_vload_pair(4'd0, 4'd1));
            emit(i_vload_pair(4'd3, 4'd4));
            emit(i_comp(OP_MADD, 4'd2, 4'd0, 4'd1));
            emit(i_vstore(4'd2));                           // starts draining words 0..199 ...
            emit(i_comp(OP_MSUB, 4'd5, 4'd3, 4'd4));        // ... this result must wait until it is out
            emit(i_vstore(4'd5));
            emit(i_wait(4'd5, 1'b1));

            run_prog("overwrite an output region", 2000, ok);
            check_result("R1 = A1 + B1", R_BASE/WB,       0, N);
            check_result("R2 = A2 - B2", R_BASE/WB + 512, N, N);
            repeat (20) @(posedge clk);
        end
    endtask

    // =========================================================================
    // one compute instruction on a scalar / vector / matrix
    //   op        VADD VSUB MADD MSUB VMUL VDOT; with scalar_a a VMUL becomes VMUL.S (srcA = a 1x1 scalar)
    //   rows x cols   shape of B (and of A unless scalar_a); a scalar is 1x1, a vector has one row
    //   br        output-buffer word where the result is placed (SET_LBASE of the result descriptor)
    //   preset    A and B are filled with pa / pb in all lanes instead of random data
    //             (directed Q1.15 values, checked by expect_lane0)
    //   Result words: n = rows * ceil(cols / LANES) for every op except VDOT, which gives one word whose low
    //   16 bits are the dot product (the other lanes 0). Checked word for word against the references.
    // =========================================================================
    task automatic test_arith(input string name, input [4:0] op, input int rows, input int cols,
                              input bit scalar_a, input int src_gap, input int sink_lo, input int lite,
                              input int br = 0, input bit preset = 1'b0,
                              input [15:0] pa = 16'h0, input [15:0] pb = 16'h0);
        int          cw, n, na, nres, arows, acols, qsave;
        bit          ok, is_dot;
        cw_t         wa, wb;
        begin
            test_id = test_id + 1;
            cw     = (cols + LANES - 1) / LANES;
            n      = rows * cw;
            is_dot = (op == OP_VDOT);
            qsave  = qmag;
            if (is_dot && qmag != 0) qmag = qmag_for(rows * cols);   // keep the sum of all the products inside +-1.0
            arows  = scalar_a ? 1 : rows;
            acols  = scalar_a ? 1 : cols;
            na     = scalar_a ? 1 : n;
            nres   = is_dot ? 1 : n;
            $display("\n==== test %0d: %0s ====", test_id, name);
            $display("     A %0dx%0d (%0d words)  B %0dx%0d (%0d words)  result %0d word(s) at output word %0d  src_gap=%0d%% sink_lo=%0d%% lite=%0d%%",
                     arows, acols, na, rows, cols, n, nres, br, src_gap, sink_lo, lite);
            p_src_gap = src_gap; p_sink_lo = sink_lo; p_lite = lite;
            stall_in_a = 0; stall_in_b = 0; stall_out = 0;

            for (int i = 0; i < na; i++)
                dram[A_BASE/WB + i] = preset ? {LANES{pa}} : rword();
            for (int i = 0; i < n; i++)
                dram[B_BASE/WB + i] = preset ? {LANES{pb}} : rword();
            for (int i = 0; i <= nres; i++)
                dram[R_BASE/WB + i] = GUARD;          // the word after the result is the guard
            show_in(scalar_a ? "A (the scalar, lane 0)" : "A", A_BASE/WB, na);
            show_in("B", B_BASE/WB, n);

            for (int i = 0; i < nres; i++) begin
                wa = dram[A_BASE/WB + (scalar_a ? 0 : i)];
                wb = dram[B_BASE/WB + i];
                case (op)
                    OP_VADD: exp_r[i] = lane_op(wa, wb, 1'b0);
                    OP_VSUB: exp_r[i] = lane_op(wa, wb, 1'b1);
                    OP_MADD: exp_r[i] = lane_op_m(wa, wb, 1'b0, nvalid_of(i % cw, cols));
                    OP_MSUB: exp_r[i] = lane_op_m(wa, wb, 1'b1, nvalid_of(i % cw, cols));
                    OP_VMUL: exp_r[i] = lane_mul(wa, wb, scalar_a);
                    default: exp_r[i] = ref_dot(rows, cols);              // OP_VDOT
                endcase
            end

            plen = 0;
            emit_mat(4'd0, A_BASE, arows, acols, 0);
            emit_mat(4'd1, B_BASE, rows,  cols,  0);
            emit_dst(4'd2, R_BASE, br);
            emit(i_vload_pair(4'd0, 4'd1));
            emit(scalar_a ? i_comp_s(op, 4'd2, 4'd0, 4'd1) : i_comp(op, 4'd2, 4'd0, 4'd1));
            emit(i_vstore(4'd2));
            emit(i_wait(4'd2, 1'b1));

            run_prog(name, 300 + n * 40, ok);

            check_result("R", R_BASE/WB, 0, nres);
            if (ok) begin
                check_desc(4'd0, POOL_A, 0,  arows, acols, na);
                check_desc(4'd1, POOL_B, 0,  rows,  cols,  n);
                // the result shape comes from the compute: the operands' shape (srcB's for VMUL.S), or 1 x 1 for a dot product
                check_desc(4'd2, POOL_R, br, is_dot ? 1 : rows, is_dot ? 1 : cols, nres);
            end
            qmag = qsave;
            repeat (20) @(posedge clk);
        end
    endtask

    // directed value: lane 0 of the first result word
    task automatic expect_lane0(input string what, input [15:0] expv);
        cw_t         w;
        begin
            w = dram[R_BASE/WB];
            if (w[15:0] !== expv) fail($sformatf("%0s: result 0x%04h, expected 0x%04h", what, w[15:0], expv));
            else $display("     %0s = 0x%04h as expected", what, expv);
        end
    endtask

    function automatic string arith_name(input int o);
        case (o)
            0: return "VADD";
            1: return "VSUB";
            2: return "MADD";
            3: return "MSUB";
            4: return "VMUL";
            default: return "VDOT";
        endcase
    endfunction

    function automatic [4:0] arith_op(input int o);
        case (o)
            0: return OP_VADD;
            1: return OP_VSUB;
            2: return OP_MADD;
            3: return OP_MSUB;
            4: return OP_VMUL;
            default: return OP_VDOT;
        endcase
    endfunction

    function automatic string shape_name(input int s);
        case (s)
            0: return "scalar 1x1";
            1: return "vector 1x(16 words)";
            2: return "vector 1x(LANES+3) (padded last word)";
            3: return "matrix 6x(2*LANES+2) (3 words per row)";
            default: return "matrix 8x(2*LANES)";
        endcase
    endfunction

    function automatic int shape_rows(input int s);
        case (s)
            3: return 6;
            4: return 8;
            default: return 1;
        endcase
    endfunction

    function automatic int shape_cols(input int s);
        case (s)
            0: return 1;
            1: return 16 * LANES;
            2: return LANES + 3;
            3: return 2 * LANES + 2;
            default: return 2 * LANES;
        endcase
    endfunction

    // =========================================================================
    // several compute instructions in one program on the same operands: VADD, VMUL, VDOT, VMUL.S, VDOT again
    //   (the second VDOT must give the same sum again: the accumulators restart with the first word)
    // =========================================================================
    task automatic test_chain(input int src_gap, input int sink_lo, input int lite);
        localparam int N = 16;                                   // 16 words = 64 elements
        bit ok;
        begin
            test_id = test_id + 1;
            $display("\n==== test %0d: chain VADD, VMUL, VDOT, VMUL.S, VDOT on the same operands ====", test_id);
            p_src_gap = src_gap; p_sink_lo = sink_lo; p_lite = lite;
            qmag = qmag_for(LANES * N);                 // the VDOT sums 64 products: keep the sum inside +-1.0
            for (int i = 0; i < N; i++) begin
                dram[A_BASE/WB + i] = rword();
                dram[B_BASE/WB + i] = rword();
            end
            dram[A_BASE/WB + 128] = rword();         // the scalar: one word in pool A's region, lane 0 is the value
            for (int i = 0; i <= 512 + 1; i++) dram[R_BASE/WB + i] = GUARD;
            show_in("A", A_BASE/WB, N);
            show_in("B", B_BASE/WB, N);
            show_in("scalar (pool A, lane 0 is the value)", A_BASE/WB + 128, 1);

            for (int i = 0; i < N; i++) begin
                exp_r[i]             = lane_op (dram[A_BASE/WB + i], dram[B_BASE/WB + i],   1'b0);
                exp_r[N + i]         = lane_mul(dram[A_BASE/WB + i], dram[B_BASE/WB + i],   1'b0);
                exp_r[2*N + 1 + i]   = lane_mul(dram[A_BASE/WB + 128], dram[B_BASE/WB + i], 1'b1);   // scalar x B
            end
            exp_r[2*N]     = ref_dot(1, LANES * N);
            exp_r[3*N + 1] = exp_r[2*N];

            plen = 0;
            emit_mat(4'd0, A_BASE,            1, LANES * N, 0);      // d0: A in pool A
            emit_mat(4'd1, B_BASE,            1, LANES * N, 0);      // d1: B in pool B, words 0..15
            emit_mat(4'd5, A_BASE + WB * 128,  1, 1,     100);    // d5: the scalar, pool A word 100
            emit_dst(4'd2, R_BASE,            0);                // VADD  result, output words 0..15
            emit_dst(4'd3, R_BASE + WB * 128,  20);               // VMUL  result, words 20..35
            emit_dst(4'd4, R_BASE + WB * 256,  40);               // VDOT  result, word 40
            emit_dst(4'd6, R_BASE + WB * 384,  50);               // VMUL.S result, words 50..65
            emit_dst(4'd8, R_BASE + WB * 512,  70);               // second VDOT result, word 70
            emit(i_vload_pair(4'd0, 4'd1));
            emit(i_vload(4'd5, POOL_A));
            emit(i_comp  (OP_VADD, 4'd2, 4'd0, 4'd1));
            emit(i_comp  (OP_VMUL, 4'd3, 4'd0, 4'd1));
            emit(i_comp  (OP_VDOT, 4'd4, 4'd0, 4'd1));
            emit(i_comp_s(OP_VMUL, 4'd6, 4'd5, 4'd1));              // d6 = scalar d5 * vector d1
            emit(i_comp  (OP_VDOT, 4'd8, 4'd0, 4'd1));
            emit(i_vstore(4'd2));
            emit(i_vstore(4'd3));
            emit(i_vstore(4'd4));
            emit(i_vstore(4'd6));
            emit(i_vstore(4'd8));
            emit(i_wait(4'd8, 1'b1));

            run_prog("chain of compute instructions", 3000, ok);
            check_result("R1 VADD   ", R_BASE/WB,       0,         N);
            check_result("R2 VMUL   ", R_BASE/WB + 128, N,         N);
            check_result("R3 VDOT   ", R_BASE/WB + 256, 2*N,       1);
            check_result("R4 VMUL.S ", R_BASE/WB + 384, 2*N + 1,   N);
            check_result("R5 VDOT #2", R_BASE/WB + 512, 3*N + 1,   1);
            qmag = QMAG_DEF;
            repeat (20) @(posedge clk);
        end
    endtask

    // =========================================================================
    // matrix multiply C = A x B: A is m x k, B is k x n, C is m x n (all 16-bit elements, rows padded to words)
    //   One MMUL instruction; the DFU runs m * ceil(n/4) * k steps, every step is 4 MACs (one per PE).
    //   br: output-buffer word of C. Random operands, checked word for word against fill_exp_matmul.
    // =========================================================================
    task automatic test_matmul(input string name, input int m, input int k, input int n,
                               input int src_gap, input int sink_lo, input int lite,
                               input int br = 0);
        int cwa, cwb, na, nb, nc;
        bit ok;
        begin
            test_id = test_id + 1;
            cwa = (k + LANES - 1) / LANES;
            cwb = (n + LANES - 1) / LANES;
            na  = m * cwa;
            nb  = k * cwb;
            nc  = m * cwb;
            $display("\n==== test %0d: %0s ====", test_id, name);
            $display("     A %0dx%0d (%0d words)  x  B %0dx%0d (%0d words)  =  C %0dx%0d (%0d words) at output word %0d, %0d steps  src_gap=%0d%% sink_lo=%0d%% lite=%0d%%",
                     m, k, na, k, n, nb, m, n, nc, br, nc * k, src_gap, sink_lo, lite);
            p_src_gap = src_gap; p_sink_lo = sink_lo; p_lite = lite;
            stall_in_a = 0; stall_in_b = 0; stall_out = 0;

            qmag = qmag_for(k);                 // every C element sums K products: keep it inside +-1.0
            for (int i = 0; i < na; i++) dram[A_BASE/WB + i] = rword();
            for (int i = 0; i < nb; i++) dram[B_BASE/WB + i] = rword();
            for (int i = 0; i <= nc; i++) dram[R_BASE/WB + i] = GUARD;   // + guard word
            fill_exp_matmul(m, k, n);
            show_in("A (matrix, row-major, rows padded to whole words)", A_BASE/WB, na);
            show_in("B (matrix, row-major, rows padded to whole words)", B_BASE/WB, nb);

            plen = 0;
            emit_mat(4'd0, A_BASE, m, k, 0);
            emit_mat(4'd1, B_BASE, k, n, 0);
            emit_dst(4'd2, R_BASE, br);
            emit(i_vload_pair(4'd0, 4'd1));
            emit(i_comp(OP_MMUL, 4'd2, 4'd0, 4'd1));
            emit(i_vstore(4'd2));
            emit(i_wait(4'd2, 1'b1));

            run_prog(name, 400 + (nc * k + 6 * (na + nb + nc)) / 8, ok);

            check_result("C", R_BASE/WB, 0, nc);
            if (ok) begin
                check_desc(4'd0, POOL_A, 0,  m, k, na);
                check_desc(4'd1, POOL_B, 0,  k, n, nb);
                check_desc(4'd2, POOL_R, br, m, n, nc);        // the result shape and footprint come from the compute
            end
            qmag = QMAG_DEF;
            repeat (20) @(posedge clk);
        end
    endtask

    // directed 2x2 matrix multiply in Q1.15: A = B = [[0.5, 0.25], [0.25, 0.5]]  ->  C = [[0.3125, 0.25], [0.25, 0.3125]]
    task automatic test_matmul_directed();
        bit ok;
        begin
            test_id = test_id + 1;
            $display("\n==== test %0d: directed 2x2 matmul in Q1.15 ====", test_id);
            p_src_gap = 0; p_sink_lo = 0; p_lite = 0;
            dram[A_BASE/WB + 0] = {16'h0000, 16'h0000, 16'h2000, 16'h4000};     // row 0: 0.5, 0.25
            dram[A_BASE/WB + 1] = {16'h0000, 16'h0000, 16'h4000, 16'h2000};     // row 1: 0.25, 0.5
            dram[B_BASE/WB + 0] = {16'h0000, 16'h0000, 16'h2000, 16'h4000};
            dram[B_BASE/WB + 1] = {16'h0000, 16'h0000, 16'h4000, 16'h2000};
            for (int i = 0; i <= 2; i++) dram[R_BASE/WB + i] = GUARD;
            exp_r[0] = {16'h0000, 16'h0000, 16'h2000, 16'h2800};               // 0.3125, 0.25
            exp_r[1] = {16'h0000, 16'h0000, 16'h2800, 16'h2000};               // 0.25, 0.3125
            show_in("A", A_BASE/WB, 2);
            show_in("B", B_BASE/WB, 2);

            plen = 0;
            emit_mat(4'd0, A_BASE, 2, 2, 0);
            emit_mat(4'd1, B_BASE, 2, 2, 0);
            emit_dst(4'd2, R_BASE, 0);
            emit(i_vload_pair(4'd0, 4'd1));
            emit(i_comp(OP_MMUL, 4'd2, 4'd0, 4'd1));
            emit(i_vstore(4'd2));
            emit(i_wait(4'd2, 1'b1));
            run_prog("directed 2x2 matmul", 300, ok);
            check_result("C", R_BASE/WB, 0, 2);
            if (ok) check_desc(4'd2, POOL_R, 0, 2, 2, 2);
            repeat (20) @(posedge clk);
        end
    endtask

    // two MMULs back to back on the same operands into two result regions: the accumulators and the shift
    // register must restart cleanly, and the second result must be as good as the first
    task automatic test_matmul_chain(input int m, input int k, input int n,
                                     input int src_gap, input int sink_lo, input int lite);
        int cwa, cwb, na, nb, nc;
        bit ok;
        begin
            test_id = test_id + 1;
            cwa = (k + LANES - 1) / LANES;
            cwb = (n + LANES - 1) / LANES;
            na  = m * cwa;
            nb  = k * cwb;
            nc  = m * cwb;
            $display("\n==== test %0d: two MMULs in one program (%0dx%0d x %0dx%0d) ====", test_id, m, k, k, n);
            p_src_gap = src_gap; p_sink_lo = sink_lo; p_lite = lite;
            qmag = qmag_for(k);
            for (int i = 0; i < na; i++) dram[A_BASE/WB + i] = rword();
            for (int i = 0; i < nb; i++) dram[B_BASE/WB + i] = rword();
            for (int i = 0; i <= nc; i++) begin
                dram[R_BASE/WB + i]       = GUARD;
                dram[R_BASE/WB + 128 + i] = GUARD;
            end
            fill_exp_matmul(m, k, n);
            show_in("A", A_BASE/WB, na);
            show_in("B", B_BASE/WB, nb);

            plen = 0;
            emit_mat(4'd0, A_BASE, m, k, 0);
            emit_mat(4'd1, B_BASE, k, n, 0);
            emit_dst(4'd2, R_BASE,           0);
            emit_dst(4'd3, R_BASE + WB * 128, 200);
            emit(i_vload_pair(4'd0, 4'd1));
            emit(i_comp(OP_MMUL, 4'd2, 4'd0, 4'd1));
            emit(i_comp(OP_MMUL, 4'd3, 4'd0, 4'd1));
            emit(i_vstore(4'd2));
            emit(i_vstore(4'd3));
            emit(i_wait(4'd3, 1'b1));
            run_prog("two matrix multiplies", 400 + (2 * nc * k + 6 * (na + nb + 2 * nc)) / 8, ok);

            check_result("C1", R_BASE/WB,       0, nc);
            check_result("C2", R_BASE/WB + 128, 0, nc);
            qmag = QMAG_DEF;
            repeat (20) @(posedge clk);
        end
    endtask

    // =========================================================================
    // results written into input buffer A / B (destination pool of the dst descriptor, SET_LBASE [17:16]) INSTEAD of the
    // output buffer, and used as an operand of the next compute without a trip through DRAM. Such a result
    // cannot be stored, so it is checked through the computes that read it. The monitors check that nothing
    // else writes that buffer meanwhile.
    //
    // vectors: d2 = d0 + d1 written into pool A (to_b = 0) or B (to_b = 1), then
    //          d3 = d2 * d4 and d7 = d2 - d4 (d2 in pool A, d4 in pool B)
    //          or d3 = d4 * d2 and d7 = d4 - d2 (d4 in pool A, d2 in pool B)
    // =========================================================================
    task automatic test_wb_vec(input string name, input bit to_b, input int src_gap, input int sink_lo, input int lite);
        localparam int N = 16;                                  // 16 words = 64 elements
        bit          ok;
        cw_t         c1;
        begin
            test_id = test_id + 1;
            $display("\n==== test %0d: %0s ====", test_id, name);
            p_src_gap = src_gap; p_sink_lo = sink_lo; p_lite = lite;
            for (int i = 0; i < N; i++) begin
                dram[A_BASE/WB + i] = rword();
                dram[B_BASE/WB + i] = rword();
                dram[E_BASE/WB + i] = rword();
            end
            for (int i = 0; i <= N; i++) begin
                dram[R_BASE/WB + i]       = GUARD;
                dram[R_BASE/WB + 128 + i] = GUARD;
            end
            for (int i = 0; i < N; i++) begin
                c1           = lane_op(dram[A_BASE/WB + i], dram[B_BASE/WB + i], 1'b0);     // the result written into the pool
                exp_r[i]     = to_b ? lane_mul(dram[E_BASE/WB + i], c1, 1'b0) : lane_mul(c1, dram[E_BASE/WB + i], 1'b0);
                exp_r[N + i] = to_b ? lane_op (dram[E_BASE/WB + i], c1, 1'b1) : lane_op (c1, dram[E_BASE/WB + i], 1'b1);
            end
            show_in("A", A_BASE/WB, N);
            show_in("B", B_BASE/WB, N);
            show_in("E", E_BASE/WB, N);

            plen = 0;
            emit_mat(4'd0, A_BASE, 1, LANES * N, 0);                // d0: pool A word 0
            emit_mat(4'd1, B_BASE, 1, LANES * N, 0);                // d1: pool B word 0
            emit_mat(4'd4, E_BASE, 1, LANES * N, 300);              // d4: third operand, in the buffer the result does not go to
            emit_dst(4'd2, R_BASE, 100, 0, to_b ? 2'b10 : 2'b01);   // d2: the result lives at word 100 of the pool (never stored)
            emit_dst(4'd3, R_BASE,           200);              // d3: second result, output buffer word 200
            emit_dst(4'd7, R_BASE + WB * 128, 300);              // d7: third result, output buffer word 300
            emit(i_vload_pair(4'd0, 4'd1));
            emit(i_vload(4'd4, to_b ? POOL_A : POOL_B));        // overlaps with the compute below (other buffer)
            emit(i_comp(OP_VADD, 4'd2, 4'd0, 4'd1));            // d2 goes to the pool its SET_LBASE names
            emit(to_b ? i_comp(OP_VMUL, 4'd3, 4'd4, 4'd2) : i_comp(OP_VMUL, 4'd3, 4'd2, 4'd4));
            emit(to_b ? i_comp(OP_VSUB, 4'd7, 4'd4, 4'd2) : i_comp(OP_VSUB, 4'd7, 4'd2, 4'd4));
            emit(i_vstore(4'd3));
            emit(i_vstore(4'd7));
            emit(i_wait(4'd7, 1'b1));

            run_prog(name, 1500, ok);
            check_result("R1 = C1 * E from the written-back C1", R_BASE/WB,       0, N);
            check_result("R2 = C1 - E from the written-back C1", R_BASE/WB + 128, N, N);
            if (ok) check_desc(4'd2, to_b ? POOL_B : POOL_A, 100, 1, LANES * N, N);   // d2 now lives in that pool
            repeat (20) @(posedge clk);
        end
    endtask

    // matrices: C1 = A x B written back into pool A (to_b = 0) or B (to_b = 1), then
    //           C2 = C1 x E  (C1 in pool A, E in pool B)   or   C2 = F x C1  (F in pool A, C1 in pool B)
    task automatic test_wb_matmul(input string name, input bit to_b, input int m, input int k, input int n, input int p,
                                  input int src_gap, input int sink_lo, input int lite);
        int na, nb, nc1, nc2, ne;
        bit ok;
        begin
            test_id = test_id + 1;
            na  = m * ((k + LANES - 1) / LANES);
            nb  = k * ((n + LANES - 1) / LANES);
            nc1 = m * ((n + LANES - 1) / LANES);
            nc2 = to_b ? p * ((n + LANES - 1) / LANES) : m * ((p + LANES - 1) / LANES);          // F x C1 is p x n, C1 x E is m x p
            ne  = to_b ? p * ((m + LANES - 1) / LANES) : n * ((p + LANES - 1) / LANES);          // F is p x m, E is n x p
            $display("\n==== test %0d: %0s ====", test_id, name);
            $display("     C1 = A(%0dx%0d) x B(%0dx%0d) into pool %0s, then C2 = %0s  (%0d, %0d words)  src_gap=%0d%% sink_lo=%0d%% lite=%0d%%",
                     m, k, k, n, to_b ? "B" : "A", to_b ? "F x C1" : "C1 x E", nc1, nc2, src_gap, sink_lo, lite);
            p_src_gap = src_gap; p_sink_lo = sink_lo; p_lite = lite;
            qmag = qmag_for((m + n + p) * k);                   // C1 is summed over K, C2 over N (or M): keep every sum inside +-1.0
            if (qmag > 4095) qmag = 4095;
            for (int i = 0; i < na; i++) dram[A_BASE/WB + i] = rword();
            for (int i = 0; i < nb; i++) dram[B_BASE/WB + i] = rword();
            for (int i = 0; i < ne; i++) dram[E_BASE/WB + i] = rword();
            for (int i = 0; i <= nc2; i++) dram[R_BASE/WB + 512 + i] = GUARD;
            show_in("A", A_BASE/WB, na);
            show_in("B", B_BASE/WB, nb);
            show_in(to_b ? "F" : "E", E_BASE/WB, ne);

            // expected: C1, then C2 from C1 (kept in a scratch area of the DRAM model)
            exp_matmul_gen(A_BASE/WB, B_BASE/WB, m, k, n, 0);
            for (int i = 0; i < nc1; i++) dram[SCR_W + i] = exp_r[i];
            if (to_b) exp_matmul_gen(E_BASE/WB, SCR_W, p, m, n, nc1);
            else      exp_matmul_gen(SCR_W, E_BASE/WB, m, n, p, nc1);

            plen = 0;
            emit_mat(4'd0, A_BASE, m, k, 0);                    // d0: A, pool A word 0
            emit_mat(4'd1, B_BASE, k, n, 0);                    // d1: B, pool B word 0
            if (to_b) emit_mat(4'd4, E_BASE, p, m, 512);        // d4: F (p x m) in pool A word 512
            else      emit_mat(4'd4, E_BASE, n, p, 512);        // d4: E (n x p) in pool B word 512
            emit_dst(4'd2, R_BASE, 700, 0, to_b ? 2'b10 : 2'b01);   // C1: word 700 of the pool it is written into (never stored)
            emit_dst(4'd3, R_BASE + WB * 512, 0);                // C2: output buffer word 0
            emit(i_vload_pair(4'd0, 4'd1));
            emit(i_vload(4'd4, to_b ? POOL_A : POOL_B));
            emit(i_comp(OP_MMUL, 4'd2, 4'd0, 4'd1));            // C1 goes to the pool its SET_LBASE names
            emit(to_b ? i_comp(OP_MMUL, 4'd3, 4'd4, 4'd2) : i_comp(OP_MMUL, 4'd3, 4'd2, 4'd4));
            emit(i_vstore(4'd3));                               // only C2 can be stored; C1 is checked through C2
            emit(i_wait(4'd3, 1'b1));

            run_prog(name, 3000 + (nc1 + nc2) * 10, ok);
            check_result("C2 computed from the written-back C1", R_BASE/WB + 512, nc1, nc2);
            if (ok) check_desc(4'd2, to_b ? POOL_B : POOL_A, 700, m, n, nc1);
            qmag = QMAG_DEF;
            repeat (20) @(posedge clk);
        end
    endtask

    // a load into the buffer a compute writes must wait for that compute: d2 = d0 + d1 is written back into
    // pool A, d5 is loaded into pool A right behind it (waits), then d6 = d5 + d1
    task automatic test_wb_load_wait(input int src_gap, input int sink_lo, input int lite);
        localparam int N = 16;
        bit ok;
        begin
            test_id = test_id + 1;
            $display("\n==== test %0d: a load into the pool a compute writes waits for the compute ====", test_id);
            p_src_gap = src_gap; p_sink_lo = sink_lo; p_lite = lite;
            for (int i = 0; i < N; i++) begin
                dram[A_BASE/WB + i] = rword();
                dram[B_BASE/WB + i] = rword();
                dram[E_BASE/WB + i] = rword();
            end
            for (int i = 0; i <= N; i++) begin
                dram[R_BASE/WB + i]       = GUARD;
                dram[R_BASE/WB + 128 + i] = GUARD;
            end
            for (int i = 0; i < N; i++) begin
                exp_r[i]     = lane_op(dram[E_BASE/WB + i], dram[B_BASE/WB + i], 1'b0);                                      // d6 = X + B
                exp_r[N + i] = lane_op(lane_op(dram[A_BASE/WB + i], dram[B_BASE/WB + i], 1'b0), dram[B_BASE/WB + i], 1'b1);   // d7 = (A + B) - B
            end
            show_in("A", A_BASE/WB, N);
            show_in("B", B_BASE/WB, N);
            show_in("X (loaded behind the compute)", E_BASE/WB, N);

            plen = 0;
            emit_mat(4'd0, A_BASE, 1, LANES * N, 0);                // d0: pool A word 0
            emit_mat(4'd1, B_BASE, 1, LANES * N, 0);                // d1: pool B word 0
            emit_mat(4'd5, E_BASE, 1, LANES * N, 300);              // d5: loaded into pool A while d2 is written into pool A
            emit_dst(4'd2, R_BASE, 100, 0, 2'b01);              // d2: lives in pool A word 100 (never stored)
            emit_dst(4'd6, R_BASE,           200);              // d6: output buffer word 200
            emit_dst(4'd7, R_BASE + WB * 128, 300);              // d7: output buffer word 300
            emit(i_vload_pair(4'd0, 4'd1));
            emit(i_comp(OP_VADD, 4'd2, 4'd0, 4'd1));            // d2 goes into pool A
            emit(i_vload(4'd5, POOL_A));                        // must wait until the compute is done
            emit(i_comp(OP_VADD, 4'd6, 4'd5, 4'd1));
            emit(i_comp(OP_VSUB, 4'd7, 4'd2, 4'd1));            // (A + B) - B = A: checks the written-back d2
            emit(i_vstore(4'd6));
            emit(i_vstore(4'd7));
            emit(i_wait(4'd7, 1'b1));

            run_prog("load into the written pool waits", 1500, ok);
            check_result("R1 = the load behind the compute + B", R_BASE/WB,       0, N);
            check_result("R2 = (A + B) - B from the written-back d2", R_BASE/WB + 128, N, N);
            repeat (20) @(posedge clk);
        end
    endtask

    // d2 = d0 + d1 written back into pool A (to_b = 0) or B (to_b = 1) at dbase; A and B at abase / bbase. A region
    // that overlaps only the OTHER buffer's source is fine (different BRAM).
    task automatic test_wb_single(input string name, input bit to_b, input int abase, input int bbase, input int dbase);
        localparam int N = 16;
        bit ok;
        begin
            test_id = test_id + 1;
            $display("\n==== test %0d: %0s ====", test_id, name);
            p_src_gap = 0; p_sink_lo = 0; p_lite = 0;
            for (int i = 0; i < N; i++) begin
                dram[A_BASE/WB + i] = rword();
                dram[B_BASE/WB + i] = rword();
                dram[E_BASE/WB + i] = rword();
                // d3 = d2 - d4 (d2 in pool A) or d4 - d2 (d2 in pool B), d2 = A + B is only in the input buffer
                exp_r[i] = to_b ? lane_op(dram[E_BASE/WB + i], lane_op(dram[A_BASE/WB + i], dram[B_BASE/WB + i], 1'b0), 1'b1)
                                : lane_op(lane_op(dram[A_BASE/WB + i], dram[B_BASE/WB + i], 1'b0), dram[E_BASE/WB + i], 1'b1);
            end
            for (int i = 0; i <= N; i++) dram[R_BASE/WB + i] = GUARD;
            show_in("A", A_BASE/WB, N);
            show_in("B", B_BASE/WB, N);
            show_in("E", E_BASE/WB, N);

            plen = 0;
            emit_mat(4'd0, A_BASE, 1, LANES * N, abase);
            emit_mat(4'd1, B_BASE, 1, LANES * N, bbase);
            emit_mat(4'd4, E_BASE, 1, LANES * N, 300);              // d4: in the buffer the result does not go to
            emit_dst(4'd2, R_BASE, dbase, 0, to_b ? 2'b10 : 2'b01);   // d2: the written-back result (never stored)
            emit_dst(4'd3, R_BASE, 600);                        // d3: output buffer word 600
            emit(i_vload_pair(4'd0, 4'd1));
            emit(i_vload(4'd4, to_b ? POOL_A : POOL_B));
            emit(i_comp(OP_VADD, 4'd2, 4'd0, 4'd1));
            emit(to_b ? i_comp(OP_VSUB, 4'd3, 4'd4, 4'd2) : i_comp(OP_VSUB, 4'd3, 4'd2, 4'd4));
            emit(i_vstore(4'd3));
            emit(i_wait(4'd3, 1'b1));

            run_prog(name, 800, ok);
            check_result("d3 computed from the written-back d2", R_BASE/WB, 0, N);
            if (ok) check_desc(4'd2, to_b ? POOL_B : POOL_A, dbase, 1, LANES * N, N);
            repeat (20) @(posedge clk);
        end
    endtask

    // =========================================================================
    // the highest descriptors (d8..d15) of the 16-entry table: loads, VADD, VMUL.S, VDOT and MMUL on high ids,
    // results stored through VSTORE of a high id. Checks that every instruction field carries a 5-bit id correctly.
    //   d10 = A (4x8, pool A), d11 = B (4x8, pool B), d9 = scalar (pool A), d14 = E (8x5, pool B)
    //   d15 = d10 + d11, d12 = d9 * d11 (VMUL.S), d13 = d10 . d11, d8 = d10 x d14
    // =========================================================================
    task automatic test_high_ids(input int src_gap, input int sink_lo, input int lite);
        localparam int NA = 4;                                  // A and B: 4 rows x 1 word, E: 8 rows x 1 word
        bit ok;
        begin
            test_id = test_id + 1;
            $display("\n==== test %0d: compute and load/store with descriptor ids d8..d15 ====", test_id);
            p_src_gap = src_gap; p_sink_lo = sink_lo; p_lite = lite;
            qmag = qmag_for(32);                                 // the VDOT sums 32 products, the MMUL 8
            for (int i = 0; i < NA; i++) dram[A_BASE/WB + i] = rword();
            for (int i = 0; i < NA; i++) dram[B_BASE/WB + i] = rword();
            for (int i = 0; i < 8;  i++) dram[E_BASE/WB + i] = rword();
            dram[E_BASE/WB + 512] = rword();                     // the scalar, in its own word
            show_in("A (4x8)", A_BASE/WB, NA);
            show_in("B (4x8)", B_BASE/WB, NA);
            show_in("E (8x5)", E_BASE/WB, 8);
            show_in("scalar (lane 0 is the value)", E_BASE/WB + 512, 1);
            for (int i = 0; i <= NA; i++) begin
                dram[R_BASE/WB + i]       = GUARD;
                dram[R_BASE/WB + 128 + i] = GUARD;
                dram[R_BASE/WB + 384 + i] = GUARD;
            end
            dram[R_BASE/WB + 256] = GUARD;
            dram[R_BASE/WB + 257] = GUARD;

            for (int i = 0; i < NA; i++) begin
                exp_r[i]      = lane_op (dram[A_BASE/WB + i], dram[B_BASE/WB + i], 1'b0);                  // d15
                exp_r[NA + i] = lane_mul(dram[E_BASE/WB + 512], dram[B_BASE/WB + i], 1'b1);                // d12
            end
            exp_r[2*NA] = ref_dot(4, 8);                                                                   // d13
            exp_matmul_gen(A_BASE/WB, E_BASE/WB, 4, 8, 5, 2*NA + 1);                                       // d8: NA words

            plen = 0;
            emit_mat(5'd10, A_BASE,            4, 8, 0);        // A: pool A word 0
            emit_mat(5'd11, B_BASE,            4, 8, 0);        // B: pool B word 0
            emit_mat(5'd9,  E_BASE + WB * 512, 1, 1, 300);      // the scalar: pool A word 300
            emit_mat(5'd14, E_BASE,            8, 5, 500);      // E: pool B word 500
            emit_dst(5'd15, R_BASE,            0);              // VADD result, output words 0..3
            emit_dst(5'd12, R_BASE + WB * 128, 20);             // VMUL.S result, words 20..23
            emit_dst(5'd13, R_BASE + WB * 256, 40);             // VDOT result, word 40
            emit_dst(5'd8,  R_BASE + WB * 384, 50);             // MMUL result, words 50..53
            emit(i_vload_pair(5'd10, 5'd11));
            emit(i_vload(5'd9, POOL_A));
            emit(i_vload(5'd14, POOL_B));
            emit(i_comp  (OP_VADD, 5'd15, 5'd10, 5'd11));
            emit(i_comp_s(OP_VMUL, 5'd12, 5'd9,  5'd11));
            emit(i_comp  (OP_VDOT, 5'd13, 5'd10, 5'd11));
            emit(i_comp  (OP_MMUL, 5'd8,  5'd10, 5'd14));
            emit(i_vstore(5'd15));
            emit(i_vstore(5'd12));
            emit(i_vstore(5'd13));
            emit(i_vstore(5'd8));
            emit(i_wait(5'd8, 1'b1));

            run_prog("descriptor ids d8..d15", 2000, ok);
            check_result("d15 = d10 + d11       ", R_BASE/WB,       0,        NA);
            check_result("d12 = scalar d9 * d11 ", R_BASE/WB + 128, NA,       NA);
            check_result("d13 = d10 . d11       ", R_BASE/WB + 256, 2*NA,     1);
            check_result("d8  = d10 x d14       ", R_BASE/WB + 384, 2*NA + 1, NA);
            if (ok) begin
                check_desc(5'd10, POOL_A, 0,   4, 8, NA);
                check_desc(5'd11, POOL_B, 0,   4, 8, NA);
                check_desc(5'd15, POOL_R, 0,   4, 8, NA);
                check_desc(5'd8,  POOL_R, 50,  4, 5, NA);
            end
            qmag = QMAG_DEF;
            repeat (20) @(posedge clk);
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
        $dumpfile("simd_program_tb.vcd");
        $dumpvars(0, simd_program_tb);
        for (int i = 0; i < DRAM_WORDS; i++) dram[i] = '0;
        plen = 0;

        repeat (10) @(posedge clk);
        rstn = 1;
        repeat (5) @(posedge clk);

        // ---- vectors (rows = 1), placed at BRAM word 0 ----
        //              name                                   words pair  gap lo lite
        test_ab("ideal DMAs, VLOAD_PAIR",                        16, 1,    0,  0,  0);
        test_ab("ideal DMAs, separate VLOADs + WAIT",            16, 0,    0,  0,  0);
        test_ab("single word",                                    1, 1,    0,  0,  0);
        test_ab("read DMAs with random valid bubbles",           40, 1,   50,  0,  0);
        test_ab("write DMA random ready down",                   40, 1,    0, 60,  0);
        test_ab("AXI-Lite config channels stall randomly",       24, 1,    0,  0, 60);
        test_ab("everything random",                            128, 0,   40, 50, 40);
        test_ab("256 words",                                    256, 1,   20, 30, 20);
        test_ab("257 words (no 256-word slot cap any more)",    257, 1,    0,  0,  0);
        //                                                      words pair gap lo lite  dA   dB   dR
        test_ab("other ids: A=d5 B=d3 R=d9",                      40, 1,    0,  0,  0, 4'd5, 4'd3, 4'd9);
        test_ab("other ids, separate VLOADs",                    100, 0,   30, 30,  0, 4'd2, 4'd6, 4'd15);
        test_ab("ids sharing id[1:0] no longer overlap",         256, 1,   10, 10, 10, 4'd3, 4'd7, 4'd11);
        //                                                      words pair gap lo lite  dA   dB   dR  sub
        test_ab("VSUB, ideal DMAs",                               40, 1,    0,  0,  0, 4'd0, 4'd1, 4'd2, 1'b1);
        test_ab("VSUB, random stalls, other ids",                100, 0,   30, 40, 30, 4'd6, 4'd9, 4'd12, 1'b1);

        // ---- matrices (rows x cols 16-bit elements, rows padded to whole words) ----
        //              name                                        rows cols pair gap lo lite  dA   dB   dR   sub  baseA baseB baseR
        test_mat("matrix 8x8",                                         8,   8, 1,   0,  0,  0, 4'd0, 4'd1, 4'd2, 1'b0,    0,    0,    0);
        test_mat("matrix 5x34 (cols padded to 48)",                    5,  2 * LANES + 2, 1,   0,  0,  0, 4'd0, 4'd1, 4'd2, 1'b0,    0,    0,    0);
        test_mat("matrix 16x40 VSUB, random stalls",                  16,  40, 0,  30, 40, 30, 4'd4, 4'd5, 4'd6, 1'b1,    0,    0,    0);
        test_mat("matrix 3x1 (one element per row)",                   3,   1, 1,   0,  0,  0, 4'd0, 4'd1, 4'd2, 1'b0,    0,    0,    0);
        test_mat("matrix 32x32",                                      32,  32, 1,  10, 20, 10, 4'd0, 4'd1, 4'd2, 1'b0,    0,    0,    0);
        test_mat("matrix 64x256 fills the whole 1024-word buffer",    64,  16 * LANES, 1,   0,  0,  0, 4'd0, 4'd1, 4'd2, 1'b0,    0,    0,    0);
        test_mat("matrix 64x256 VSUB with stalls",                    64,  16 * LANES, 0,  20, 30, 20, 4'd7, 4'd8, 4'd9, 1'b1,    0,    0,    0);
        test_mat("matrix 100x7: 7-cycle footprint",                  100,   7, 1,   0,  0,  0, 4'd0, 4'd1, 4'd2, 1'b0,    0,    0,    0);
        test_mat("matrix 100x8, SET_SHAPEs back to back",            100,   8, 1,   0,  0,  0, 4'd0, 4'd1, 4'd2, 1'b0,    0,    0,    0, 1'b1);
        test_mat("matrix 127x16, SET_SHAPEs back to back",           127,  16, 0,  20, 20,  0, 4'd3, 4'd4, 4'd5, 1'b0,    0,    0,    0, 1'b1);

        // ---- matrix instructions MADD / MSUB vs vector instructions VADD / VSUB ----
        //   a matrix op works row by row and writes 0 into the unused lanes at the end of every row;
        //   a vector op walks the footprint flat and computes every lane
        //              name                                         rows cols pair gap lo lite  dA   dB   dR   sub  baseA baseB baseR tight opmode
        test_mat("MADD 5x34: 2 valid lanes in every 3rd word",          5,  2 * LANES + 2, 1,   0,  0,  0, 4'd0, 4'd1, 4'd2, 1'b0,    0,    0,    0, 1'b0, 1);
        test_mat("MSUB 5x34: 2 valid lanes in every 3rd word",          5,  2 * LANES + 2, 1,   0,  0,  0, 4'd0, 4'd1, 4'd2, 1'b1,    0,    0,    0, 1'b0, 1);
        test_mat("VADD on the same 5x34 data: flat, no masking",        5,  2 * LANES + 2, 1,   0,  0,  0, 4'd0, 4'd1, 4'd2, 1'b0,    0,    0,    0, 1'b0, 0);
        test_mat("VSUB on a 7x3 matrix: flat, no masking",              7,   3, 1,   0,  0,  0, 4'd0, 4'd1, 4'd2, 1'b1,    0,    0,    0, 1'b0, 0);
        test_mat("MADD 7x3: 3 valid lanes, one word per row",           7,   3, 1,   0,  0,  0, 4'd0, 4'd1, 4'd2, 1'b0,    0,    0,    0);
        test_mat("MSUB 9x1: 1 valid lane, one word per row",            9,   1, 0,  20, 20, 20, 4'd5, 4'd6, 4'd7, 1'b1,    0,    0,    0);
        test_mat("MADD on one row (rows = 1, cols = 6)",                1,   6, 1,   0,  0,  0, 4'd0, 4'd1, 4'd2, 1'b0,    0,    0,    0, 1'b0, 1);
        test_mat("MADD 33x129: 1 valid lane in the 9th word of a row", 33,  8 * LANES + 1, 1,  10, 20, 10, 4'd0, 4'd1, 4'd2, 1'b0,    0,    0,    0);
        test_mat("MSUB 20x30 with stalls, other ids and bases",        20,  30, 0,  30, 40, 30, 4'd9, 4'd10, 4'd11, 1'b1,  50,  400,  600);
        test_mat("MADD 64x256: whole buffer, no padding",              64,  16 * LANES, 1,   0,  0,  0, 4'd0, 4'd1, 4'd2, 1'b0,    0,    0,    0);
        test_mat("MADD 33x493: 1023 words, padding in every row",      33,  31 * LANES - 3, 0,  15, 15, 15, 4'd0, 4'd1, 4'd2, 1'b0,    0,    0,    0);

        // ---- manual placement (SET_LBASE) ----
        test_mat("placed at the end of the buffer (base 1000)",        4,  6 * LANES, 1,   0,  0,  0, 4'd0, 4'd1, 4'd2, 1'b0, 1000, 1000, 1000);
        test_mat("A, B and R at different bases",                     10,  5 * LANES, 1,   0,  0,  0, 4'd0, 4'd1, 4'd2, 1'b0,  100,  300,  500);
        test_mat("last word of the buffer (base 1023, 1 word)",        1,   4, 1,   0,  0,  0, 4'd0, 4'd1, 4'd2, 1'b0, 1023, 1023, 1023);
        test_two_ops(0, 0, 0);
        test_two_ops(30, 40, 30);
        test_reuse_input(0, 0, 0);
        test_reuse_input(20, 20, 20);
        test_reuse_output(0, 60, 0);
        test_reuse_output(10, 70, 20);

        // ---- tiles of a bigger matrix (32 rows x 64 words in DRAM), SET_STRIDE ----
        //             name                                              rows cols r0 c0w pitch bcon rcon sub  gap lo lite
        test_tile("tile 8x64 elements inside the big matrix",              8,  4 * LANES,  4,  8,  64, 1'b0, 1'b0, 1'b0,  0,  0,  0);
        test_tile("tile 16x128 VSUB with random stalls",                  16,  8 * LANES, 10, 20,  64, 1'b0, 1'b0, 1'b1, 30, 40, 30);
        test_tile("tile 32x512: 1024 words, 32 transactions per load",    32, 32 * LANES,  0, 16,  64, 1'b0, 1'b0, 1'b0, 10, 20, 10);
        test_tile("strided A, packed B, strided R",                       12,  6 * LANES,  3, 30,  64, 1'b1, 1'b0, 1'b0,  0,  0,  0);
        test_tile("strided A and B, packed R",                            10,  10 * LANES, 20,  5,  64, 1'b0, 1'b1, 1'b1, 20, 30, 20);
        test_tile("all packed except A",                                   9,  3 * LANES,  7, 50,  64, 1'b1, 1'b1, 1'b0,  0, 50,  0);
        test_tile("stride == row size: one transaction",                   8, 64 * LANES,  2,  0,  64, 1'b0, 1'b0, 1'b0,  0,  0,  0);
        test_tile("single row with a stride: one transaction",             1,  8 * LANES,  9, 11,  64, 1'b0, 1'b0, 1'b0,  0,  0,  0);
        test_tile("one word per tile row (cols = LANES)",                 20,   LANES,  5, 33,  64, 1'b0, 1'b0, 1'b1,  0,  0,  0);
        test_tile("tile 6x34 elements: padded last word of every row",       6,  2 * LANES + 2,  8,  3,  64, 1'b0, 1'b0, 1'b0,  0,  0,  0);
        test_tile("tile 9x19 MSUB, A strided, B and R packed",            9,   LANES + 3,  1, 40,  64, 1'b1, 1'b1, 1'b1, 20, 20, 20);
        test_tile("pitch 17 words (not a power of two)",                  11,  7 * LANES, 12,  6,  17, 1'b0, 1'b0, 1'b0, 20, 20, 20);
        for (int t = 0; t < 8; t++) begin
            int rows, cw, r0, c0w;
            rows = $urandom_range(1, 24);
            cw   = $urandom_range(1, 20);
            r0   = $urandom_range(0, 32 - rows);
            c0w  = $urandom_range(0, 64 - cw);
            test_tile($sformatf("random tile #%0d (%0dx%0d words at row %0d, word %0d)", t, rows, cw, r0, c0w),
                      rows, LANES * cw, r0, c0w, 64, $urandom_range(0, 1), $urandom_range(0, 1), $urandom_range(0, 1),
                      $urandom_range(0, 60), $urandom_range(0, 70), $urandom_range(0, 50));
        end

        for (int t = 0; t < 10; t++) begin
            int ra, rb, rr, rows, cols, n, ba, bb, br;
            ra = $urandom_range(0, 15);
            do rb = $urandom_range(0, 15); while (rb == ra);
            do rr = $urandom_range(0, 15); while (rr == ra || rr == rb);
            rows = $urandom_range(1, 16);
            cols = $urandom_range(1, 15 * LANES);
            n    = rows * ((cols + LANES - 1) / LANES);
            ba   = $urandom_range(0, 1024 - n);
            bb   = $urandom_range(0, 1024 - n);
            br   = $urandom_range(0, 1024 - n);
            test_mat($sformatf("random #%0d (%0dx%0d, A=d%0d@%0d B=d%0d@%0d R=d%0d@%0d)", t, rows, cols, ra, ba, rb, bb, rr, br),
                     rows, cols, $urandom_range(0, 1), $urandom_range(0, 70), $urandom_range(0, 80), $urandom_range(0, 60),
                     ra[4:0], rb[4:0], rr[4:0], $urandom_range(0, 1), ba, bb, br);
        end

        // ---- every compute instruction on scalars, vectors and matrices ----
        //   scalar = 1x1, vector = one row, matrix = several rows; odd widths exercise the row padding.
        //   Odd shapes run with random DMA stalls.
        begin : arith_matrix
            int g, lo, lt;
            for (int o = 0; o < 6; o++)
                for (int s = 0; s < 5; s++) begin
                    g = (s % 2) * 30; lo = (s % 2) * 40; lt = (s % 2) * 20;
                    test_arith($sformatf("%0s on a %0s", arith_name(o), shape_name(s)), arith_op(o),
                               shape_rows(s), shape_cols(s), 1'b0, g, lo, lt);
                end

            // scalar x vector / matrix: VMUL with bit 14, srcA is a 1x1 scalar whose lane 0 goes to every lane
            for (int s = 0; s < 5; s++) begin
                g = (s % 2) * 30; lo = (s % 2) * 40; lt = (s % 2) * 20;
                test_arith($sformatf("VMUL.S: scalar x %0s", shape_name(s)), OP_VMUL,
                           shape_rows(s), shape_cols(s), 1'b1, g, lo, lt);
            end
        end

        // ---- full 16-bit range (qmag = 0): the add / subtract / multiply wrap-around corners ----
        //   every other test uses bounded Q1.15 operands (qmag), where nothing overflows
        qmag = 0;
        test_arith("VADD full range: 16-bit wrap-around",              OP_VADD, 1, 64, 1'b0,  0,  0,  0);
        test_arith("VSUB full range: 16-bit wrap-around",              OP_VSUB, 1, 64, 1'b0,  0,  0,  0);
        test_arith("MADD full range on a 6x34 matrix, padding 0",      OP_MADD, 6, 2 * LANES + 2, 1'b0,  0,  0,  0);
        test_arith("VMUL full range: truncated product, -1 x -1 wraps", OP_VMUL, 1, 64, 1'b0,  0,  0,  0);
        qmag = QMAG_DEF;

        // ---- bigger operands and placement of the result ----
        test_arith("VMUL 64x256: whole buffer",                          OP_VMUL, 64, 16 * LANES, 1'b0,  0,  0,  0);
        test_arith("VDOT 64x256: 16384 products summed in the accumulators", OP_VDOT, 64, 16 * LANES, 1'b0, 20, 30, 20);
        test_arith("VMUL.S scalar x 63x253, stalls",                     OP_VMUL, 63, 16 * LANES - 3, 1'b1, 15, 15, 15);
        test_arith("VDOT 4x64, result at output word 1023 (one word)",   OP_VDOT,  4, 64, 1'b0,  0,  0,  0, 1023);
        test_arith("VDOT 8x25, result placed at output word 500",        OP_VDOT,  8, 25, 1'b0, 30, 40, 30,  500);

        // ---- directed values (Q1.15: 0x4000 = 0.5, 0x2000 = 0.25, 0xC000 = -0.5) ----
        test_arith("directed scalar add:  0.5 + 0.25",     OP_VADD, 1, 1, 1'b0, 0, 0, 0, 0, 1'b1, 16'h4000, 16'h2000);
        expect_lane0("0.5 + 0.25", 16'h6000);
        test_arith("directed scalar sub:  0.5 - 0.25",     OP_VSUB, 1, 1, 1'b0, 0, 0, 0, 0, 1'b1, 16'h4000, 16'h2000);
        expect_lane0("0.5 - 0.25", 16'h2000);
        test_arith("directed scalar mul:  0.5 * 0.25",     OP_VMUL, 1, 1, 1'b0, 0, 0, 0, 0, 1'b1, 16'h4000, 16'h2000);
        expect_lane0("0.5 * 0.25", 16'h1000);
        test_arith("directed scalar mul:  -0.5 * 0.25",    OP_VMUL, 1, 1, 1'b0, 0, 0, 0, 0, 1'b1, 16'hC000, 16'h2000);
        expect_lane0("-0.5 * 0.25", 16'hF000);
        test_arith("directed VMUL.S: scalar 0.5 times 4 x 0.25", OP_VMUL, 1, 4, 1'b1, 0, 0, 0, 0, 1'b1, 16'h4000, 16'h2000);
        expect_lane0("0.5 * 0.25 (lane 0)", 16'h1000);
        test_arith("directed dot, 1 element:  0.5 * 0.25", OP_VDOT, 1, 1, 1'b0, 0, 0, 0, 0, 1'b1, 16'h4000, 16'h2000);
        expect_lane0("dot of one element", 16'h1000);
        test_arith("directed dot, 4 elements: 4 * (0.5 * 0.25)", OP_VDOT, 1, 4, 1'b0, 0, 0, 0, 0, 1'b1, 16'h4000, 16'h2000);
        expect_lane0("dot of 4 elements", 16'h4000);
        test_arith("directed dot, 6 elements: the padding lanes of the word must not count", OP_VDOT, 1, 6, 1'b0, 0, 0, 0, 0, 1'b1, 16'h4000, 16'h2000);
        expect_lane0("dot of 6 elements", 16'h6000);

        // ---- several compute instructions in one program ----
        test_chain(0, 0, 0);
        test_chain(30, 40, 30);

        // ---- matrix multiply C = A x B (A is m x k, B is k x n, C is m x n) ----
        //   every PE accumulates one output column of the output word, A[i][k] is broadcast, B row-major
        //              name                                                  m   k   n  gap  lo lite  C base
        test_matmul_directed();
        test_matmul("1x1 times 1x1",                                          1,  1,  1,   0,  0,  0);
        test_matmul("1x4 times 4x4: one output word, one row",                1,  4,  4,   0,  0,  0);
        test_matmul("4x4 times 4x4",                                          4,  4,  4,   0,  0,  0);
        test_matmul("K = 1: 5x1 times 1x9 (outer product)",                   5,  1,  9,   0,  0,  0);
        test_matmul("3x5 times 5x7: K and N not multiples of 4",              3,  5,  7,   0,  0,  0);
        test_matmul("4x20 times 20x40: N spans 3 words",                       4, 20, 40,   0,  0,  0);
        test_matmul("3x35 times 35x50: K and N both span several words",       3, 35, 50,  10, 20, 10);
        test_matmul("1x16 times 16x1: a dot product as a matmul",             1, 16,  1,   0,  0,  0);
        test_matmul("8x8 times 8x8",                                          8,  8,  8,   0,  0,  0);
        test_matmul("6x10 times 10x6 with stalls",                            6, 10,  6,  30, 40, 30);
        test_matmul("16x16 times 16x16",                                     16, 16, 16,  10, 20, 10);
        test_matmul("4x6 times 6x9, C at output word 500",                    4,  6,  9,   0,  0,  0, 500);
        test_matmul("32x32 times 32x32 with stalls",                         32, 32, 32,  20, 30, 20);
        test_matmul("256x16 times 16x64: C fills the whole output buffer",  256, 16, 64,   0,  0,  0);
        test_matmul("1x1000 times 1000x1: long accumulation",                 1,1000,  1,   0,  0,  0);
        test_matmul("vector x matrix: 1x5 times 5x6 (K, N not multiples of 4)", 1,  5,  6,   0,  0,  0);
        test_matmul("vector x matrix: 1x9 times 9x13 with stalls",            1,  9, 13,  30, 40, 30);
        test_matmul_chain(5, 6, 7,   0,  0,  0);
        test_matmul_chain(9, 13, 10, 30, 40, 30);
        for (int t = 0; t < 10; t++) begin
            int m, k, n;
            m = $urandom_range(1, 12);
            k = $urandom_range(1, 20);
            n = $urandom_range(1, 40);
            test_matmul($sformatf("random matmul #%0d (%0dx%0d times %0dx%0d)", t, m, k, k, n), m, k, n,
                        $urandom_range(0, 60), $urandom_range(0, 70), $urandom_range(0, 50));
        end
        // the DPU must go back to the other operations after a matmul
        test_arith("VADD after a matmul",  OP_VADD, 6, 10, 1'b0, 0, 0, 0);
        test_arith("VDOT after a matmul",  OP_VDOT, 6, 10, 1'b0, 0, 0, 0);
        test_arith("VMUL after a matmul",  OP_VMUL, 6, 10, 1'b0, 0, 0, 0);

        // ---- results written into input buffer A / B instead of the output buffer (destination pool field) ----
        //   they are used as operands of the next compute (not stored); the monitors check that no load into the
        //   written buffer overlaps the compute and that no compute starts while a load into it is in flight
        test_wb_vec("result into pool A: C1 = A + B, then C1 * E and C1 - E", 1'b0,  0,  0,  0);
        test_wb_vec("result into pool B: C1 = A + B, then E * C1 and E - C1", 1'b1,  0,  0,  0);
        test_wb_vec("result into pool A with stalls",                     1'b0, 30, 40, 30);
        test_wb_vec("result into pool B with stalls",                     1'b1, 30, 40, 30);
        test_wb_matmul("(A x B) x E: C1 written back into pool A",        1'b0, 5,  6,  7, 9,   0,  0,  0);
        test_wb_matmul("F x (A x B): C1 written back into pool B",        1'b1, 5,  6,  7, 9,   0,  0,  0);
        test_wb_matmul("(A x B) x E with stalls",                         1'b0, 8,  8, 24, 8,  30, 40, 30);
        test_wb_matmul("F x (A x B) with stalls, K and N not multiples of 4", 1'b1, 3, 13, 34, 5, 30, 40, 30);
        test_wb_load_wait(0, 0, 0);
        test_wb_load_wait(30, 40, 30);
        //                 name                                                           to_b  abase bbase dbase
        test_wb_single("pool A result overlapping only buffer B's source",              1'b0,  100,    0,    0);
        test_wb_single("pool B result overlapping only buffer A's source",              1'b1,    0,  100,    0);

        // ---- the highest descriptors of the 16-entry table (the id field is 5 bits, ids 16..31 are errors) ----
        //              name                                              rows cols pair gap lo lite  dA      dB      dR     sub baseA baseB baseR
        test_mat("high ids: A=d10 B=d15 R=d13, matrix 6x10",                6, 10, 1,   0,  0,  0, 5'd10, 5'd15, 5'd13, 1'b0,    0,    0,    0);
        test_mat("high ids, VLOAD x2 + WAIT, MSUB 5x9 with stalls",         5,  9, 0,  30, 40, 30, 5'd14, 5'd11, 5'd12, 1'b1,    0,    0,    0);
        test_ab("vector with ids A=d15 B=d10 R=d11",                       40, 1,   0,  0,  0, 5'd15, 5'd10, 5'd11);
        test_high_ids(0, 0, 0);
        test_high_ids(30, 40, 30);

        // ---- bad programs ----
        // the random tests configured arbitrary descriptors: start from an empty table
        recover_reset();
        plen = 0; emit({OP_ILLEGAL_UNIMPL, 27'd0});                            // reserved compute opcode, not implemented
        test_err("illegal opcode", 1, -1);

        plen = 0; emit({OP_SET_SCALAR_UNIMPL, 27'd0});                         // SET_SCALAR_HI is not implemented
        test_err("unimplemented SET_SCALAR_HI opcode", 1, -1);

        plen = 0; emit(i_vload(4'd7, POOL_A));                                 // descriptor never configured
        test_err("VLOAD of an unconfigured descriptor", 2, -1);

        plen = 0; emit(i_vload(5'd15, POOL_A));                                // the highest descriptor, never configured
        test_err("VLOAD of an unconfigured descriptor d15", 2, -1);

        // ids beyond the 16-entry table must be rejected, never alias onto a low descriptor
        plen = 0; emit(i_vload(5'd16, POOL_A));
        test_err("VLOAD of descriptor id 16 (beyond the table)", 2, -1);

        plen = 0; emit(i_set(OP_SET_DDR_LO, 5'd31, 16'h1234));
        test_err("SET_DDR_LO of descriptor id 31 (beyond the table)", 2, -1);

        plen = 0; emit_desc(5'd0, A_BASE, 8); emit_desc(5'd1, B_BASE, 8);
        emit(i_vload_pair(5'd0, 5'd1));
        emit(i_comp(OP_VADD, 5'd2, 5'd0, 5'd17));                              // srcB id 17
        test_err("compute with srcB id 17 (beyond the table)", 2, -1);

        plen = 0; emit_desc(5'd0, A_BASE, 8); emit_desc(5'd1, B_BASE, 8);
        emit(i_vload_pair(5'd0, 5'd1));
        emit(i_comp(OP_VADD, 5'd18, 5'd0, 5'd1));                              // dst id 18
        test_err("compute with dst id 18 (beyond the table)", 2, -1);

        plen = 0; emit_desc(4'd0, A_BASE, 8); emit(i_vload(4'd0, POOL_R));     // result pool is not a load target
        test_err("VLOAD into the result pool", 2, -1);

        plen = 0; emit_desc(4'd0, A_BASE, 0); emit(i_vload(4'd0, POOL_A));     // zero length
        test_err("VLOAD with zero columns", 4, -1);

        plen = 0; emit_mat(4'd0, A_BASE, 0, 8, 0); emit(i_vload(4'd0, POOL_A));
        test_err("VLOAD with zero rows", 4, -1);

        plen = 0; emit_mat(4'd0, A_BASE, 57, 18 * LANES, 0); emit(i_vload(4'd0, POOL_A));   // 57 * 18 = 1026 words
        test_err("VLOAD of a 1026-word matrix (buffer is 1024)", 4, -1);

        plen = 0; emit_mat(4'd0, A_BASE, 125, 16 * LANES, 0); emit(i_vload(4'd0, POOL_A));   // 2000 words
        test_err("VLOAD of 2000 words (footprint unit stops early)", 4, -1);

        plen = 0; emit_mat(4'd0, A_BASE, 1, 100 * LANES, 1000); emit(i_vload(4'd0, POOL_A)); // 100 words at base 1000
        test_err("VLOAD placed past the end of the buffer (1000 + 100 > 1024)", 4, -1);

        plen = 0; emit_mat(4'd0, A_BASE, 1, 4, 1024); emit(i_vload(4'd0, POOL_A));   // base == depth
        test_err("VLOAD at base 1024", 4, -1);

        plen = 0; emit_mat(4'd0, A_BASE, 4, 4 * LANES, 0, 3); emit(i_vload(4'd0, POOL_A));  // 4 words per row, pitch 3
        test_err("VLOAD with a pitch smaller than a row", 4, -1);

        plen = 0; emit_mat(4'd0, A_BASE, 4, 4 * LANES, 0); emit_mat(4'd1, B_BASE, 4, 4 * LANES, 0);
        emit_dst(4'd2, R_BASE, 0, 3);                                          // result rows 3 words apart, 4 needed
        emit(i_vload_pair(4'd0, 4'd1));
        emit(i_comp(OP_VADD, 4'd2, 4'd0, 4'd1));
        emit(i_vstore(4'd2));
        test_err("VSTORE with a pitch smaller than a row", 4, -1);

        plen = 0; emit(i_vload(4'd0, POOL_A));
        test_err("INST_COUNT larger than instruction memory", 5, 65);

        // ---- bad compute programs ----
        plen = 0; emit_desc(4'd0, A_BASE, 8); emit_desc(4'd1, B_BASE, 8);
        emit(i_comp(OP_VADD, 4'd2, 4'd0, 4'd1));                               // d0 / d1 never loaded
        test_err("VADD of descriptors that were never loaded", 2, -1);

        plen = 0; emit(i_comp(OP_VADD, 4'd2, 4'd9, 4'd10));                    // d9 / d10 never configured
        test_err("VADD of unconfigured descriptors", 2, -1);

        plen = 0; emit_desc(4'd0, A_BASE, 8); emit_desc(4'd1, B_BASE, 8);
        emit(i_vload_pair(4'd0, 4'd1));
        emit(i_comp(OP_VADD, 4'd0, 4'd0, 4'd1));                               // dst = srcA
        test_err("VADD with dst equal to a source", 2, -1);

        plen = 0; emit_desc(4'd0, A_BASE, 8); emit_desc(4'd1, B_BASE, 8);
        emit(i_vload_pair(4'd0, 4'd1));
        emit(i_comp(OP_VADD, 4'd2, 4'd1, 4'd0));                               // srcA is in pool B, srcB in pool A
        test_err("VADD with swapped pools", 2, -1);

        plen = 0; emit_mat(4'd0, A_BASE, 1, 8 * LANES, 0); emit_mat(4'd1, B_BASE, 1, 4 * LANES, 0);
        emit(i_vload_pair(4'd0, 4'd1));
        emit(i_comp(OP_VADD, 4'd2, 4'd0, 4'd1));                               // 8 words + 4 words
        test_err("VADD with different footprints", 4, -1);

        plen = 0; emit_mat(4'd0, A_BASE, 4, 2 * LANES, 0); emit_mat(4'd1, B_BASE, 8, LANES, 0);
        emit(i_vload_pair(4'd0, 4'd1));
        emit(i_comp(OP_VADD, 4'd2, 4'd0, 4'd1));                               // 8 words each, but 4x8 vs 8x4
        test_err("VADD with the same footprint but a different shape", 4, -1);

        plen = 0; emit_mat(4'd0, A_BASE, 1, 100 * LANES, 0); emit_mat(4'd1, B_BASE, 1, 100 * LANES, 0);
        emit_dst(4'd2, R_BASE, 1000);
        emit(i_vload_pair(4'd0, 4'd1));
        emit(i_comp(OP_VADD, 4'd2, 4'd0, 4'd1));                               // result 100 words at base 1000
        test_err("VADD whose result does not fit at dst's base", 4, -1);

        plen = 0; emit_mat(4'd0, A_BASE, 4, 2 * LANES, 0); emit_mat(4'd1, B_BASE, 8, LANES, 0);
        emit(i_vload_pair(4'd0, 4'd1));
        emit(i_comp(OP_MADD, 4'd2, 4'd0, 4'd1));                               // 8 words each, but 4x8 vs 8x4
        test_err("MADD with the same footprint but a different shape", 4, -1);

        plen = 0; emit_mat(4'd0, A_BASE, 5, 2 * LANES + 2, 0); emit_mat(4'd1, B_BASE, 5, 2 * LANES + 1, 0);
        emit(i_vload_pair(4'd0, 4'd1));
        emit(i_comp(OP_MSUB, 4'd2, 4'd0, 4'd1));                               // 10 vs 9 columns: same words, other shape
        test_err("MSUB with 10 vs 9 columns", 4, -1);

        plen = 0; emit_desc(4'd0, A_BASE, 8); emit_desc(4'd1, B_BASE, 8);
        emit(i_vload_pair(4'd0, 4'd1));
        emit(i_comp(OP_MSUB, 4'd1, 4'd0, 4'd1));                               // dst = srcB
        test_err("MSUB with dst equal to a source", 2, -1);

        plen = 0; emit_desc(4'd0, A_BASE, 8); emit_desc(4'd1, B_BASE, 8);
        emit(i_comp(OP_MADD, 4'd2, 4'd0, 4'd1));                               // d0 / d1 never loaded
        test_err("MADD of descriptors that were never loaded", 2, -1);

        plen = 0; emit_desc(4'd2, R_BASE, 8); emit(i_vstore(4'd2));            // nothing was computed into d2
        test_err("VSTORE of a descriptor that is no compute result", 2, -1);

        // ---- bad programs for VMUL / VMUL.S / VDOT ----
        plen = 0; emit({OP_RESERVED_UNIMPL, 27'd0});                           // reserved compute opcode 00111
        test_err("reserved compute opcode 00111", 1, -1);

        plen = 0; emit_mat(4'd0, A_BASE, 1, 8, 0); emit_mat(4'd1, B_BASE, 1, 32, 0);
        emit(i_vload_pair(4'd0, 4'd1));
        emit(i_comp_s(OP_VMUL, 4'd2, 4'd0, 4'd1));                             // scalar flag, but srcA is 1 x 8
        test_err("VMUL.S with a srcA that is not 1x1", 4, -1);

        plen = 0; emit_mat(4'd0, A_BASE, 1, 1, 0); emit_mat(4'd1, B_BASE, 1, 32, 0);
        emit(i_vload_pair(4'd0, 4'd1));
        emit(i_comp(OP_VMUL, 4'd2, 4'd0, 4'd1));                               // no scalar flag: 1 x 1 against 1 x 32
        test_err("VMUL of a scalar and a vector without the scalar flag", 4, -1);

        plen = 0; emit_mat(4'd0, A_BASE, 1, 8 * LANES, 0); emit_mat(4'd1, B_BASE, 1, 4 * LANES, 0);
        emit(i_vload_pair(4'd0, 4'd1));
        emit(i_comp(OP_VDOT, 4'd2, 4'd0, 4'd1));                               // 8 words against 4 words
        test_err("VDOT with different shapes", 4, -1);

        plen = 0; emit_mat(4'd0, A_BASE, 4, 2 * LANES, 0); emit_mat(4'd1, B_BASE, 8, LANES, 0);
        emit(i_vload_pair(4'd0, 4'd1));
        emit(i_comp(OP_VDOT, 4'd2, 4'd0, 4'd1));                               // same footprint, 4x8 against 8x4
        test_err("VDOT with the same footprint but a different shape", 4, -1);

        plen = 0; emit_desc(4'd0, A_BASE, 8); emit_desc(4'd1, B_BASE, 8);
        emit(i_vload_pair(4'd0, 4'd1));
        emit(i_comp(OP_VDOT, 4'd0, 4'd0, 4'd1));                               // dst = srcA
        test_err("VDOT with dst equal to a source", 2, -1);

        plen = 0; emit_desc(4'd0, A_BASE, 8); emit_desc(4'd1, B_BASE, 8);
        emit(i_comp(OP_VMUL, 4'd2, 4'd0, 4'd1));                               // d0 / d1 never loaded
        test_err("VMUL of descriptors that were never loaded", 2, -1);

        // ---- bad programs for MMUL ----
        plen = 0; emit_mat(4'd0, A_BASE, 4, 8, 0); emit_mat(4'd1, B_BASE, 4, 4, 0);
        emit(i_vload_pair(4'd0, 4'd1));
        emit(i_comp(OP_MMUL, 4'd2, 4'd0, 4'd1));                               // cols(A) = 8, rows(B) = 4
        test_err("MMUL with cols(A) different from rows(B)", 4, -1);

        plen = 0; emit_mat(4'd0, A_BASE, 40, 4, 0); emit_mat(4'd1, B_BASE, 4, 1000, 0);
        emit_dst(4'd2, R_BASE, 0);
        emit(i_vload_pair(4'd0, 4'd1));
        emit(i_comp(OP_MMUL, 4'd2, 4'd0, 4'd1));                               // C = 40 x 63 words = 2520 words
        test_err("MMUL whose result does not fit the output buffer", 4, -1);

        plen = 0; emit_mat(4'd0, A_BASE, 4, 4, 0); emit_mat(4'd1, B_BASE, 4, 4, 0);
        emit_dst(4'd2, R_BASE, 1021);
        emit(i_vload_pair(4'd0, 4'd1));
        emit(i_comp(OP_MMUL, 4'd2, 4'd0, 4'd1));                               // C = 4 words at base 1021: 1025 > 1024
        test_err("MMUL whose result does not fit at dst's base", 4, -1);

        plen = 0; emit_desc(4'd0, A_BASE, 8); emit_desc(4'd1, B_BASE, 8);
        emit(i_vload_pair(4'd0, 4'd1));
        emit(i_comp(OP_MMUL, 4'd0, 4'd0, 4'd1));                               // dst = srcA
        test_err("MMUL with dst equal to a source", 2, -1);

        plen = 0; emit_desc(4'd0, A_BASE, 8); emit_desc(4'd1, B_BASE, 8);
        emit(i_comp(OP_MMUL, 4'd2, 4'd0, 4'd1));                               // d0 / d1 never loaded
        test_err("MMUL of descriptors that were never loaded", 2, -1);

        // ---- bad programs for the destination pool ----
        plen = 0; emit_mat(4'd0, A_BASE, 1, 8 * LANES, 0); emit_mat(4'd1, B_BASE, 1, 8 * LANES, 0); emit_dst(4'd2, R_BASE, 4, 0, 2'b01);
        emit(i_vload_pair(4'd0, 4'd1));
        emit(i_comp(OP_VADD, 4'd2, 4'd0, 4'd1));                               // dst (pool A) words 4..11 overlap srcA words 0..7
        test_err("result into pool A overlapping srcA", 4, -1);

        plen = 0; emit_mat(4'd0, A_BASE, 1, 8 * LANES, 0); emit_mat(4'd1, B_BASE, 1, 8 * LANES, 0); emit_dst(4'd2, R_BASE, 4, 0, 2'b10);
        emit(i_vload_pair(4'd0, 4'd1));
        emit(i_comp(OP_VADD, 4'd2, 4'd0, 4'd1));                               // dst (pool B) words 4..11 overlap srcB words 0..7
        test_err("result into pool B overlapping srcB", 4, -1);

        plen = 0; emit_mat(4'd0, A_BASE, 4, 4, 0); emit_mat(4'd1, B_BASE, 4, 4, 0); emit_dst(4'd2, R_BASE, 2, 0, 2'b01);
        emit(i_vload_pair(4'd0, 4'd1));
        emit(i_comp(OP_MMUL, 4'd2, 4'd0, 4'd1));                               // C (pool A) words 2..5 overlap A words 0..3
        test_err("MMUL result into pool A overlapping srcA", 4, -1);

        plen = 0; emit(i_set_lbase(4'd2, 16'd0, 2'b11));                       // no destination pool 11
        test_err("SET_LBASE with destination pool 11", 1, -1);

        plen = 0; emit_mat(4'd0, A_BASE, 1, 8 * LANES, 0); emit_mat(4'd1, B_BASE, 1, 8 * LANES, 0); emit_dst(4'd2, R_BASE, 100, 0, 2'b01);
        emit(i_vload_pair(4'd0, 4'd1));
        emit(i_comp(OP_VADD, 4'd2, 4'd0, 4'd1));                               // the result goes only into pool A ...
        emit(i_vstore(4'd2));                                                  // ... so it is not in the output buffer
        test_err("VSTORE of a result that was written only into pool A", 2, -1);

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
