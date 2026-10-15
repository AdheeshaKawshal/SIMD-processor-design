`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Testbench: SIMD_wrapper, instruction-program flow (3 DMAs)
//
//   PS (this TB, AXI-Lite master)
//     1. writes a program into instruction memory (0x800 + 4*i),
//     2. writes PROC_INST_COUNT and PROC_CTRL.START,
//     3. polls PROC_STATUS until DONE / ERROR.
//   The program configures descriptors (SET_*), loads vector A and vector B
//   (VLOAD_PAIR, or two VLOADs + WAIT), the DPU adds them, VSTORE writes
//   the result back to "DRAM".
//
//   DMA side (behavioral models of the three AXI DMA IPs, with random behaviour):
//     mm2s_dma_model x2 : AXI-Lite slave (CR/SA/LENGTH/SR) + AXI-Stream source that
//                         reads vector data from the DRAM array. Random tvalid bubbles.
//     s2mm_dma_model    : AXI-Lite slave + AXI-Stream sink that writes into the DRAM
//                         array. Random tready drops, not ready until programmed.
//     All three also stall their AXI-Lite ready signals at random (p_lite).
//
//   Checks: result in DRAM == A + B (64-bit wrap) for every word, nothing written past
//   the end, AXIS rules on the DUT's output stream, error codes for bad programs.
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
                        tdata  <= simd_program_tb.dram[(sa_q >> 3) + sent];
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
                        simd_program_tb.dram[(da_q >> 3) + recv] = tdata;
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

    // ---- DRAM model (64-bit words) and vector locations (byte addresses) ----
    localparam int DRAM_WORDS = 16384;                 // 128 KB
    localparam [31:0] A_BASE = 32'h0000_0000;
    localparam [31:0] B_BASE = 32'h0000_4000;
    localparam [31:0] R_BASE = 32'h0000_8000;
    logic [63:0] dram [0:DRAM_WORDS-1];

    // ---- CSR byte addresses ----
    localparam [15:0] CSR_PROC_CTRL   = 16'h0080;      // bit0 START, bit3 CLR_ERR
    localparam [15:0] CSR_PROC_STATUS = 16'h0084;      // bit0 IDLE, bit1 BUSY, bit2 DONE, bit3 ERROR
    localparam [15:0] CSR_INST_COUNT  = 16'h0088;
    localparam [15:0] CSR_PROC_PC     = 16'h008C;
    localparam [15:0] CSR_ERR_CODE    = 16'h0090;
    localparam [15:0] INSTR_BASE      = 16'h0800;

    // ---- opcodes / pools (architecture/simd_memory_isa.md) ----
    localparam [4:0] OP_SET_DDR_HI  = 5'b10000, OP_SET_DDR_LO  = 5'b10001, OP_SET_SHAPE = 5'b10100,
                     OP_REMOVED_LBASE = 5'b10010,   // SET_LBASE no longer exists: illegal opcode
                     OP_VLOAD       = 5'b11000, OP_VLOAD_PAIR  = 5'b11001, OP_VSTORE    = 5'b11010,
                     OP_WAIT        = 5'b11101;
    localparam [1:0] POOL_A = 2'b00, POOL_B = 2'b01, POOL_R = 2'b10;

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
    wire [63:0] rd_tdata;  wire [7:0] rd_tkeep; wire rd_tvalid; wire rd_tready; wire rd_tlast;

    // read DMA B
    wire [31:0] rdb_awaddr; wire rdb_awvalid; wire rdb_awready;
    wire [31:0] rdb_wdata;  wire [3:0] rdb_wstrb; wire rdb_wvalid; wire rdb_wready;
    wire [1:0]  rdb_bresp;  wire rdb_bvalid; wire rdb_bready;
    wire [31:0] rdb_araddr; wire rdb_arvalid; wire rdb_arready;
    wire [31:0] rdb_rdata;  wire [1:0] rdb_rresp; wire rdb_rvalid; wire rdb_rready;
    wire [63:0] rdb_tdata;  wire [7:0] rdb_tkeep; wire rdb_tvalid; wire rdb_tready; wire rdb_tlast;

    // write DMA
    wire [31:0] wr_awaddr; wire wr_awvalid; wire wr_awready;
    wire [31:0] wr_wdata;  wire [3:0] wr_wstrb; wire wr_wvalid; wire wr_wready;
    wire [1:0]  wr_bresp;  wire wr_bvalid; wire wr_bready;
    wire [31:0] wr_araddr; wire wr_arvalid; wire wr_arready;
    wire [31:0] wr_rdata;  wire [1:0] wr_rresp; wire wr_rvalid; wire wr_rready;
    wire [63:0] wr_tdata;  wire [7:0] wr_tkeep; wire wr_tvalid; wire wr_tready; wire wr_tlast;

    SIMD_wrapper dut (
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
    function automatic [31:0] i_set(input [4:0] op, input [3:0] d, input [15:0] v);
        i_set = {op, d, 7'b0, v};
    endfunction
    function automatic [31:0] i_shape(input [3:0] d, input [10:0] rows, input [10:0] len);
        i_shape = {OP_SET_SHAPE, d, 1'b0, rows, len};
    endfunction
    function automatic [31:0] i_vload(input [3:0] d, input [1:0] pool);
        i_vload = {OP_VLOAD, d, pool, 21'b0};
    endfunction
    function automatic [31:0] i_vload_pair(input [3:0] da, input [3:0] db);
        i_vload_pair = {OP_VLOAD_PAIR, da, db, 19'b0};
    endfunction
    function automatic [31:0] i_vstore(input [3:0] d);
        i_vstore = {OP_VSTORE, d, 23'b0};
    endfunction
    function automatic [31:0] i_wait(input [3:0] d, input mode);
        i_wait = {OP_WAIT, d, mode, 22'b0};
    endfunction

    function automatic string disasm(input [31:0] ir);
        case (ir[31:27])
            OP_SET_DDR_HI:  return $sformatf("SET_DDR_HI   d%0d, 0x%04h", ir[26:23], ir[15:0]);
            OP_SET_DDR_LO:  return $sformatf("SET_DDR_LO   d%0d, 0x%04h", ir[26:23], ir[15:0]);
            OP_SET_SHAPE:   return $sformatf("SET_SHAPE    d%0d, rows=%0d, length=%0d", ir[26:23], ir[21:11], ir[10:0]);
            OP_VLOAD:       return $sformatf("VLOAD        d%0d, pool=%0d", ir[26:23], ir[22:21]);
            OP_VLOAD_PAIR:  return $sformatf("VLOAD_PAIR   d%0d, d%0d", ir[26:23], ir[22:19]);
            OP_VSTORE:      return $sformatf("VSTORE       d%0d", ir[26:23]);
            OP_WAIT:        return $sformatf("WAIT         d%0d, mode %0d", ir[26:23], ir[22]);
            default:        return $sformatf("??? (opcode %b)", ir[31:27]);
        endcase
    endfunction

    // ---- program under construction ----
    logic [31:0] prog [0:31];
    int          plen;

    task automatic emit(input [31:0] w);
        begin prog[plen] = w; plen = plen + 1; end
    endtask

    // 3 instructions: a complete descriptor (the pool comes from the instruction that uses it)
    task automatic emit_desc(input [3:0] d, input [31:0] ddr, input int len);
        begin
            emit(i_set(OP_SET_DDR_HI, d, ddr[31:16]));
            emit(i_set(OP_SET_DDR_LO, d, ddr[15:0]));
            emit(i_shape(d, 11'd1, len[10:0]));
        end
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
    logic [63:0] exp_r [0:1023];

    // =========================================================================
    // monitors: DUT output stream rules + event log of the internal modules
    // =========================================================================
    logic        out_prev_stall = 0;
    logic [63:0] out_prev_data;
    logic        out_prev_last;
    logic [7:0]  out_prev_keep;
    int          stall_in_a = 0, stall_in_b = 0, stall_out = 0;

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

    // event log: follow the program through decoder, AGU, DMA cfg masters, buffers, DPU
    always @(posedge clk) if (rstn) begin
        if (dut.u_decoder.state == 3'd2)                      // S_EXEC: one cycle per instruction
            $display("[%0t] DECODER   pc=%0d  %08h  %0s", $time, dut.u_decoder.pc, dut.u_decoder.ir,
                     disasm(dut.u_decoder.ir));
        if (dut.u_agu.go_a)
            $display("[%0t] AGU       issue load  -> input A   desc %0d  ddr=0x%08h  words=%0d", $time,
                     dut.u_agu.issue_desc_a, dut.u_agu.desc_ddr_base[dut.u_agu.issue_desc_a], dut.u_agu.words_a_full);
        if (dut.u_agu.go_b)
            $display("[%0t] AGU       issue load  -> input B   desc %0d  ddr=0x%08h  words=%0d", $time,
                     dut.u_agu.src_b, dut.u_agu.desc_ddr_base[dut.u_agu.src_b], dut.u_agu.words_b_src);
        if (dut.u_agu.st_go)
            $display("[%0t] AGU       issue store -> output    desc %0d  ddr=0x%08h  words=%0d", $time,
                     dut.u_agu.issue_desc_a, dut.u_agu.desc_ddr_base[dut.u_agu.issue_desc_a], dut.u_agu.words_a_full);
        if (dut.issue_fail)
            $display("[%0t] AGU       REJECTS request, code %0d", $time, dut.issue_fail_code);
        if (dut.cha_start)   $display("[%0t] CFG MASTER read A  start (programs DMA A)", $time);
        if (dut.chb_start)  $display("[%0t] CFG MASTER read B  start (programs DMA B)", $time);
        if (dut.st_start)   $display("[%0t] CFG MASTER write   start (programs write DMA)", $time);
        if (dut.in_xfer_done)   $display("[%0t] MEMORY    input buffer A filled", $time);
        if (dut.in_b_xfer_done) $display("[%0t] MEMORY    input buffer B filled", $time);
        if (dut.rd_done)        $display("[%0t] CFG MASTER read A  done (DMA A idle)", $time);
        if (dut.rdb_done)       $display("[%0t] CFG MASTER read B  done (DMA B idle)", $time);
        if (dut.compute_start)  $display("[%0t] DPU       start  (%0s, %0d words)", $time,
                                         "A + B", dut.cha_words);
        if (dut.compute_done)   $display("[%0t] DPU       done   (result in output buffer)", $time);
        if (dut.out_xfer_start) $display("[%0t] MEMORY    output buffer starts draining to write DMA", $time);
        if (dut.out_xfer_done)  $display("[%0t] MEMORY    last output word accepted by write DMA", $time);
        if (dut.wr_done)        $display("[%0t] CFG MASTER write   done (write DMA idle)", $time);
    end

    // =========================================================================
    // one A + B program run
    // =========================================================================
    task automatic test_ab(input string name, input int n, input bit use_pair,
                           input int src_gap, input int sink_lo, input int lite,
                           input [3:0] da = 4'd0, input [3:0] db = 4'd1, input [3:0] dr = 4'd2);
        logic [31:0] st, v;
        bit          to;
        realtime     t0;
        int          bad;
        begin
            test_id = test_id + 1;
            $display("\n==== test %0d: %0s ====", test_id, name);
            $display("     words=%0d  %0s  src_gap=%0d%%  sink_lo=%0d%%  axi-lite stall=%0d%%  desc A=d%0d B=d%0d R=d%0d",
                     n, use_pair ? "VLOAD_PAIR" : "VLOAD x2 + WAIT", src_gap, sink_lo, lite, da, db, dr);
            p_src_gap = src_gap; p_sink_lo = sink_lo; p_lite = lite;
            stall_in_a = 0; stall_in_b = 0; stall_out = 0;

            // vectors in DRAM; the result region is pre-filled so a missing write is visible
            for (int i = 0; i < n; i++) begin
                dram[A_BASE/8 + i] = {$urandom, $urandom};
                dram[B_BASE/8 + i] = {$urandom, $urandom};
                dram[R_BASE/8 + i] = 64'hDEAD_BEEF_DEAD_BEEF;
                exp_r[i]           = dram[A_BASE/8 + i] + dram[B_BASE/8 + i];
            end
            dram[R_BASE/8 + n] = 64'hDEAD_BEEF_DEAD_BEEF;      // guard word: must stay untouched

            plen = 0;
            emit_desc(da, A_BASE, n);
            emit_desc(db, B_BASE, n);
            emit_desc(dr, R_BASE, n);
            if (use_pair) begin
                emit(i_vload_pair(da, db));
            end else begin
                emit(i_vload(da, POOL_A));
                emit(i_vload(db, POOL_B));
                emit(i_wait(da, 1'b0));         // wait until A is ready
                emit(i_wait(db, 1'b0));         // wait until B is ready
            end
            emit(i_vstore(dr));
            emit(i_wait(dr, 1'b1));             // wait until the store finished
            print_program(name);

            load_program(plen);
            axil_read(CSR_INST_COUNT, v);
            if (v !== plen) fail($sformatf("INST_COUNT readback %0d, expected %0d", v, plen));
            axil_read(INSTR_BASE + 4 * 5, v);   // readback check of one instruction
            if (v !== prog[5]) fail($sformatf("instruction readback %08h, expected %08h", v, prog[5]));

            $display("[%0t] PS        START", $time);
            t0 = $realtime;
            axil_write(CSR_PROC_CTRL, 32'h1);
            wait_proc(200 + n * 40, st, to);
            if (to) begin
                fail($sformatf("TIMEOUT waiting for DONE, status=%08h", st));
                recover_reset();
            end else if (st[3]) begin
                axil_read(CSR_ERR_CODE, v);
                fail($sformatf("program raised ERROR, code %0d", v));
            end else begin
                $display("[%0t] PS        DONE after %0d cycles (status=%08h)", $time,
                         ($realtime - t0) / CLK_PERIOD, st);
            end

            // result check
            bad = 0;
            for (int i = 0; i < n; i++)
                if (dram[R_BASE/8 + i] !== exp_r[i]) begin
                    bad = bad + 1;
                    if (bad <= 8)
                        fail($sformatf("R[%0d] = %016h, expected %016h", i, dram[R_BASE/8 + i], exp_r[i]));
                end
            if (bad > 8) fail($sformatf("... %0d result mismatches in total", bad));
            if (dram[R_BASE/8 + n] !== 64'hDEAD_BEEF_DEAD_BEEF) fail("write DMA wrote past the end of the result");
            if (bad == 0) $display("     result OK: %0d words, R = A + B", n);

            // descriptors must now record the pool and the BRAM slot chosen at issue
            if (dut.u_agu.desc_pool[da] !== POOL_A || dut.u_agu.desc_local_base[da] !== {da[1:0], 8'd0})
                fail($sformatf("d%0d: pool=%0d local_base=%0d, expected pool A base %0d", da,
                               dut.u_agu.desc_pool[da], dut.u_agu.desc_local_base[da], {da[1:0], 8'd0}));
            if (dut.u_agu.desc_pool[db] !== POOL_B || dut.u_agu.desc_local_base[db] !== {db[1:0], 8'd0})
                fail($sformatf("d%0d: pool=%0d local_base=%0d, expected pool B base %0d", db,
                               dut.u_agu.desc_pool[db], dut.u_agu.desc_local_base[db], {db[1:0], 8'd0}));
            if (dut.u_agu.desc_pool[dr] !== POOL_R)
                fail($sformatf("d%0d: pool=%0d, expected the result pool", dr, dut.u_agu.desc_pool[dr]));
            $display("     stall cycles: DMA A back-pressured %0d, DMA B back-pressured %0d, write DMA not ready %0d",
                     stall_in_a, stall_in_b, stall_out);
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

        //              name                                   words pair  gap lo lite
        test_ab("ideal DMAs, VLOAD_PAIR",                        16, 1,    0,  0,  0);
        test_ab("ideal DMAs, separate VLOADs + WAIT",            16, 0,    0,  0,  0);
        test_ab("single word",                                    1, 1,    0,  0,  0);
        test_ab("read DMAs with random valid bubbles",           40, 1,   50,  0,  0);
        test_ab("write DMA random ready down",                   40, 1,    0, 60,  0);
        test_ab("AXI-Lite config channels stall randomly",       24, 1,    0,  0, 60);
        test_ab("everything random",                            128, 0,   40, 50, 40);
        test_ab("max length (256 words = one slot)",            256, 1,   20, 30, 20);
        //                                                      words pair gap lo lite  dA   dB   dR
        test_ab("other ids: A=d5 (slot 1) B=d3 (slot 3) R=d9",    40, 1,    0,  0,  0, 4'd5, 4'd3, 4'd9);
        test_ab("other ids, separate VLOADs, slot 2 / slot 2",   100, 0,   30, 30,  0, 4'd2, 4'd6, 4'd15);
        test_ab("ids in the top slot: A=d3 B=d7 R=d11",          256, 1,   10, 10, 10, 4'd3, 4'd7, 4'd11);
        for (int t = 0; t < 8; t++) begin
            int ra, rb, rr;
            ra = $urandom_range(0, 15);
            do rb = $urandom_range(0, 15); while (rb == ra);
            do rr = $urandom_range(0, 15); while (rr == ra || rr == rb);
            test_ab($sformatf("random #%0d (A=d%0d B=d%0d R=d%0d)", t, ra, rb, rr), $urandom_range(1, 200),
                    $urandom_range(0, 1), $urandom_range(0, 70), $urandom_range(0, 80), $urandom_range(0, 60),
                    ra[3:0], rb[3:0], rr[3:0]);
        end

        // ---- bad programs ----
        // the random tests configured arbitrary descriptors: start from an empty table
        recover_reset();
        plen = 0; emit(32'h0000_0000);                                         // opcode 0 = compute, not implemented
        test_err("illegal opcode", 1, -1);

        plen = 0; emit({OP_REMOVED_LBASE, 27'd0});                             // SET_LBASE was removed
        test_err("removed SET_LBASE opcode", 1, -1);

        plen = 0; emit(i_vload(4'd7, POOL_A));                                 // descriptor never configured
        test_err("VLOAD of an unconfigured descriptor", 2, -1);

        plen = 0; emit_desc(4'd0, A_BASE, 8); emit(i_vload(4'd0, POOL_R));     // result pool is not a load target
        test_err("VLOAD into the result pool", 2, -1);

        plen = 0; emit_desc(4'd0, A_BASE, 0); emit(i_vload(4'd0, POOL_A));     // zero length
        test_err("VLOAD with zero length", 4, -1);

        plen = 0; emit_desc(4'd0, A_BASE, 257); emit(i_vload(4'd0, POOL_A));   // one word more than a slot
        test_err("VLOAD longer than a slot (257 words)", 4, -1);

        plen = 0; emit_desc(4'd0, A_BASE, 2000); emit(i_vload(4'd0, POOL_A));  // far longer than the buffer
        test_err("VLOAD of 2000 words", 4, -1);

        plen = 0; emit(i_vload(4'd0, POOL_A));
        test_err("INST_COUNT larger than instruction memory", 5, 33);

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
