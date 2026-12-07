`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Counts the clock cycles of the load, compute and store phases of each operation.
//
// The DMA engines are IDEAL models: AXI-Lite always ready, one 64-bit beat in every
// cycle, no DDR delay. So the numbers are the cost of the processor itself.
// The data is all zeros; only the timing is of interest here.
//
// Every case is run twice:
//   serial   : WAIT between the phases, so each phase can be counted on its own
//   normal   : the program the library builds (phases may overlap), for the total
//
// Output lines starting with "CSV," are the results.
//////////////////////////////////////////////////////////////////////////////////

// one DMA channel: MM2S (sends beats) or S2MM (takes beats)
module ideal_dma #(
    parameter        SINK    = 0,
    parameter [31:0] SR_OFF  = 32'h04,
    parameter [31:0] LEN_OFF = 32'h28
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic [31:0] awaddr, input logic awvalid, output logic awready,
    input  logic [31:0] wdata,  input logic wvalid,  output logic wready,
    output logic [1:0]  bresp,  output logic bvalid, input logic bready,
    input  logic [31:0] araddr, input logic arvalid, output logic arready,
    output logic [31:0] rdata,  output logic [1:0] rresp, output logic rvalid, input logic rready,
    // stream: tvalid/tlast are driven when SINK = 0, tready when SINK = 1
    output logic        src_tvalid, output logic src_tlast, input logic src_tready,
    input  logic        snk_tvalid, output logic snk_tready
);
    logic [31:0] aw_q, w_q;
    logic        aw_got, w_got, running;
    int          left;

    assign awready = 1'b1;
    assign wready  = 1'b1;
    assign arready = 1'b1;
    assign bresp   = 2'b00;
    assign rresp   = 2'b00;

    assign src_tvalid = !SINK && running;
    assign src_tlast  = !SINK && running && (left == 1);
    assign snk_tready = SINK && running;

    wire beat = SINK ? (snk_tvalid && snk_tready) : (src_tvalid && src_tready);

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            aw_got <= 0; w_got <= 0; bvalid <= 0; rvalid <= 0; running <= 0; left <= 0;
            rdata <= 0; aw_q <= 0; w_q <= 0;
        end else begin
            if (awvalid) begin aw_q <= awaddr; aw_got <= 1; end
            if (wvalid)  begin w_q  <= wdata;  w_got  <= 1; end
            if (aw_got && w_got && !bvalid) begin
                aw_got <= 0; w_got <= 0; bvalid <= 1;
                if (aw_q == LEN_OFF) begin
                    left    <= w_q >> 3;
                    running <= 1;
                end
            end
            if (bvalid && bready) bvalid <= 0;

            if (arvalid && !rvalid) begin
                rvalid <= 1;
                rdata  <= (araddr == SR_OFF && !running) ? 32'h0000_1002 : 32'h0;
            end
            if (rvalid && rready) rvalid <= 0;

            if (beat) begin
                left <= left - 1;
                if (left == 1) running <= 0;
            end
        end
    end
endmodule

module cycle_count_tb;

    localparam [4:0] OP_VADD = 5'b00000, OP_MADD = 5'b00010, OP_MMUL = 5'b00100, OP_VMUL = 5'b00101,
                     OP_VDOT = 5'b00110, OP_MTRANS = 5'b00111,
                     OP_SET_DDR_HI = 5'b10000, OP_SET_DDR_LO = 5'b10001, OP_SET_LBASE = 5'b10010,
                     OP_SET_STRIDE = 5'b10011, OP_SET_SHAPE = 5'b10100,
                     OP_VLOAD = 5'b11000, OP_VLOAD_PAIR = 5'b11001, OP_VSTORE = 5'b11010, OP_WAIT = 5'b11101;

    logic clk = 0, rstn = 0;
    always #10 clk = ~clk;                       // 50 MHz

    // ---- host AXI-Lite ----
    logic [15:0] s_awaddr = 0; logic s_awvalid = 0; wire s_awready;
    logic [31:0] s_wdata  = 0; logic s_wvalid  = 0; wire s_wready;
    wire  [1:0]  s_bresp;      wire  s_bvalid;
    logic [15:0] s_araddr = 0; logic s_arvalid = 0; wire s_arready;
    wire  [31:0] s_rdata;      wire [1:0] s_rresp;  wire s_rvalid;

    // ---- the three DMA ports: 0 = read A, 1 = read B, 2 = write ----
    wire [31:0] m_awaddr [3], m_wdata [3], m_araddr [3], m_rdata [3];
    wire [3:0]  m_wstrb [3];
    wire [1:0]  m_bresp [3], m_rresp [3];
    wire        m_awvalid [3], m_awready [3], m_wvalid [3], m_wready [3], m_bvalid [3], m_bready [3];
    wire        m_arvalid [3], m_arready [3], m_rvalid [3], m_rready [3];
    wire        src_tvalid [3], src_tlast [3], src_tready [3], snk_tready [3];
    wire [63:0] wr_tdata; wire [7:0] wr_tkeep; wire wr_tvalid, wr_tlast;

    SIMD_wrapper #(.INSTRUCTION_COUNT(512), .LANE_W(16), .CORE_WIDTH(256), .DMA_WIDTH(64)) dut (
        .s_axi_aclk(clk), .s_axi_aresetn(rstn),
        .s_axi_awaddr(s_awaddr), .s_axi_awprot(3'b0), .s_axi_awvalid(s_awvalid), .s_axi_awready(s_awready),
        .s_axi_wdata(s_wdata), .s_axi_wstrb(4'hF), .s_axi_wvalid(s_wvalid), .s_axi_wready(s_wready),
        .s_axi_bresp(s_bresp), .s_axi_bvalid(s_bvalid), .s_axi_bready(1'b1),
        .s_axi_araddr(s_araddr), .s_axi_arprot(3'b0), .s_axi_arvalid(s_arvalid), .s_axi_arready(s_arready),
        .s_axi_rdata(s_rdata), .s_axi_rresp(s_rresp), .s_axi_rvalid(s_rvalid), .s_axi_rready(1'b1),

        .m_axi_rd_awaddr(m_awaddr[0]), .m_axi_rd_awvalid(m_awvalid[0]), .m_axi_rd_awready(m_awready[0]),
        .m_axi_rd_wdata(m_wdata[0]), .m_axi_rd_wstrb(m_wstrb[0]), .m_axi_rd_wvalid(m_wvalid[0]), .m_axi_rd_wready(m_wready[0]),
        .m_axi_rd_bresp(m_bresp[0]), .m_axi_rd_bvalid(m_bvalid[0]), .m_axi_rd_bready(m_bready[0]),
        .m_axi_rd_araddr(m_araddr[0]), .m_axi_rd_arvalid(m_arvalid[0]), .m_axi_rd_arready(m_arready[0]),
        .m_axi_rd_rdata(m_rdata[0]), .m_axi_rd_rresp(m_rresp[0]), .m_axi_rd_rvalid(m_rvalid[0]), .m_axi_rd_rready(m_rready[0]),
        .s_axis_rd_tdata(64'h0), .s_axis_rd_tkeep(8'hFF), .s_axis_rd_tvalid(src_tvalid[0]),
        .s_axis_rd_tready(src_tready[0]), .s_axis_rd_tlast(src_tlast[0]),

        .m_axi_rdb_awaddr(m_awaddr[1]), .m_axi_rdb_awvalid(m_awvalid[1]), .m_axi_rdb_awready(m_awready[1]),
        .m_axi_rdb_wdata(m_wdata[1]), .m_axi_rdb_wstrb(m_wstrb[1]), .m_axi_rdb_wvalid(m_wvalid[1]), .m_axi_rdb_wready(m_wready[1]),
        .m_axi_rdb_bresp(m_bresp[1]), .m_axi_rdb_bvalid(m_bvalid[1]), .m_axi_rdb_bready(m_bready[1]),
        .m_axi_rdb_araddr(m_araddr[1]), .m_axi_rdb_arvalid(m_arvalid[1]), .m_axi_rdb_arready(m_arready[1]),
        .m_axi_rdb_rdata(m_rdata[1]), .m_axi_rdb_rresp(m_rresp[1]), .m_axi_rdb_rvalid(m_rvalid[1]), .m_axi_rdb_rready(m_rready[1]),
        .s_axis_rdb_tdata(64'h0), .s_axis_rdb_tkeep(8'hFF), .s_axis_rdb_tvalid(src_tvalid[1]),
        .s_axis_rdb_tready(src_tready[1]), .s_axis_rdb_tlast(src_tlast[1]),

        .m_axi_wr_awaddr(m_awaddr[2]), .m_axi_wr_awvalid(m_awvalid[2]), .m_axi_wr_awready(m_awready[2]),
        .m_axi_wr_wdata(m_wdata[2]), .m_axi_wr_wstrb(m_wstrb[2]), .m_axi_wr_wvalid(m_wvalid[2]), .m_axi_wr_wready(m_wready[2]),
        .m_axi_wr_bresp(m_bresp[2]), .m_axi_wr_bvalid(m_bvalid[2]), .m_axi_wr_bready(m_bready[2]),
        .m_axi_wr_araddr(m_araddr[2]), .m_axi_wr_arvalid(m_arvalid[2]), .m_axi_wr_arready(m_arready[2]),
        .m_axi_wr_rdata(m_rdata[2]), .m_axi_wr_rresp(m_rresp[2]), .m_axi_wr_rvalid(m_rvalid[2]), .m_axi_wr_rready(m_rready[2]),
        .m_axis_wr_tdata(wr_tdata), .m_axis_wr_tkeep(wr_tkeep), .m_axis_wr_tvalid(wr_tvalid),
        .m_axis_wr_tready(snk_tready[2]), .m_axis_wr_tlast(wr_tlast)
    );

    for (genvar i = 0; i < 3; i++) begin : g_dma
        ideal_dma #(.SINK(i == 2), .SR_OFF(i == 2 ? 32'h34 : 32'h04), .LEN_OFF(i == 2 ? 32'h58 : 32'h28)) u (
            .clk(clk), .rst_n(rstn),
            .awaddr(m_awaddr[i]), .awvalid(m_awvalid[i]), .awready(m_awready[i]),
            .wdata(m_wdata[i]), .wvalid(m_wvalid[i]), .wready(m_wready[i]),
            .bresp(m_bresp[i]), .bvalid(m_bvalid[i]), .bready(m_bready[i]),
            .araddr(m_araddr[i]), .arvalid(m_arvalid[i]), .arready(m_arready[i]),
            .rdata(m_rdata[i]), .rresp(m_rresp[i]), .rvalid(m_rvalid[i]), .rready(m_rready[i]),
            .src_tvalid(src_tvalid[i]), .src_tlast(src_tlast[i]), .src_tready(src_tready[i]),
            .snk_tvalid(wr_tvalid), .snk_tready(snk_tready[i])
        );
    end

    // =========================================================================
    // time stamps (in clock cycles)
    // =========================================================================
    int cyc = 0;
    int t_start, t_done, t_load_go, t_load_end, t_load_first, t_comp_go, t_comp_end;
    int t_st_go, t_st_first, t_st_last, t_st_end, beats_a, beats_b, beats_w;
    logic done_q = 0;

    task automatic clear_stamps();
        t_start = -1; t_done = -1; t_load_go = -1; t_load_end = -1; t_load_first = -1;
        t_comp_go = -1; t_comp_end = -1; t_st_go = -1; t_st_first = -1; t_st_last = -1; t_st_end = -1;
        beats_a = 0; beats_b = 0; beats_w = 0;
    endtask

    always @(posedge clk) begin
        cyc <= cyc + 1;
        done_q <= dut.u_decoder.done;
        if (rstn) begin
            if (dut.u_decoder.start)                          t_start = cyc;
            if (dut.u_decoder.done && !done_q)                t_done = cyc;
            if ((dut.u_agu.go_a || dut.u_agu.go_b) && t_load_go < 0) t_load_go = cyc;
            if (dut.in_a_xfer_done || dut.in_b_xfer_done)     t_load_end = cyc;
            if (src_tvalid[0] && src_tready[0]) begin beats_a++; if (t_load_first < 0) t_load_first = cyc; end
            if (src_tvalid[1] && src_tready[1]) begin beats_b++; if (t_load_first < 0) t_load_first = cyc; end
            if (dut.compute_start)                            t_comp_go = cyc;
            if (dut.compute_done)                             t_comp_end = cyc;
            if (dut.u_agu.st_go)                              t_st_go = cyc;
            if (wr_tvalid && snk_tready[2]) begin
                beats_w++;
                if (t_st_first < 0) t_st_first = cyc;
                t_st_last = cyc;
            end
            if (dut.wr_done)                                  t_st_end = cyc;
        end
    end

    // =========================================================================
    // host side
    // =========================================================================
    task automatic axil_write(input [15:0] a, input [31:0] d);
        s_awaddr <= a; s_wdata <= d; s_awvalid <= 1; s_wvalid <= 1;
        do @(posedge clk); while (!(s_awready && s_wready));
        s_awvalid <= 0; s_wvalid <= 0;
        do @(posedge clk); while (!s_bvalid);
    endtask

    logic [31:0] prog [0:63];
    int          plen;
    task automatic emit(input [31:0] w); prog[plen] = w; plen++; endtask

    task automatic emit_set(input [4:0] op, input [4:0] d, input [15:0] v);
        emit({op, d, 6'b0, v});
    endtask
    // source operand: address, buffer place 0, contiguous, shape
    task automatic emit_src(input [4:0] d, input [31:0] ddr, input int rows, input int cols);
        emit_set(OP_SET_DDR_HI, d, ddr[31:16]);
        emit_set(OP_SET_DDR_LO, d, ddr[15:0]);
        emit_set(OP_SET_LBASE, d, 16'd0);
        emit_set(OP_SET_STRIDE, d, 16'd0);
        emit({OP_SET_SHAPE, d, rows[10:0], cols[10:0]});
    endtask
    task automatic emit_dst(input [4:0] d, input [31:0] ddr);
        emit_set(OP_SET_DDR_HI, d, ddr[31:16]);
        emit_set(OP_SET_DDR_LO, d, ddr[15:0]);
        emit_set(OP_SET_LBASE, d, 16'd0);
        emit_set(OP_SET_STRIDE, d, 16'd0);
    endtask
    task automatic emit_wait(input [4:0] d, input mode); emit({OP_WAIT, d, mode, 21'b0}); endtask

    int errors = 0;

    task automatic run_program();
        int n;
        for (int i = 0; i < plen; i++) axil_write(16'h0800 + 4 * i, prog[i]);
        axil_write(16'h0088, plen);
        clear_stamps();
        axil_write(16'h0080, 32'h1);
        n = 0;
        while (t_done < 0 && !dut.u_decoder.error && n < 200000) begin @(posedge clk); n++; end
        if (t_done < 0) begin
            errors++;
            $display("FAIL: no DONE (error=%0d code=%0d)", dut.u_decoder.error, dut.u_decoder.err_code);
            rstn = 0; repeat (5) @(posedge clk); rstn = 1;
        end
        repeat (10) @(posedge clk);
    endtask

    // one operation. (ar x ac) and (br x bc) are the operand shapes, br = 0 for a single operand
    task automatic measure(input string name, input [4:0] op, input bit scalar,
                           input int ar, input int ac, input int br, input int bc);
        int load, setup_l, comp, store, setup_s, bl, bs, total_serial, total;
        for (int serial = 1; serial >= 0; serial--) begin
            plen = 0;
            emit_src(0, 32'h1000_0000, ar, ac);
            if (br > 0) emit_src(1, 32'h1010_0000, br, bc);
            emit_dst(2, 32'h1020_0000);
            if (br > 0) emit({OP_VLOAD_PAIR, 5'd0, 5'd1, 17'b0});
            else        emit({OP_VLOAD, 5'd0, 2'b00, 20'b0});
            if (serial) begin
                emit_wait(0, 1'b0);
                if (br > 0) emit_wait(1, 1'b0);
            end
            emit({op, 5'd2, 5'd0, 5'd1, 12'b0} | (scalar ? 32'h0000_0800 : 32'h0));
            if (serial) emit_wait(2, 1'b0);
            emit({OP_VSTORE, 5'd2, 22'b0});
            emit_wait(2, 1'b1);
            run_program();
            if (serial) begin
                load    = t_load_end - t_load_go;
                setup_l = t_load_first - t_load_go;
                comp    = t_comp_end - t_comp_go;
                store   = t_st_end - t_st_go;
                setup_s = t_st_first - t_st_go;
                bl      = (beats_a > beats_b) ? beats_a : beats_b;
                bs      = beats_w;
                total_serial = t_done - t_start;
            end else begin
                total = t_done - t_start;
            end
        end
        $display("CSV,%0s,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d",
                 name, bl, setup_l, load, comp, bs, setup_s, store, total_serial, total);
    endtask

    initial begin
        repeat (10) @(posedge clk);
        rstn = 1;
        repeat (10) @(posedge clk);
        $display("CSV,case,load_beats,load_setup,load_cycles,compute_cycles,store_beats,store_setup,store_cycles,total_serial,total");

        measure("VADD 64",        OP_VADD,   0, 1, 64,    1, 64);
        measure("VADD 1024",      OP_VADD,   0, 1, 1024,  1, 1024);
        measure("VADD 4096",      OP_VADD,   0, 4, 1024,  4, 1024);
        measure("VMUL 4096",      OP_VMUL,   0, 4, 1024,  4, 1024);
        measure("VMUL.S 4096",    OP_VMUL,   1, 1, 1,     4, 1024);
        measure("VDOT 1024",      OP_VDOT,   0, 1, 1024,  1, 1024);
        measure("VDOT 4096",      OP_VDOT,   0, 4, 1024,  4, 1024);
        measure("MADD 64x64",     OP_MADD,   0, 64, 64,   64, 64);
        measure("MMUL 16x16",     OP_MMUL,   0, 16, 16,   16, 16);
        measure("MMUL 32x32",     OP_MMUL,   0, 32, 32,   32, 32);
        measure("MMUL 64x64",     OP_MMUL,   0, 64, 64,   64, 64);
        measure("MTRANS 64x64",   OP_MTRANS, 0, 64, 64,   0, 0);
        measure("MTRANS 128x128", OP_MTRANS, 0, 128, 128, 0, 0);

        // extra sizes to check the general equations: very short, not a multiple of 16, large, non-square
        measure("VADD 16",        OP_VADD,   0, 1, 16,    1, 16);
        measure("VADD 100",       OP_VADD,   0, 1, 100,   1, 100);
        measure("VADD 16384",     OP_VADD,   0, 16, 1024, 16, 1024);
        measure("VDOT 16",        OP_VDOT,   0, 1, 16,    1, 16);
        measure("VDOT 100",       OP_VDOT,   0, 1, 100,   1, 100);
        measure("MADD 20x50",     OP_MADD,   0, 20, 50,   20, 50);
        measure("MMUL 4x4",       OP_MMUL,   0, 4, 4,     4, 4);
        measure("MMUL 8x24x40",   OP_MMUL,   0, 8, 24,    24, 40);
        measure("MMUL 40x24x8",   OP_MMUL,   0, 40, 24,   24, 8);
        measure("MTRANS 4x4",     OP_MTRANS, 0, 4, 4,     0, 0);
        measure("MTRANS 20x50",   OP_MTRANS, 0, 20, 50,   0, 0);
        measure("MTRANS 200x8",   OP_MTRANS, 0, 200, 8,   0, 0);

        $display("%0s", errors == 0 ? "ALL CASES FINISHED" : "SOME CASES FAILED");
        $finish;
    end
endmodule
