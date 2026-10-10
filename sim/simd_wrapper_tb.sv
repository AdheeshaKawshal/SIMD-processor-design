`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Testbench: SIMD_wrapper - AXI4-Stream focused
//
//  * AXI-Lite master  : writes RD_SRC/RD_LENGTH/WR_DST/WR_LENGTH and RD_CONTROL.START.
//  * s_axis_rd source : stands in for the MM2S DMA data side. Random tvalid gaps.
//  * m_axis_wr sink   : stands in for the S2MM DMA data side. Random tready drops,
//                       not-ready until "programmed", optional long hold-off.
//  * DMA AXI-Lite config ports are stubbed (always ready, no response) - the stream
//    path does not depend on them.
//  * Checks           : output stream == input stream, beat counts, tlast position,
//                       tkeep, AXIS stability while stalled, tready only while expecting data.
//
// Compile with sim/bram_models.sv (behavioral blk_mem_gen_0/1) and rtl/*.sv
//////////////////////////////////////////////////////////////////////////////////
module simd_wrapper_tb;

    localparam CLK_PERIOD = 10;

    localparam [6:0] A_RD_CTRL = 7'h00, A_RD_SRC = 7'h04, A_RD_LEN = 7'h08,
                     A_WR_DST  = 7'h14, A_WR_LEN = 7'h18;

    reg clk = 0, rstn = 0;
    always #(CLK_PERIOD/2) clk = ~clk;

    // ---- knobs (percent per cycle) ----
    integer p_src_gap   = 0;   // source: chance of a tvalid bubble before each beat
    integer p_sink_lo   = 0;   // sink: chance tready is low in a cycle
    integer sink_hold   = 0;   // sink: tready held low this many cycles from START (DMA not ready yet)
    integer src_delay   = 0;   // source: cycles from START to first beat

    // ---- DUT ----
    reg  [6:0]  s_awaddr = 0; reg s_awvalid = 0; wire s_awready;
    reg  [31:0] s_wdata = 0;  reg s_wvalid = 0;  wire s_wready;
    wire [1:0]  s_bresp;      wire s_bvalid;     wire s_bready = 1'b1;
    reg  [6:0]  s_araddr = 0; reg s_arvalid = 0; wire s_arready;
    wire [31:0] s_rdata;      wire s_rvalid;

    reg  [63:0] s_axis_tdata = 0;
    reg  [7:0]  s_axis_tkeep = 0;
    reg         s_axis_tvalid = 0, s_axis_tlast = 0;
    wire        s_axis_tready;

    wire [63:0] m_axis_tdata;
    wire [7:0]  m_axis_tkeep;
    wire        m_axis_tvalid, m_axis_tlast;
    reg         m_axis_tready = 0;

    SIMD_wrapper dut (
        .s_axi_aclk(clk), .s_axi_aresetn(rstn),
        .s_axi_awaddr(s_awaddr), .s_axi_awprot(3'b0), .s_axi_awvalid(s_awvalid), .s_axi_awready(s_awready),
        .s_axi_wdata(s_wdata), .s_axi_wstrb(4'hF), .s_axi_wvalid(s_wvalid), .s_axi_wready(s_wready),
        .s_axi_bresp(s_bresp), .s_axi_bvalid(s_bvalid), .s_axi_bready(s_bready),
        .s_axi_araddr(s_araddr), .s_axi_arprot(3'b0), .s_axi_arvalid(s_arvalid), .s_axi_arready(s_arready),
        .s_axi_rdata(s_rdata), .s_axi_rresp(), .s_axi_rvalid(s_rvalid), .s_axi_rready(1'b1),

        // DMA config ports: stubbed
        .m_axi_rd_awaddr(), .m_axi_rd_awvalid(), .m_axi_rd_awready(1'b1),
        .m_axi_rd_wdata(), .m_axi_rd_wstrb(), .m_axi_rd_wvalid(), .m_axi_rd_wready(1'b1),
        .m_axi_rd_bresp(2'b00), .m_axi_rd_bvalid(1'b0), .m_axi_rd_bready(),
        .m_axi_rd_araddr(), .m_axi_rd_arvalid(), .m_axi_rd_arready(1'b1),
        .m_axi_rd_rdata(32'h0), .m_axi_rd_rresp(2'b00), .m_axi_rd_rvalid(1'b0), .m_axi_rd_rready(),

        .s_axis_rd_tdata(s_axis_tdata), .s_axis_rd_tkeep(s_axis_tkeep), .s_axis_rd_tvalid(s_axis_tvalid),
        .s_axis_rd_tready(s_axis_tready), .s_axis_rd_tlast(s_axis_tlast),

        .m_axi_wr_awaddr(), .m_axi_wr_awvalid(), .m_axi_wr_awready(1'b1),
        .m_axi_wr_wdata(), .m_axi_wr_wstrb(), .m_axi_wr_wvalid(), .m_axi_wr_wready(1'b1),
        .m_axi_wr_bresp(2'b00), .m_axi_wr_bvalid(1'b0), .m_axi_wr_bready(),
        .m_axi_wr_araddr(), .m_axi_wr_arvalid(), .m_axi_wr_arready(1'b1),
        .m_axi_wr_rdata(32'h0), .m_axi_wr_rresp(2'b00), .m_axi_wr_rvalid(1'b0), .m_axi_wr_rready(),

        .m_axis_wr_tdata(m_axis_tdata), .m_axis_wr_tkeep(m_axis_tkeep), .m_axis_wr_tvalid(m_axis_tvalid),
        .m_axis_wr_tready(m_axis_tready), .m_axis_wr_tlast(m_axis_tlast)
    );

    // ---- helpers ----
    integer errors = 0;
    function automatic bit rnd(input integer pct);
        return ($urandom_range(0, 99) < pct);
    endfunction
    task automatic fail(input string msg);
        begin errors = errors + 1; $display("[%0t] ERROR: %s", $time, msg); end
    endtask

    // ---- AXI-Lite write (simple: AW+W together, wait for B) ----
    task automatic axil_write(input [6:0] a, input [31:0] d);
        begin
            s_awaddr <= a; s_wdata <= d; s_awvalid <= 1; s_wvalid <= 1;
            do @(posedge clk); while (!(s_awready && s_wready));
            s_awvalid <= 0; s_wvalid <= 0;
            do @(posedge clk); while (!s_bvalid);
        end
    endtask

    // ---- scoreboard storage ----
    reg [63:0] exp_data [0:1023];
    integer exp_words;
    integer in_cnt, out_cnt;
    reg     run_active = 0;       // between START and last output beat
    reg     src_go = 0;           // pulse: start streaming
    reg     out_done = 0;
    integer stall_in_cyc, stall_out_cyc;

    // ---- source (MM2S data side) ----
    integer k;
    always @(posedge clk) begin
        if (src_go) begin
            src_go = 0;
            repeat (src_delay) @(posedge clk);
            for (k = 0; k < exp_words; k = k + 1) begin
                while (rnd(p_src_gap)) begin
                    s_axis_tvalid <= 0;
                    s_axis_tdata  <= {$urandom, $urandom};   // garbage while invalid
                    s_axis_tlast  <= $urandom;
                    s_axis_tkeep  <= $urandom;
                    @(posedge clk);
                end
                s_axis_tdata  <= exp_data[k];
                s_axis_tkeep  <= 8'hFF;
                s_axis_tlast  <= (k == exp_words - 1);
                s_axis_tvalid <= 1;
                do @(posedge clk); while (!s_axis_tready);
                s_axis_tvalid <= 0;
            end
            s_axis_tvalid <= 0;
            s_axis_tlast  <= 0;
        end
    end

    // ---- sink (S2MM data side) ----
    integer hold_left;
    always @(posedge clk) begin
        if (!rstn || !run_active) begin
            m_axis_tready <= 0;
        end else if (hold_left > 0) begin
            hold_left     <= hold_left - 1;
            m_axis_tready <= 0;
        end else begin
            m_axis_tready <= !rnd(p_sink_lo);
        end
    end

    // ---- monitors ----
    reg        in_prev_stall = 0, out_prev_stall = 0;
    reg [63:0] in_prev_data, out_prev_data;
    reg        in_prev_last, out_prev_last;
    reg [7:0]  out_prev_keep;

    always @(posedge clk) if (rstn) begin
        // input side
        if (s_axis_tvalid && s_axis_tready) begin
            if (in_cnt >= exp_words) fail("design accepted more input beats than RD_LENGTH");
            in_cnt = in_cnt + 1;
        end
        if (s_axis_tready && !run_active) fail("s_axis_rd_tready high while no transfer is armed");
        if (s_axis_tvalid && !s_axis_tready) stall_in_cyc = stall_in_cyc + 1;

        // output side: AXIS rule - once tvalid is up it must hold everything until accepted
        if (out_prev_stall && !(m_axis_tvalid && m_axis_tdata === out_prev_data &&
                                m_axis_tlast === out_prev_last && m_axis_tkeep === out_prev_keep))
            fail("m_axis_wr: tvalid/tdata/tlast/tkeep changed while tready was low");
        out_prev_stall <= m_axis_tvalid && !m_axis_tready;
        out_prev_data  <= m_axis_tdata;
        out_prev_last  <= m_axis_tlast;
        out_prev_keep  <= m_axis_tkeep;
        if (m_axis_tvalid && !m_axis_tready) stall_out_cyc = stall_out_cyc + 1;

        if (m_axis_tvalid && m_axis_tready) begin
            if (out_cnt >= exp_words) fail("more output beats than WR_LENGTH");
            else begin
                if (m_axis_tdata !== exp_data[out_cnt])
                    fail($sformatf("beat %0d: got %016h expected %016h", out_cnt, m_axis_tdata, exp_data[out_cnt]));
                if (m_axis_tkeep !== 8'hFF) fail("tkeep not all ones");
                if (m_axis_tlast !== (out_cnt == exp_words - 1))
                    fail($sformatf("beat %0d of %0d: tlast=%b", out_cnt, exp_words, m_axis_tlast));
            end
            out_cnt = out_cnt + 1;
            if (m_axis_tlast) out_done = 1;
        end
    end

    // ---- one run ----
    integer run_id = 0;
    task automatic run(input string name, input integer words,
                       input integer src_gap, input integer src_dly,
                       input integer sink_lo, input integer sink_hold_n);
        integer i;
        realtime t0;
        begin
            run_id = run_id + 1;
            $display("[%0t] run %0d: %s  words=%0d src_gap=%0d%% src_delay=%0d sink_lo=%0d%% sink_hold=%0d",
                     $time, run_id, name, words, src_gap, src_dly, sink_lo, sink_hold_n);
            p_src_gap = src_gap; src_delay = src_dly; p_sink_lo = sink_lo; sink_hold = sink_hold_n;

            for (i = 0; i < words; i = i + 1) exp_data[i] = {$urandom, $urandom};
            exp_words = words; in_cnt = 0; out_cnt = 0; out_done = 0;
            stall_in_cyc = 0; stall_out_cyc = 0;

            axil_write(A_RD_SRC, 32'h0000_0000);
            axil_write(A_RD_LEN, words * 8);
            axil_write(A_WR_DST, 32'h0001_0000);
            axil_write(A_WR_LEN, words * 8);

            hold_left  = sink_hold_n;
            run_active = 1;
            axil_write(A_RD_CTRL, 32'h1);      // START -> input buffer arms, DMA data may flow
            src_go = 1;

            t0 = $realtime;
            while (!out_done && ($realtime - t0) < (20000 + words * 300) * CLK_PERIOD) @(posedge clk);
            if (!out_done) fail($sformatf("TIMEOUT: in=%0d/%0d out=%0d/%0d", in_cnt, words, out_cnt, words));

            repeat (30) @(posedge clk);         // anything extra on the streams would show up here
            run_active = 0;
            if (in_cnt  != words) fail($sformatf("input beats accepted = %0d, expected %0d", in_cnt, words));
            if (out_cnt != words) fail($sformatf("output beats = %0d, expected %0d", out_cnt, words));
            $display("        in stalled (tvalid&!tready) %0d cyc, out stalled (tvalid&!tready) %0d cyc",
                     stall_in_cyc, stall_out_cyc);
            repeat (10) @(posedge clk);
        end
    endtask

    // ---- main ----
    integer t;
    initial begin
        $dumpfile("simd_wrapper_tb.vcd");
        $dumpvars(0, simd_wrapper_tb);
        in_cnt = 0; out_cnt = 0; exp_words = 0; hold_left = 0;
        stall_in_cyc = 0; stall_out_cyc = 0;

        repeat (10) @(posedge clk);
        rstn = 1;
        repeat (5) @(posedge clk);

        //   name                                   words gap dly  lo  hold
        run("ideal",                                  16,   0,   0,  0,   0);
        run("single word",                             1,   0,   0,  0,   0);
        run("source (read DMA) bubbles",              40,  50,   0,  0,   0);
        run("source launches late",                   12,   0, 150,  0,   0);
        run("sink (write DMA) random ready down",     40,   0,   0, 60,   0);
        run("sink not ready for 300 cycles",          20,   0,   0,  0, 300);
        run("both sides random",                     128,  40,   0, 50,  40);
        run("max length",                           1023,  20,   0, 30,   0);
        for (t = 0; t < 10; t = t + 1)
            run($sformatf("random #%0d", t), $urandom_range(1, 200),
                $urandom_range(0, 70), $urandom_range(0, 60), $urandom_range(0, 80), $urandom_range(0, 100));

        if (errors == 0) $display("\n*** TEST PASSED: %0d runs ***", run_id);
        else             $display("\n*** TEST FAILED: %0d errors ***", errors);
        $finish;
    end

    initial begin
        #100_000_000;
        $display("*** GLOBAL TIMEOUT ***");
        $finish;
    end

endmodule
