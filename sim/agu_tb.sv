`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Testbench: AGU (DMA issue engine + footprint unit) with the real desc_table
//
//   The TB plays the decoder (SET_* writes, issue requests, flags_clr), the DFU (compute start / done, sizing,
//   write-back pool) and the buffers + DMA config masters (in_*_done, dma_*_done, wr_done pulses).
//   The AGU and the desc_table are the real RTL. Every check is self-checking; nothing needs to be read by eye.
//
//   What is covered
//     1. footprint unit        words = rows * ceil(cols / LANES), one cycle per bit of rows (also the matmul sizing)
//     2. contiguous load       VLOAD pool A: DDR address, words, BRAM base latched; descriptor pending -> ready
//     3. VLOAD_PAIR            both channels start together; VLOAD into pool B alone
//     4. strided load          one transaction per row: DDR += pitch, BRAM += row words; ready only after the last
//                              row; completion orders (buffer first / DMA first / together); stride == row = contiguous
//     5. store                 VSTORE waits while the result is computing; contiguous and strided
//     6. channel busy          a second load into a busy channel waits (no ack, no fail); channels are independent;
//                              dfu_wr_pool blocks a load into the buffer being written
//     7. shape_wait            a request on a descriptor whose footprint is still running waits, then uses the footprint
//     8. error cases           ERR_DESC / ERR_BOUNDS, and nothing is started
//     9. flags_clr             a new program clears pending / busy / ready of an aborted load or store
//////////////////////////////////////////////////////////////////////////////////
module agu_tb;

    localparam CLK_PERIOD = 10;

    localparam int DESC_ID_W = 4;
    localparam int MEM_AW    = 10;
    localparam int WORDS_W   = MEM_AW + 1;
    localparam int DATA_W    = 256;
    localparam int LANE_W    = 16;
    localparam int LANES     = DATA_W / LANE_W;
    localparam int WB        = DATA_W / 8;                 // bytes per BRAM word

    localparam [1:0] K_VLOAD = 2'd0, K_PAIR = 2'd1, K_VSTORE = 2'd2;
    localparam [1:0] POOL_A  = 2'b00, POOL_B = 2'b01, POOL_R = 2'b10;
    localparam [2:0] ERR_DESC = 3'd2, ERR_BOUNDS = 3'd4;
    localparam [2:0] F_HI = 3'd0, F_LO = 3'd1, F_LBASE = 3'd2, F_STRIDE = 3'd3, F_SHAPE = 3'd4;

    // ---- clock / reset ----
    logic clk = 0, rstn = 0;
    always #(CLK_PERIOD/2) clk = ~clk;

    // ---- decoder side ----
    logic                   cfg_we = 0;
    logic [DESC_ID_W-1:0]   cfg_desc = 0;
    logic [2:0]             cfg_field = 0;
    logic [15:0]            cfg_value = 0;
    logic [1:0]             cfg_dpool = 0;
    logic [10:0]            cfg_rows = 0, cfg_cols = 0;
    wire                    cfg_busy;
    logic                   flags_clr = 0;
    logic                   issue_req = 0;
    logic [1:0]             issue_kind = 0;
    logic [DESC_ID_W-1:0]   issue_desc_a = 0, issue_desc_b = 0;
    logic [1:0]             issue_pool = 0;
    wire                    issue_ack, issue_fail;
    wire  [2:0]             issue_fail_code;

    // ---- DFU side ----
    logic                   sz_go = 0;
    logic [DESC_ID_W-1:0]   sz_dst = 0;
    logic [10:0]            sz_rows = 0, sz_cols = 0;
    logic [1:0]             dfu_wr_pool = 0;
    logic                   dfu_go = 0, dfu_done = 0;
    logic [DESC_ID_W-1:0]   dfu_go_dst = 0, dfu_done_dst = 0;
    logic [10:0]            dfu_go_rows = 0, dfu_go_cols = 0;
    logic [WORDS_W-1:0]     dfu_go_words = 0;

    // ---- buffers / DMA masters ----
    logic in_a_done = 0, in_b_done = 0, dma_a_done = 0, dma_b_done = 0, wr_done = 0;

    // ---- AGU outputs ----
    wire [31:0]             cha_ddr_base, chb_ddr_base, st_ddr_base;
    wire [WORDS_W-1:0]      cha_words, chb_words, st_words;
    wire [MEM_AW-1:0]       cha_base, chb_base, st_base;
    wire                    cha_start, chb_start, st_go, st_start;
    wire                    cha_busy, chb_busy, any_pending, any_busy;
    wire                    go_a, go_b, fin_a, fin_b, fin_s, fp_done;
    wire [DESC_ID_W-1:0]    go_b_id, fin_a_id, fin_b_id, fin_s_id, fp_id;
    wire [WORDS_W-1:0]      fp_words;

    // ---- desc_table read data for the AGU ----
    wire                    ia_valid, ia_ready, ia_sbusy, ia_computing, ia_res;
    wire [MEM_AW-1:0]       ia_base;
    wire [10:0]             ia_rows, ia_cols;
    wire [WORDS_W-1:0]      ia_words;
    wire [15:0]             ia_stride;
    wire [31:0]             ia_ddr;
    wire                    ib_valid, ib_sbusy, ib_computing;
    wire [MEM_AW-1:0]       ib_base;
    wire [10:0]             ib_rows, ib_cols;
    wire [WORDS_W-1:0]      ib_words;
    wire [15:0]             ib_stride;
    wire [31:0]             ib_ddr;

    AGU #(.ADDR_WIDTH(32), .DESC_ID_W(DESC_ID_W), .MEM_ADDR_WIDTH(MEM_AW), .DATA_WIDTH(DATA_W), .LANE_W(LANE_W)) dut (
        .clk(clk), .rst_n(rstn),
        .cfg_we(cfg_we), .cfg_desc(cfg_desc), .cfg_field(cfg_field), .cfg_rows(cfg_rows), .cfg_cols(cfg_cols),
        .cfg_busy(cfg_busy),
        .flags_clr(flags_clr), .issue_req(issue_req), .issue_kind(issue_kind),
        .issue_desc_a(issue_desc_a), .issue_desc_b(issue_desc_b), .issue_pool(issue_pool),
        .issue_ack(issue_ack), .issue_fail(issue_fail), .issue_fail_code(issue_fail_code),
        .cha_ddr_base(cha_ddr_base), .cha_words(cha_words), .chb_ddr_base(chb_ddr_base), .chb_words(chb_words),
        .st_ddr_base(st_ddr_base), .st_words(st_words),
        .cha_base(cha_base), .chb_base(chb_base), .st_base(st_base),
        .ia_valid(ia_valid), .ia_ready(ia_ready), .ia_sbusy(ia_sbusy), .ia_computing(ia_computing), .ia_res(ia_res),
        .ia_base(ia_base), .ia_rows(ia_rows), .ia_cols(ia_cols), .ia_words(ia_words), .ia_stride(ia_stride), .ia_ddr(ia_ddr),
        .ib_valid(ib_valid), .ib_sbusy(ib_sbusy), .ib_computing(ib_computing),
        .ib_base(ib_base), .ib_rows(ib_rows), .ib_cols(ib_cols), .ib_words(ib_words), .ib_stride(ib_stride), .ib_ddr(ib_ddr),
        .go_a(go_a), .go_b(go_b), .go_b_id(go_b_id),
        .fin_a(fin_a), .fin_a_id(fin_a_id), .fin_b(fin_b), .fin_b_id(fin_b_id), .fin_s(fin_s), .fin_s_id(fin_s_id),
        .fp_done(fp_done), .fp_id(fp_id), .fp_words(fp_words),
        .sz_go(sz_go), .sz_dst(sz_dst), .sz_rows(sz_rows), .sz_cols(sz_cols), .dfu_wr_pool(dfu_wr_pool),
        .cha_start(cha_start), .chb_start(chb_start), .st_go(st_go), .st_start(st_start),
        .in_a_done(in_a_done), .in_b_done(in_b_done), .dma_a_done(dma_a_done), .dma_b_done(dma_b_done),
        .wr_done(wr_done),
        .cha_busy(cha_busy), .chb_busy(chb_busy), .any_pending(any_pending), .any_busy(any_busy)
    );

    desc_table #(.ADDR_WIDTH(32), .DESC_ID_W(DESC_ID_W), .MEM_ADDR_WIDTH(MEM_AW)) u_dt (
        .clk(clk), .rst_n(rstn), .flags_clr(flags_clr),
        .cfg_we(cfg_we), .cfg_desc(cfg_desc), .cfg_field(cfg_field), .cfg_value(cfg_value), .cfg_dpool(cfg_dpool),
        .cfg_rows(cfg_rows), .cfg_cols(cfg_cols),
        .sz_go(sz_go), .sz_dst(sz_dst), .sz_rows(sz_rows), .sz_cols(sz_cols),
        .fp_done(fp_done), .fp_id(fp_id), .fp_words(fp_words),
        .go_a(go_a), .go_a_id(issue_desc_a), .go_b(go_b), .go_b_id(go_b_id), .go_s(st_go), .go_s_id(issue_desc_a),
        .fin_a(fin_a), .fin_a_id(fin_a_id), .fin_b(fin_b), .fin_b_id(fin_b_id), .fin_s(fin_s), .fin_s_id(fin_s_id),
        .dfu_go(dfu_go), .dfu_go_dst(dfu_go_dst), .dfu_go_rows(dfu_go_rows), .dfu_go_cols(dfu_go_cols),
        .dfu_go_words(dfu_go_words), .dfu_done(dfu_done), .dfu_done_dst(dfu_done_dst),
        .look_a('0), .la_valid(), .la_ready(), .la_pending(), .la_sbusy(), .la_computing(), .la_pool(),
        .la_base(), .la_rows(), .la_cols(), .la_words(),
        .look_b('0), .lb_valid(), .lb_ready(), .lb_pending(), .lb_sbusy(), .lb_computing(), .lb_pool(),
        .lb_base(), .lb_rows(), .lb_cols(), .lb_words(),
        .look_d('0), .ld_pending(), .ld_busy(), .ld_sbusy(), .ld_lbase(), .ld_dpool(), .ld_words(),
        .issue_desc_a(issue_desc_a),
        .ia_valid(ia_valid), .ia_ready(ia_ready), .ia_sbusy(ia_sbusy), .ia_computing(ia_computing), .ia_res(ia_res),
        .ia_base(ia_base), .ia_rows(ia_rows), .ia_cols(ia_cols), .ia_words(ia_words), .ia_stride(ia_stride), .ia_ddr(ia_ddr),
        .issue_desc_b(issue_desc_b),
        .ib_valid(ib_valid), .ib_sbusy(ib_sbusy), .ib_computing(ib_computing),
        .ib_base(ib_base), .ib_rows(ib_rows), .ib_cols(ib_cols), .ib_words(ib_words), .ib_stride(ib_stride), .ib_ddr(ib_ddr),
        .wait_desc('0), .wait_ready(), .wait_pending(), .wait_busy()
    );

    // =========================================================================
    // bookkeeping
    // =========================================================================
    int errors  = 0;
    int test_id = 0;

    task automatic fail(input string msg);
        begin errors = errors + 1; $display("[%0t] ERROR: %s", $time, msg); end
    endtask

    function automatic int words_of(input int rows, input int cols);
        return rows * ((cols + LANES - 1) / LANES);
    endfunction

    function automatic int bitlen(input int r);
        int n;
        begin
            n = 0;
            while (r > 0) begin n = n + 1; r = r >> 1; end
            return (n == 0) ? 1 : n;
        end
    endfunction

    // transactions seen on the three channels (0 = A, 1 = B, 2 = store)
    logic [31:0] obs_ddr   [0:2][0:63];
    int          obs_words [0:2][0:63];
    int          obs_base  [0:2][0:63];
    int          obs_n     [0:2];
    int          nfin_a = 0, nfin_b = 0, nfin_s = 0;

    // behaviour of the buffers / DMA masters: delay (clocks) from a start pulse to each done pulse
    int bd_a = 2, dd_a = 3, bd_b = 2, dd_b = 3, wd_s = 3;
    bit auto_a = 1, auto_b = 1, auto_s = 1;

    task automatic begin_test(input string name);
        begin
            test_id = test_id + 1;
            $display("\n==== test %0d: %0s ====", test_id, name);
            for (int c = 0; c < 3; c++) obs_n[c] = 0;
            nfin_a = 0; nfin_b = 0; nfin_s = 0;
            bd_a = 2; dd_a = 3; bd_b = 2; dd_b = 3; wd_s = 3;
            auto_a = 1; auto_b = 1; auto_s = 1;
            dfu_wr_pool <= 2'b00;
        end
    endtask

    // =========================================================================
    // buffer / DMA master model: one-clock done pulses after a programmable delay
    //   ch 0 in_a_done  1 dma_a_done  2 in_b_done  3 dma_b_done  4 wr_done
    // =========================================================================
    task automatic pulse(input int ch, input int dly);
        begin
            repeat (dly) @(posedge clk);
            case (ch)
                0: in_a_done  <= 1;
                1: dma_a_done <= 1;
                2: in_b_done  <= 1;
                3: dma_b_done <= 1;
                default: wr_done <= 1;
            endcase
            @(posedge clk);
            case (ch)
                0: in_a_done  <= 0;
                1: dma_a_done <= 0;
                2: in_b_done  <= 0;
                3: dma_b_done <= 0;
                default: wr_done <= 0;
            endcase
        end
    endtask

    task automatic manual_a(input int b, input int d);
        begin fork pulse(0, b); pulse(1, d); join end
    endtask

    task automatic on_start(input int ch);
        int b, d;
        begin
            case (ch)
                0: begin obs_ddr[0][obs_n[0]] = cha_ddr_base; obs_words[0][obs_n[0]] = cha_words; obs_base[0][obs_n[0]] = cha_base; obs_n[0]++; b = bd_a; d = dd_a; end
                1: begin obs_ddr[1][obs_n[1]] = chb_ddr_base; obs_words[1][obs_n[1]] = chb_words; obs_base[1][obs_n[1]] = chb_base; obs_n[1]++; b = bd_b; d = dd_b; end
                default: begin obs_ddr[2][obs_n[2]] = st_ddr_base; obs_words[2][obs_n[2]] = st_words; obs_base[2][obs_n[2]] = st_base; obs_n[2]++; b = wd_s; d = 0; end
            endcase
            $display("[%0t] START ch%0d  ddr=0x%08h words=%0d base=%0d", $time, ch,
                     (ch == 0) ? cha_ddr_base : (ch == 1) ? chb_ddr_base : st_ddr_base,
                     (ch == 0) ? cha_words    : (ch == 1) ? chb_words    : st_words,
                     (ch == 0) ? cha_base     : (ch == 1) ? chb_base     : st_base);
            if (ch == 0 && auto_a) fork pulse(0, b); pulse(1, d); join_none
            if (ch == 1 && auto_b) fork pulse(2, b); pulse(3, d); join_none
            if (ch == 2 && auto_s) fork pulse(4, b); join_none
        end
    endtask

    always @(posedge clk) if (rstn) begin
        if (cha_start) on_start(0);
        if (chb_start) on_start(1);
        if (st_start)  on_start(2);
        if (fin_a) nfin_a = nfin_a + 1;
        if (fin_b) nfin_b = nfin_b + 1;
        if (fin_s) nfin_s = nfin_s + 1;
    end

    // =========================================================================
    // protocol monitors
    // =========================================================================
    int su_cycles = 0, su_rows_q = 0, su_cols_q = 0;

    always @(posedge clk) if (rstn) begin
        if (issue_ack && issue_fail)                    fail("issue_ack and issue_fail in the same cycle");
        if ((issue_ack || issue_fail) && ia_sbusy)      fail("request answered while the descriptor footprint was still running (shape_wait)");
        if (cha_start && !cha_busy)                     fail("cha_start while channel A is not pending");
        if (chb_start && !chb_busy)                     fail("chb_start while channel B is not pending");
        if (st_start  && !any_busy)                     fail("st_start while the store is not busy");

        if (cfg_we && cfg_field == F_SHAPE) begin
            su_cycles = 0; su_rows_q = cfg_rows; su_cols_q = cfg_cols;
        end else if (sz_go) begin
            su_cycles = 0; su_rows_q = sz_rows;  su_cols_q = sz_cols;
        end
        if (dut.su_busy) begin
            su_cycles = su_cycles + 1;
            if (dut.su_last) begin
                $display("[%0t] footprint d%0d: rows=%0d cols=%0d -> %0d words in %0d cycle(s)", $time,
                         dut.su_id, su_rows_q, su_cols_q, dut.su_acc_n, su_cycles);
                if (su_cycles != bitlen(su_rows_q))
                    fail($sformatf("footprint unit took %0d cycles for rows=%0d, expected %0d", su_cycles, su_rows_q, bitlen(su_rows_q)));
                if (dut.su_acc_n !== words_of(su_rows_q, su_cols_q))
                    fail($sformatf("footprint %0d words for rows=%0d cols=%0d, expected %0d", dut.su_acc_n, su_rows_q, su_cols_q, words_of(su_rows_q, su_cols_q)));
            end
        end
    end

    // =========================================================================
    // decoder / DFU helpers
    // =========================================================================
    task automatic cfg_pulse(input [3:0] d, input [2:0] f, input [15:0] v, input [10:0] r, input [10:0] c, input [1:0] dp);
        begin
            cfg_we <= 1; cfg_desc <= d; cfg_field <= f; cfg_value <= v; cfg_rows <= r; cfg_cols <= c; cfg_dpool <= dp;
            @(posedge clk);
            cfg_we <= 0;
        end
    endtask

    task automatic wait_fp();
        begin
            @(posedge clk);
            while (cfg_busy) @(posedge clk);
        end
    endtask

    // a matrix descriptor like emit_mat; wait_done = 0 leaves the footprint unit running
    task automatic set_desc(input [3:0] d, input [31:0] ddr, input int base, input int stride,
                            input int rows, input int cols, input bit wait_done);
        begin
            cfg_pulse(d, F_HI,     ddr[31:16], 0, 0, 0);
            cfg_pulse(d, F_LO,     ddr[15:0],  0, 0, 0);
            cfg_pulse(d, F_LBASE,  base[15:0], 0, 0, 2'b00);
            cfg_pulse(d, F_STRIDE, stride[15:0], 0, 0, 0);
            while (cfg_busy) @(posedge clk);                  // the decoder issues SET_SHAPE only while the unit is idle
            cfg_pulse(d, F_SHAPE,  16'd0, rows[10:0], cols[10:0], 0);
            if (wait_done) wait_fp();
        end
    endtask

    // a compute result descriptor like emit_dst (no shape)
    task automatic set_dst(input [3:0] d, input [31:0] ddr, input int base, input int stride);
        begin
            cfg_pulse(d, F_HI,     ddr[31:16], 0, 0, 0);
            cfg_pulse(d, F_LO,     ddr[15:0],  0, 0, 0);
            cfg_pulse(d, F_LBASE,  base[15:0], 0, 0, 2'b00);
            cfg_pulse(d, F_STRIDE, stride[15:0], 0, 0, 0);
        end
    endtask

    task automatic dfu_start(input [3:0] dst, input int rows, input int cols);
        begin
            dfu_go_dst <= dst; dfu_go_rows <= rows[10:0]; dfu_go_cols <= cols[10:0];
            dfu_go_words <= words_of(rows, cols); dfu_go <= 1;
            @(posedge clk);
            dfu_go <= 0;
        end
    endtask

    task automatic dfu_finish(input [3:0] dst);
        begin
            dfu_done_dst <= dst; dfu_done <= 1;
            @(posedge clk);
            dfu_done <= 0;
        end
    endtask

    task automatic issue_start(input [1:0] kind, input [3:0] da, input [3:0] db, input [1:0] pool);
        begin
            issue_kind <= kind; issue_desc_a <= da; issue_desc_b <= db; issue_pool <= pool; issue_req <= 1;
        end
    endtask

    // poll the answer; the request is dropped when it is answered, kept when the poll times out
    task automatic issue_poll(input int max, output bit acked, output bit failed, output [2:0] code);
        int n;
        begin
            acked = 0; failed = 0; code = 0; n = 0;
            while (!acked && !failed && n < max) begin
                @(posedge clk);
                n = n + 1;
                if (issue_ack)  acked = 1;
                if (issue_fail) begin failed = 1; code = issue_fail_code; end
            end
            if (acked || failed) issue_req <= 0;
        end
    endtask

    task automatic do_issue_ok(input [1:0] kind, input [3:0] da, input [3:0] db, input [1:0] pool, input string what);
        bit a, f; logic [2:0] c;
        begin
            issue_start(kind, da, db, pool);
            issue_poll(300, a, f, c);
            if (!a) fail($sformatf("%0s: request not accepted (failed=%0d code=%0d)", what, f, c));
        end
    endtask

    task automatic wait_idle(input int max);
        int n;
        begin
            @(posedge clk);
            n = 0;
            while ((cha_busy || chb_busy || any_busy) && n < max) begin @(posedge clk); n = n + 1; end
            if (cha_busy || chb_busy || any_busy) fail("timeout waiting for the channels to become idle");
            repeat (3) @(posedge clk);
        end
    endtask

    task automatic wait_obs(input int ch, input int n, input int max);
        int k;
        begin
            k = 0;
            while (obs_n[ch] < n && k < max) begin @(posedge clk); k = k + 1; end
            if (obs_n[ch] < n) fail($sformatf("channel %0d: expected %0d start(s), saw %0d", ch, n, obs_n[ch]));
        end
    endtask

    task automatic expect_start(input int ch, input int idx, input [31:0] ddr, input int words, input int base);
        begin
            if (idx >= obs_n[ch]) fail($sformatf("ch%0d start %0d missing (saw %0d)", ch, idx, obs_n[ch]));
            else begin
                if (obs_ddr[ch][idx]   !== ddr)   fail($sformatf("ch%0d start %0d: ddr 0x%08h, expected 0x%08h", ch, idx, obs_ddr[ch][idx], ddr));
                if (obs_words[ch][idx] !== words) fail($sformatf("ch%0d start %0d: words %0d, expected %0d", ch, idx, obs_words[ch][idx], words));
                if (obs_base[ch][idx]  !== base)  fail($sformatf("ch%0d start %0d: base %0d, expected %0d", ch, idx, obs_base[ch][idx], base));
            end
        end
    endtask

    task automatic expect_count(input int ch, input int n);
        begin
            if (obs_n[ch] !== n) fail($sformatf("ch%0d: %0d start(s), expected %0d", ch, obs_n[ch], n));
        end
    endtask

    task automatic expect_desc(input [3:0] d, input bit pend, input bit rdy);
        begin
            if (u_dt.desc_pending[d] !== pend) fail($sformatf("d%0d pending = %0b, expected %0b", d, u_dt.desc_pending[d], pend));
            if (u_dt.desc_ready[d]   !== rdy)  fail($sformatf("d%0d ready = %0b, expected %0b", d, u_dt.desc_ready[d], rdy));
        end
    endtask

    task automatic expect_fail(input string what, input [2:0] code);
        bit a, f; logic [2:0] c; int n0, n1, n2;
        begin
            n0 = obs_n[0]; n1 = obs_n[1]; n2 = obs_n[2];
            issue_poll(300, a, f, c);
            if (a)               fail($sformatf("%0s: accepted, expected an error", what));
            else if (!f)         fail($sformatf("%0s: no answer", what));
            else if (c !== code) fail($sformatf("%0s: error code %0d, expected %0d", what, c, code));
            else                 $display("     %0s -> error code %0d as expected", what, c);
            repeat (5) @(posedge clk);
            if (cha_busy || chb_busy || any_busy || obs_n[0] != n0 || obs_n[1] != n1 || obs_n[2] != n2)
                fail($sformatf("%0s: a transfer was started although the request failed", what));
        end
    endtask

    // =========================================================================
    // scenarios
    // =========================================================================
    task automatic t_footprint();
        int rows_l [0:7];
        int cols_l [0:7];
        begin
            begin_test("footprint unit: words = rows * ceil(cols / LANES), one cycle per bit of rows");
            rows_l[0] = 1;   cols_l[0] = 1;
            rows_l[1] = 4;   cols_l[1] = 40;
            rows_l[2] = 5;   cols_l[2] = 33;
            rows_l[3] = 64;  cols_l[3] = 16 * LANES;
            rows_l[4] = 100; cols_l[4] = 16;
            rows_l[5] = 127; cols_l[5] = 17;
            rows_l[6] = 1;   cols_l[6] = 2047;
            rows_l[7] = 8;   cols_l[7] = 2 * LANES;
            for (int i = 0; i < 8; i++) begin
                set_desc(i[3:0], 0, 0, 0, rows_l[i], cols_l[i], 1'b1);
                if (u_dt.desc_words[i] !== words_of(rows_l[i], cols_l[i]))
                    fail($sformatf("d%0d: footprint %0d words for %0dx%0d, expected %0d", i, u_dt.desc_words[i],
                                   rows_l[i], cols_l[i], words_of(rows_l[i], cols_l[i])));
            end
            // the matmul sizing request of the DFU uses the same unit
            sz_dst <= 4'd9; sz_rows <= 11'd5; sz_cols <= 11'd33; sz_go <= 1;
            @(posedge clk);
            sz_go <= 0;
            wait_fp();
            if (u_dt.desc_words[9] !== words_of(5, 33)) fail($sformatf("sizing: %0d words, expected %0d", u_dt.desc_words[9], words_of(5, 33)));
        end
    endtask

    task automatic t_load_contig();
        begin
            begin_test("contiguous VLOAD into pool A");
            set_desc(0, 32'h0000_1000, 8, 0, 4, 40, 1'b1);                 // 4 x 3 words = 12
            do_issue_ok(K_VLOAD, 4'd0, 4'd0, POOL_A, "VLOAD d0 pool A");
            wait_idle(300);
            expect_count(0, 1); expect_count(1, 0);
            expect_start(0, 0, 32'h0000_1000, 12, 8);
            expect_desc(0, 1'b0, 1'b1);
            if (nfin_a !== 1) fail($sformatf("fin_a pulsed %0d times, expected 1", nfin_a));
        end
    endtask

    task automatic t_pair_and_poolb();
        begin
            begin_test("VLOAD_PAIR starts both channels; VLOAD into pool B alone");
            set_desc(1, 32'h0000_2000, 0,   0, 2, 32, 1'b1);                // 4 words
            set_desc(2, 32'h0000_3000, 100, 0, 1, 48, 1'b1);                // 3 words
            do_issue_ok(K_PAIR, 4'd1, 4'd2, POOL_A, "VLOAD_PAIR d1,d2");
            wait_idle(300);
            expect_count(0, 1); expect_count(1, 1);
            expect_start(0, 0, 32'h0000_2000, 4, 0);
            expect_start(1, 0, 32'h0000_3000, 3, 100);
            expect_desc(1, 1'b0, 1'b1); expect_desc(2, 1'b0, 1'b1);
            if (u_dt.desc_pool[1] !== 2'd0 || u_dt.desc_pool[2] !== 2'd1) fail("pair: descriptors not in pools A and B");

            for (int c = 0; c < 3; c++) obs_n[c] = 0;
            set_desc(3, 32'h0000_4000, 50, 0, 1, 16, 1'b1);
            do_issue_ok(K_VLOAD, 4'd3, 4'd0, POOL_B, "VLOAD d3 pool B");
            wait_idle(300);
            expect_count(0, 0); expect_count(1, 1);
            expect_start(1, 0, 32'h0000_4000, 1, 50);
            expect_desc(3, 1'b0, 1'b1);
            if (u_dt.desc_pool[3] !== 2'd1) fail("VLOAD pool B: descriptor not in pool B");
        end
    endtask

    // one strided load of 5 rows, with the given completion delays
    task automatic strided_case(input int b, input int d, input int stride);
        int st;
        begin
            for (int c = 0; c < 3; c++) obs_n[c] = 0;
            nfin_a = 0;
            bd_a = b; dd_a = d;
            set_desc(4, 32'h0000_8000, 20, stride, 5, 32, 1'b1);            // 5 rows of 2 words
            do_issue_ok(K_VLOAD, 4'd4, 4'd0, POOL_A, "strided VLOAD");
            wait_idle(600);
            if (stride == 2) begin                                          // pitch = row: contiguous
                expect_count(0, 1);
                expect_start(0, 0, 32'h0000_8000, 10, 20);
            end else begin
                expect_count(0, 5);
                for (int r = 0; r < 5; r++)
                    expect_start(0, r, 32'h0000_8000 + r * stride * WB, 2, 20 + 2 * r);
            end
            expect_desc(4, 1'b0, 1'b1);
            if (nfin_a !== 1) fail($sformatf("fin_a pulsed %0d times, expected 1 (last row only)", nfin_a));
        end
    endtask

    task automatic t_strided_load();
        begin
            begin_test("strided VLOAD: one transaction per row, DDR += pitch, BRAM += row; ready after the last row");
            $display("     buffer done first, DMA later");     strided_case(2, 5, 7);
            $display("     DMA done first, buffer later");     strided_case(5, 2, 7);
            $display("     both together");                    strided_case(3, 3, 7);
            $display("     fastest");                          strided_case(1, 1, 7);
            $display("     buffer long before the DMA (a start pulse must not be lost)"); strided_case(1, 12, 7);
            $display("     DMA long before the buffer");       strided_case(12, 1, 7);
            $display("     pitch not a power of two");         strided_case(2, 3, 17);
            $display("     pitch equal to the row: one contiguous transaction"); strided_case(2, 3, 2);
        end
    endtask

    task automatic t_store();
        bit a, f; logic [2:0] c;
        begin
            begin_test("VSTORE: waits for the result, contiguous and strided");
            set_dst(5, 32'h0001_0000, 30, 0);
            dfu_start(5, 3, 20);                                            // 3 x 2 = 6 words, still computing
            issue_start(K_VSTORE, 4'd5, 4'd0, POOL_A);
            issue_poll(30, a, f, c);
            if (a || f) fail("VSTORE answered while the result is still being computed");
            dfu_finish(5);
            issue_poll(100, a, f, c);
            if (!a) fail($sformatf("VSTORE not accepted after the compute finished (failed=%0d code=%0d)", f, c));
            wait_idle(300);
            expect_count(2, 1);
            expect_start(2, 0, 32'h0001_0000, 6, 30);
            if (u_dt.desc_busy[5] !== 1'b0) fail("d5 still busy after the store");
            if (nfin_s !== 1) fail($sformatf("fin_s pulsed %0d times, expected 1", nfin_s));

            // strided store: 4 rows of 2 words, pitch 5 words
            obs_n[2] = 0; nfin_s = 0;
            set_dst(6, 32'h0002_0000, 64, 5);
            dfu_start(6, 4, 20);
            dfu_finish(6);
            do_issue_ok(K_VSTORE, 4'd6, 4'd0, POOL_A, "strided VSTORE");
            wait_idle(600);
            expect_count(2, 4);
            for (int r = 0; r < 4; r++)
                expect_start(2, r, 32'h0002_0000 + r * 5 * WB, 2, 64 + 2 * r);
            if (u_dt.desc_busy[6] !== 1'b0) fail("d6 still busy after the strided store");
            if (nfin_s !== 1) fail($sformatf("fin_s pulsed %0d times, expected 1 (last row only)", nfin_s));
        end
    endtask

    task automatic t_channel_busy();
        bit a, f; logic [2:0] c;
        begin
            begin_test("busy channels: a second load waits, channels are independent, write-back blocks a load");
            set_desc(0, 32'h0000_1000, 0,  0, 1, 64, 1'b1);                 // 4 words
            set_desc(6, 32'h0000_5000, 10, 0, 1, 32, 1'b1);                 // 2 words
            set_desc(7, 32'h0000_6000, 20, 0, 1, 32, 1'b1);                 // 2 words
            auto_a = 0;
            do_issue_ok(K_VLOAD, 4'd0, 4'd0, POOL_A, "first load into pool A");
            wait_obs(0, 1, 50);
            // pool B is a different channel: accepted while A is pending
            do_issue_ok(K_VLOAD, 4'd7, 4'd0, POOL_B, "load into pool B while A is pending");
            // pool A again: must wait
            issue_start(K_VLOAD, 4'd6, 4'd0, POOL_A);
            issue_poll(40, a, f, c);
            if (a || f) fail("a load into a busy channel was answered (it must wait)");
            // the channel finishes the first load while the request is polled in parallel, so the request
            // is dropped on the very edge it is accepted (like the decoder), never issued twice
            fork
                manual_a(2, 3);
                issue_poll(100, a, f, c);
            join
            if (!a) fail("the waiting load was not accepted after the channel became free");
            wait_obs(0, 2, 50);
            manual_a(2, 3);
            wait_idle(300);
            expect_count(0, 2); expect_count(1, 1);
            expect_start(0, 0, 32'h0000_1000, 4, 0);
            expect_start(0, 1, 32'h0000_5000, 2, 10);
            expect_start(1, 0, 32'h0000_6000, 2, 20);
            expect_desc(0, 1'b0, 1'b1); expect_desc(6, 1'b0, 1'b1); expect_desc(7, 1'b0, 1'b1);

            // a compute writing pool A: a load into pool A waits, pool B does not
            for (int k = 0; k < 3; k++) obs_n[k] = 0;
            auto_a = 1;
            dfu_wr_pool <= 2'b01;
            issue_start(K_VLOAD, 4'd6, 4'd0, POOL_A);
            issue_poll(40, a, f, c);
            if (a || f) fail("a load into pool A was answered while a compute writes pool A");
            dfu_wr_pool <= 2'b00;
            issue_poll(100, a, f, c);
            if (!a) fail("the load into pool A was not accepted after the write-back finished");
            wait_idle(300);
            expect_count(0, 1);
        end
    endtask

    task automatic t_shape_wait();
        begin
            begin_test("shape_wait: a request on a descriptor whose footprint is running waits, then uses the footprint");
            set_desc(8, 32'h0000_7000, 40, 0, 100, 16, 1'b0);              // 100 words, 7 footprint cycles
            do_issue_ok(K_VLOAD, 4'd8, 4'd0, POOL_A, "VLOAD right after SET_SHAPE");
            wait_idle(600);
            expect_count(0, 1);
            expect_start(0, 0, 32'h0000_7000, 100, 40);
        end
    endtask

    task automatic t_errors();
        begin
            begin_test("error cases: nothing is started");
            // ids 12 .. 15 are not configured after reset ... d12 is never touched in this TB
            issue_start(K_VLOAD, 4'd12, 4'd0, POOL_A);
            expect_fail("VLOAD of an unconfigured descriptor", ERR_DESC);

            set_desc(10, 32'h0000_9000, 0, 0, 4, 32, 1'b1);
            issue_start(K_VLOAD, 4'd10, 4'd0, POOL_R);
            expect_fail("VLOAD into the result pool", ERR_DESC);

            issue_start(K_PAIR, 4'd10, 4'd12, POOL_A);
            expect_fail("VLOAD_PAIR with an unconfigured descriptor B", ERR_DESC);

            issue_start(K_VSTORE, 4'd10, 4'd0, POOL_A);
            expect_fail("VSTORE of a descriptor that is no compute result", ERR_DESC);

            set_desc(11, 32'h0000_9000, 0, 0, 4, 0, 1'b1);
            issue_start(K_VLOAD, 4'd11, 4'd0, POOL_A);
            expect_fail("VLOAD with zero columns", ERR_BOUNDS);

            set_desc(11, 32'h0000_9000, 0, 0, 0, 32, 1'b1);
            issue_start(K_VLOAD, 4'd11, 4'd0, POOL_A);
            expect_fail("VLOAD with zero rows", ERR_BOUNDS);

            set_desc(11, 32'h0000_9000, 0, 3, 4, 4 * LANES, 1'b1);         // 4 words per row, pitch 3
            issue_start(K_VLOAD, 4'd11, 4'd0, POOL_A);
            expect_fail("VLOAD with a pitch smaller than a row", ERR_BOUNDS);

            set_dst(13, 32'h0003_0000, 0, 3);
            dfu_start(13, 4, 4 * LANES);
            dfu_finish(13);
            issue_start(K_VSTORE, 4'd13, 4'd0, POOL_A);
            expect_fail("VSTORE with a pitch smaller than a row", ERR_BOUNDS);
        end
    endtask

    task automatic t_flags_clr();
        begin
            begin_test("flags_clr: an aborted load and store are forgotten");
            set_desc(0, 32'h0000_1000, 0, 0, 1, 64, 1'b1);
            auto_a = 0;
            do_issue_ok(K_VLOAD, 4'd0, 4'd0, POOL_A, "load that will be aborted");
            wait_obs(0, 1, 50);
            if (!cha_busy) fail("channel A not busy before the abort");
            expect_desc(0, 1'b1, 1'b0);
            flags_clr <= 1; @(posedge clk); flags_clr <= 0; @(posedge clk);
            if (cha_busy) fail("channel A still busy after flags_clr");
            expect_desc(0, 1'b0, 1'b0);

            // a new load works
            for (int k = 0; k < 3; k++) obs_n[k] = 0;
            auto_a = 1;
            do_issue_ok(K_VLOAD, 4'd0, 4'd0, POOL_A, "load after the abort");
            wait_idle(300);
            expect_count(0, 1);
            expect_desc(0, 1'b0, 1'b1);

            // an aborted strided store
            set_dst(5, 32'h0001_0000, 30, 5);
            dfu_start(5, 4, 20);
            dfu_finish(5);
            auto_s = 0;
            do_issue_ok(K_VSTORE, 4'd5, 4'd0, POOL_A, "store that will be aborted");
            wait_obs(2, 1, 50);
            if (!any_busy) fail("store not busy before the abort");
            flags_clr <= 1; @(posedge clk); flags_clr <= 0; @(posedge clk);
            if (any_busy) fail("store still busy after flags_clr");
        end
    endtask

    // =========================================================================
    // main
    // =========================================================================
    initial begin
        $dumpfile("agu_tb.vcd");
        $dumpvars(0, agu_tb);
        for (int c = 0; c < 3; c++) obs_n[c] = 0;
        repeat (5) @(posedge clk);
        rstn = 1;
        repeat (3) @(posedge clk);

        t_footprint();
        t_load_contig();
        t_pair_and_poolb();
        t_strided_load();
        t_store();
        t_channel_busy();
        t_shape_wait();
        t_errors();
        t_flags_clr();

        repeat (10) @(posedge clk);
        if (errors == 0) $display("\n*** AGU TEST PASSED: %0d tests ***", test_id);
        else             $display("\n*** AGU TEST FAILED: %0d errors in %0d tests ***", errors, test_id);
        $finish;
    end

    initial begin
        #20_000_000;
        $display("*** GLOBAL TIMEOUT ***");
        $finish;
    end

endmodule
