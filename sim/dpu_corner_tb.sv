`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// dpu_corner_tb: unit test of the DPU datapath (DPU.sv + dpu_pe.sv + dpu_controller.sv) on its own.
//
// The DPU is driven the way the DFU drives it (one word per cycle, in_first / in_last / in_a_load / in_mask /
// in_sel), but with values and sequences the system-level tests cannot reach easily:
//   * wrap-around of ADD / SUB in every lane, no carry between lanes
//   * rounding of the narrowed product at the exact half points (positive, negative, just below, just above)
//   * the 48-bit accumulators: per-lane sums before the adder tree and the total after it are compared with a
//     64-bit reference (white box), including a run that is long enough to wrap the 48 bits
//   * bubbles (in_valid = 0 with garbage on every other input) in the middle of an accumulation / output word
//   * matmul words of K = 1, LANES-1, LANES, LANES+1 ... steps, back to back, the A shift register
//   * transpose gather: element select, masked source rows, back-to-back words
//   * operation changes from one cycle to the next
// Several DPU configurations run one after the other (LANES 16 / 4 / 2 / 1, FRAC_BITS 15 / 8 / 1 / 0,
// ROUND_EN 1 / 0); the first one is the hardware build (16 PEs, Q1.15, rounding on).
//
// Needs only rtl/DPU.sv, rtl/dpu_pe.sv, rtl/dpu_controller.sv. No BRAM models, no environment.
// Simulator independent: inputs change on the falling clock edge, own xorshift random numbers (+seed=<n>).
//////////////////////////////////////////////////////////////////////////////////

module dpu_unit #(
    parameter int LANES     = 16,
    parameter int FRAC_BITS = 15,
    parameter int ROUND_EN  = 1,
    parameter int ACC_W     = 48,
    parameter int LONG_RUN  = 0,          // 1: also run the accumulation that wraps the 48-bit accumulators
    parameter     NAME      = "dpu"
)(
    input logic clk
);
    localparam int LANE_W = 16;
    localparam int DW     = LANES * LANE_W;
    localparam int SELW   = (LANES > 1) ? $clog2(LANES) : 1;
    localparam int LEVELS = $clog2(LANES);

    localparam [2:0] OP_ADD = 3'd0, OP_SUB = 3'd1, OP_MAC = 3'd2, OP_MUL = 3'd3, OP_MATMUL = 3'd4, OP_GATHER = 3'd5;

    logic              rst_n = 0;
    logic              in_valid = 0;
    logic [2:0]        op = 0;
    logic              in_first = 0, in_last = 0, in_a_load = 0, in_bcast_a = 0;
    logic [SELW-1:0]   in_sel = 0;
    logic [LANES-1:0]  in_mask = 0;
    logic [DW-1:0]     a = 0, b = 0;
    wire               out_valid;
    wire  [DW-1:0]     out_data;

    DPU #(
        .DATA_WIDTH (DW),
        .LANE_W     (LANE_W),
        .ACC_W      (ACC_W),
        .FRAC_BITS  (FRAC_BITS),
        .ROUND_EN   (ROUND_EN)
    ) dut (
        .clk(clk), .rst_n(rst_n),
        .in_valid(in_valid), .op(op), .in_first(in_first), .in_last(in_last), .in_sel(in_sel),
        .in_a_load(in_a_load), .in_bcast_a(in_bcast_a), .in_mask(in_mask), .a(a), .b(b),
        .out_valid(out_valid), .out_data(out_data)
    );

    // ---------------- bookkeeping ----------------
    int    errors = 0;
    int    checks = 0;
    int    n_out  = 0;
    string cur    = "";

    task automatic fail(input string msg);
        begin
            errors = errors + 1;
            if (errors <= 40) $display("[%0t] ERROR %0s (%0s): %0s", $time, NAME, cur, msg);
        end
    endtask

    // ---------------- random numbers ----------------
    // A call of rnd32 / rnd_range / rel / rword is always a statement of its own, never an arm of an if / else or
    // of ?: and never two in one expression: simulators differ in how often and in which order they evaluate
    // those, and the stimulus would differ from one simulator to the next. The generator state printed in the
    // summary is the proof that it does not.
    logic [31:0] rng = 32'h2468_ACE1;
    function automatic logic [31:0] rnd32();
        begin
            rng = rng ^ (rng << 13);
            rng = rng ^ (rng >> 17);
            rng = rng ^ (rng << 5);
            return rng;
        end
    endfunction
    function automatic int rnd_range(input int lo, input int hi);
        logic [31:0] r;
        begin
            r = rnd32();
            return lo + (r % (hi - lo + 1));
        end
    endfunction
    // element: mode 0 full range, 1 biased to the corners of the range and of the rounding
    function automatic logic [15:0] rel(input int mode);
        logic [31:0] r;
        begin
            r = rnd32();
            if (mode == 0) return r[15:0];
            case (r[4:0])
                5'd0:    return 16'h8000;
                5'd1:    return 16'h7FFF;
                5'd2:    return 16'h8001;
                5'd3:    return 16'h0000;
                5'd4:    return 16'h0001;
                5'd5:    return 16'hFFFF;
                5'd6:    return 16'h4000;
                5'd7:    return 16'hC000;
                5'd8:    return 16'h3FFF;
                5'd9:    return 16'h4001;
                5'd10:   return 16'h0003;
                5'd11:   return 16'hFFFD;
                5'd12:   return 16'h2000;
                5'd13:   return 16'h0002;
                5'd14:   return 16'hFFFE;
                5'd15:   return 16'h0080;
                5'd16:   return 16'h0100;
                5'd17:   return 16'hFF00;
                default: return r[31:16];
            endcase
        end
    endfunction
    function automatic logic [DW-1:0] rword(input int mode);
        logic [DW-1:0] w;
        begin
            for (int l = 0; l < LANES; l++) w[16*l +: 16] = rel(mode);
            return w;
        end
    endfunction

    // ---------------- reference arithmetic ----------------
    localparam longint RNDC = ((ROUND_EN != 0) && (FRAC_BITS > 0)) ? (64'sd1 <<< ((FRAC_BITS > 0) ? FRAC_BITS - 1 : 0)) : 64'sd0;

    function automatic longint prod(input logic [15:0] x, input logic [15:0] y);
        logic signed [15:0] xs, ys;
        longint             p;
        begin
            xs = x; ys = y;
            p  = xs * ys;
            return p;
        end
    endfunction
    // add 0.5, drop FRAC_BITS bits, keep 16 bits (wraps)
    function automatic logic [15:0] narrow(input longint v);
        longint s;
        begin
            s = (v + RNDC) >>> FRAC_BITS;
            return s[15:0];
        end
    endfunction

    // ---------------- scoreboard: expected output words, in order ----------------
    localparam int QN = 1024;
    logic [DW-1:0] q_exp [0:QN-1];
    int            q_wr = 0, q_rd = 0;

    task automatic expect_word(input logic [DW-1:0] w);
        begin
            if (q_wr - q_rd >= QN) fail("testbench: expected-word queue overflow");
            q_exp[q_wr % QN] = w;
            q_wr = q_wr + 1;
        end
    endtask

    function automatic string hex_lanes(input logic [DW-1:0] w);
        string s;
        begin
            s = "";
            for (int l = 0; l < LANES; l++) s = {s, $sformatf("%04h ", w[16*l +: 16])};
            return s;
        end
    endfunction

    always @(negedge clk) begin
        if (rst_n && out_valid === 1'b1) begin
            n_out = n_out + 1;
            if (q_rd == q_wr) begin
                fail("out_valid with no result expected");
            end else begin
                checks = checks + 1;
                if (out_data !== q_exp[q_rd % QN]) begin
                    fail($sformatf("result word %0d differs", n_out));
                    $display("       DPU:      %0s", hex_lanes(out_data));
                    $display("       expected: %0s", hex_lanes(q_exp[q_rd % QN]));
                end
                q_rd = q_rd + 1;
            end
        end
        if (rst_n && out_valid === 1'bx) fail("out_valid is X");
    end

    // ---------------- white box: the accumulators of a dot product ----------------
    // lane sums before the adder tree (first reduction cycle) and the total in PE 0 (when the scalar is loaded)
    longint m_lane [0:LANES-1];      // reference lane sums of the running dot product
    longint m_total;
    bit     m_check_acc = 0;         // armed by the dot product driver
    always @(negedge clk) begin
        if (rst_n && m_check_acc) begin
            if (LEVELS > 0 && dut.u_ctrl.red_en && dut.u_ctrl.red_left == LEVELS) begin
                for (int p = 0; p < LANES; p++) begin
                    checks = checks + 1;
                    if (dut.acc_bus[p] !== m_lane[p][ACC_W-1:0])
                        fail($sformatf("accumulator of PE %0d before the adder tree = %012h, expected %012h", p,
                                       dut.acc_bus[p], m_lane[p][ACC_W-1:0]));
                end
            end
            if (dut.u_ctrl.dot_load) begin
                checks = checks + 1;
                if (dut.acc_bus[0] !== m_total[ACC_W-1:0])
                    fail($sformatf("dot product total in PE 0 = %012h, expected %012h", dut.acc_bus[0], m_total[ACC_W-1:0]));
                m_check_acc = 0;
            end
        end
    end

    // ---------------- driver ----------------
    // one cycle with a valid word
    task automatic drive(input [2:0] o, input logic first, input logic last, input logic aload, input logic bcast,
                         input logic [SELW-1:0] sel, input logic [LANES-1:0] mask,
                         input logic [DW-1:0] wa, input logic [DW-1:0] wb);
        begin
            in_valid = 1; op = o; in_first = first; in_last = last; in_a_load = aload; in_bcast_a = bcast;
            in_sel = sel; in_mask = mask; a = wa; b = wb;
            @(negedge clk);
            in_valid = 0;
        end
    endtask
    // n cycles without a valid word; garbage on everything else (it must be ignored). keep_op: the operation of the
    // running accumulation / word stays on `op` (as in the system, where it is constant for a whole run)
    task automatic bubble(input int n, input bit keep_op = 1'b1);
        logic [31:0] r;
        begin
            for (int i = 0; i < n; i++) begin
                r = rnd32();
                in_valid = 0;
                if (!keep_op) op = r[2:0] % 6;
                in_first = r[3]; in_last = r[4]; in_a_load = r[5]; in_bcast_a = r[6];
                in_sel = r[11:8]; in_mask = r[31:16];
                a = rword(0); b = rword(0);
                @(negedge clk);
            end
        end
    endtask
    task automatic maybe_bubble(input int pct);
        begin
            int n, r;
            r = rnd_range(0, 99);
            n = rnd_range(1, 3);
            if (r < pct) bubble(n);
        end
    endtask
    // wait until every expected word has appeared
    task automatic flush(input int max_cycles = 200);
        int n;
        begin
            n = 0;
            in_valid = 0;
            while (q_rd != q_wr && n < max_cycles) begin @(negedge clk); n = n + 1; end
            if (q_rd != q_wr) begin
                fail($sformatf("%0d expected result word(s) never appeared", q_wr - q_rd));
                q_rd = q_wr;
            end
        end
    endtask

    // ---- ADD / SUB / MUL: one word, masked lanes give 0; bcast: lane 0 of a for every PE ----
    task automatic t_alu(input [2:0] o, input logic [DW-1:0] wa, input logic [DW-1:0] wb,
                         input logic [LANES-1:0] mask, input logic bcast);
        logic [DW-1:0] e;
        logic [15:0]   ea, eb;
        begin
            for (int l = 0; l < LANES; l++) begin
                ea = bcast ? wa[15:0] : wa[16*l +: 16];
                eb = wb[16*l +: 16];
                if (!mask[l])          e[16*l +: 16] = 16'h0000;
                else if (o == OP_ADD)  e[16*l +: 16] = ea + eb;
                else if (o == OP_SUB)  e[16*l +: 16] = ea - eb;
                else                   e[16*l +: 16] = narrow(prod(ea, eb));
            end
            expect_word(e);
            drive(o, 1'b0, 1'b0, 1'b0, bcast, '0, mask, wa, wb);
        end
    endtask

    // ---- dot product of n words; mode: data (0 full range, 1 corners, 2 every element 0x8000);
    //      the last word has `last_mask`; bubbles between the words with probability pct ----
    task automatic t_mac(input int n, input int mode, input logic [LANES-1:0] last_mask, input int pct);
        logic [DW-1:0]    wa, wb;
        logic [LANES-1:0] mask;
        logic [DW-1:0]    e;
        begin
            for (int l = 0; l < LANES; l++) m_lane[l] = 0;
            m_total = 0;
            for (int i = 0; i < n; i++) begin
                wa = rword(mode);                                   // drawn in every mode: see the rule at rnd32
                wb = rword(mode);
                if (mode == 2) begin
                    wa = {LANES{16'h8000}};
                    wb = {LANES{16'h8000}};
                end
                mask = (i == n - 1) ? last_mask : {LANES{1'b1}};
                for (int l = 0; l < LANES; l++)
                    if (mask[l]) begin
                        m_lane[l] = m_lane[l] + prod(wa[16*l +: 16], wb[16*l +: 16]);
                        m_total   = m_total + prod(wa[16*l +: 16], wb[16*l +: 16]);
                    end
                if (i == n - 1) begin
                    e = '0;
                    e[15:0] = narrow(m_total);
                    expect_word(e);
                    m_check_acc = 1;
                end
                drive(OP_MAC, (i == 0), (i == n - 1), 1'b0, 1'b0, '0, mask, wa, wb);
                if (i != n - 1) maybe_bubble(pct);
            end
            op = OP_MAC;
            flush(LEVELS + 20);
        end
    endtask
    // a dot product of exactly these two words (directed values)
    task automatic t_mac_word(input logic [DW-1:0] wa, input logic [DW-1:0] wb, input logic [LANES-1:0] mask);
        logic [DW-1:0] e;
        begin
            for (int l = 0; l < LANES; l++) m_lane[l] = 0;
            m_total = 0;
            for (int l = 0; l < LANES; l++)
                if (mask[l]) begin
                    m_lane[l] = prod(wa[16*l +: 16], wb[16*l +: 16]);
                    m_total   = m_total + m_lane[l];
                end
            e = '0;
            e[15:0] = narrow(m_total);
            expect_word(e);
            m_check_acc = 1;
            drive(OP_MAC, 1'b1, 1'b1, 1'b0, 1'b0, '0, mask, wa, wb);
            op = OP_MAC;
            flush(LEVELS + 20);
        end
    endtask

    // ---- matmul: one output word of k steps. A[kk] is the element in lane kk % LANES of the A word loaded at
    //      step kk - kk % LANES (the lanes past K hold garbage); step kk multiplies it with every lane of B word kk ----
    logic [15:0]   mm_a [0:4095];
    task automatic t_matmul_word(input int k, input int mode, input logic [LANES-1:0] mask, input int pct);
        logic [DW-1:0] wa, wb, wg, e;
        longint        acc [0:LANES-1];
        begin
            for (int l = 0; l < LANES; l++) acc[l] = 0;
            for (int kk = 0; kk < k; kk++) begin
                wa = rword(mode);                                       // a new A word; lanes past K are garbage
                wg = rword(0);                                          // (both drawn in every step: see rnd32)
                if (kk % LANES == 0) begin
                    for (int l = 0; l < LANES; l++) mm_a[kk + l] = wa[16*l +: 16];
                end else begin
                    wa = wg;                                            // not a load step: the input must be ignored
                end
                wb = rword(mode);
                for (int l = 0; l < LANES; l++)
                    if (mask[l]) acc[l] = acc[l] + prod(mm_a[kk], wb[16*l +: 16]);
                if (kk == k - 1) begin
                    for (int l = 0; l < LANES; l++) e[16*l +: 16] = mask[l] ? narrow(acc[l]) : 16'h0000;
                    expect_word(e);
                end
                drive(OP_MATMUL, (kk == 0), (kk == k - 1), (kk % LANES == 0), 1'b0, '0, mask, wa, wb);
                if (kk != k - 1) maybe_bubble(pct);
            end
            op = OP_MATMUL;
        end
    endtask

    // ---- transpose gather: one output word = LANES steps; step r takes lane sel of its A word, or 0 when the
    //      source row does not exist (mask all 0) ----
    task automatic t_gather_word(input int nvalid, input logic [SELW-1:0] sel, input int pct);
        logic [DW-1:0] wa, wb, e;
        begin
            e = '0;
            for (int r = 0; r < LANES; r++) begin
                wa = rword(1);
                if (r < nvalid) e[16*r +: 16] = wa[sel * 16 +: 16];
                if (r == LANES - 1) expect_word(e);
                wb = rword(0);
                drive(OP_GATHER, (r == 0), (r == LANES - 1), 1'b0, 1'b0, sel, {LANES{(r < nvalid)}}, wa, wb);
                if (r != LANES - 1) maybe_bubble(pct);
            end
            op = OP_GATHER;
        end
    endtask

    // =========================================================================
    // the tests
    // =========================================================================
    logic [15:0] cv [0:13];
    initial begin
        cv[0] = 16'h8000; cv[1] = 16'h7FFF; cv[2] = 16'h0000; cv[3] = 16'h0001; cv[4] = 16'hFFFF; cv[5] = 16'h8001;
        cv[6] = 16'h4000; cv[7] = 16'hC000; cv[8] = 16'h3FFF; cv[9] = 16'h4001; cv[10] = 16'h0003; cv[11] = 16'hFFFD;
        cv[12] = 16'h2000; cv[13] = 16'hE000;
    end

    task automatic directed_literals();
        logic [DW-1:0] wa, wb, e;
        begin
            // values worked out by hand (not by the reference function), Q1.15 only
            if (FRAC_BITS == 15) begin
                cur = "hand-computed products";
                // 0x0001 * 0x4000 = half an LSB: rounds up to 1, truncates to 0
                wa = '0; wb = '0; e = '0;
                wa[15:0] = 16'h0001; wb[15:0] = 16'h4000; e[15:0] = ROUND_EN ? 16'h0001 : 16'h0000;
                expect_word(e); drive(OP_MUL, 0, 0, 0, 0, '0, {LANES{1'b1}}, wa, wb); flush();
                // -1 LSB * 0.5 = minus half an LSB: rounds up to 0, truncates (floor) to -1
                wa[15:0] = 16'hFFFF; wb[15:0] = 16'h4000; e[15:0] = ROUND_EN ? 16'h0000 : 16'hFFFF;
                expect_word(e); drive(OP_MUL, 0, 0, 0, 0, '0, {LANES{1'b1}}, wa, wb); flush();
                // 1.5 LSB -> 2 (round) / 1 (truncate);  -1.5 LSB -> -1 (round half up) / -2 (floor)
                wa[15:0] = 16'h0003; wb[15:0] = 16'h4000; e[15:0] = ROUND_EN ? 16'h0002 : 16'h0001;
                expect_word(e); drive(OP_MUL, 0, 0, 0, 0, '0, {LANES{1'b1}}, wa, wb); flush();
                wa[15:0] = 16'hFFFD; wb[15:0] = 16'h4000; e[15:0] = ROUND_EN ? 16'hFFFF : 16'hFFFE;
                expect_word(e); drive(OP_MUL, 0, 0, 0, 0, '0, {LANES{1'b1}}, wa, wb); flush();
                // (-1.0) * (-1.0) = +1.0 does not fit Q1.15: wraps to 0x8000 (no saturation)
                wa[15:0] = 16'h8000; wb[15:0] = 16'h8000; e[15:0] = 16'h8000;
                expect_word(e); drive(OP_MUL, 0, 0, 0, 0, '0, {LANES{1'b1}}, wa, wb); flush();
                // 0.5 * 0.5 = 0.25
                wa[15:0] = 16'h4000; wb[15:0] = 16'h4000; e[15:0] = 16'h2000;
                expect_word(e); drive(OP_MUL, 0, 0, 0, 0, '0, {LANES{1'b1}}, wa, wb); flush();
                // dot product, rounded ONCE after the sum: two quarter LSBs make a half -> 1 (per-product rounding gives 0)
                if (LANES >= 2) begin
                    cur = "hand-computed dot products";
                    wa = '0; wb = '0;
                    wa[15:0] = 16'h0001; wb[15:0] = 16'h2000; wa[31:16] = 16'h0001; wb[31:16] = 16'h2000;
                    e = '0; e[15:0] = ROUND_EN ? 16'h0001 : 16'h0000;
                    expect_word(e); drive(OP_MAC, 1, 1, 0, 0, '0, {LANES{1'b1}}, wa, wb); op = OP_MAC; flush();
                    // -0.25 LSB twice = -0.5 LSB -> 0 (round half up) / -1 (floor)
                    wa[15:0] = 16'hFFFF; wa[31:16] = 16'hFFFF;
                    e = '0; e[15:0] = ROUND_EN ? 16'h0000 : 16'hFFFF;
                    expect_word(e); drive(OP_MAC, 1, 1, 0, 0, '0, {LANES{1'b1}}, wa, wb); op = OP_MAC; flush();
                    // every lane 0.5 * 0.5: LANES * 0.25, wraps once the sum reaches 1.0 (4 lanes or more)
                    wa = {LANES{16'h4000}}; wb = {LANES{16'h4000}};
                    e = '0; e[15:0] = (LANES * 16'h2000);
                    expect_word(e); drive(OP_MAC, 1, 1, 0, 0, '0, {LANES{1'b1}}, wa, wb); op = OP_MAC; flush();
                end
            end
            // integers (FRAC_BITS = 0): the product keeps its low 16 bits, nothing is rounded
            if (FRAC_BITS == 0) begin
                cur = "hand-computed integer products";
                wa = '0; wb = '0; e = '0;
                wa[15:0] = 16'd300; wb[15:0] = 16'd300; e[15:0] = 16'h5F90;          // 90000 = 0x15F90
                expect_word(e); drive(OP_MUL, 0, 0, 0, 0, '0, {LANES{1'b1}}, wa, wb); flush();
                wa[15:0] = 16'hFFFF; wb[15:0] = 16'd7; e[15:0] = 16'hFFF9;           // -7
                expect_word(e); drive(OP_MUL, 0, 0, 0, 0, '0, {LANES{1'b1}}, wa, wb); flush();
            end
            // wrap-around of ADD / SUB, independent lanes (the carry of one lane must not reach the next)
            cur = "hand-computed ADD / SUB";
            wa = {LANES{16'hFFFF}}; wb = {LANES{16'h0001}}; e = '0;
            expect_word(e); drive(OP_ADD, 0, 0, 0, 0, '0, {LANES{1'b1}}, wa, wb); flush();
            wa = {LANES{16'h7FFF}}; wb = {LANES{16'h0001}}; e = {LANES{16'h8000}};
            expect_word(e); drive(OP_ADD, 0, 0, 0, 0, '0, {LANES{1'b1}}, wa, wb); flush();
            wa = {LANES{16'h8000}}; wb = {LANES{16'h8000}}; e = '0;
            expect_word(e); drive(OP_ADD, 0, 0, 0, 0, '0, {LANES{1'b1}}, wa, wb); flush();
            wa = {LANES{16'h0000}}; wb = {LANES{16'h0001}}; e = {LANES{16'hFFFF}};      // borrow must not leave the lane
            expect_word(e); drive(OP_SUB, 0, 0, 0, 0, '0, {LANES{1'b1}}, wa, wb); flush();
            wa = {LANES{16'h8000}}; wb = {LANES{16'h0001}}; e = {LANES{16'h7FFF}};
            expect_word(e); drive(OP_SUB, 0, 0, 0, 0, '0, {LANES{1'b1}}, wa, wb); flush();
            wa = {LANES{16'h0000}}; wb = {LANES{16'h8000}}; e = {LANES{16'h8000}};      // 0 - (-32768) wraps
            expect_word(e); drive(OP_SUB, 0, 0, 0, 0, '0, {LANES{1'b1}}, wa, wb); flush();
        end
    endtask

    task automatic run_all(input int seed);
        logic [DW-1:0]    wa, wb;
        logic [LANES-1:0] mask;
        int               k, n;
        begin
            rng = 32'h2468_ACE1 ^ (seed * 32'd2654435761);
            if (rng == 0) rng = 32'h1;
            $display("\n==== %0s: LANES=%0d FRAC_BITS=%0d ROUND_EN=%0d ACC_W=%0d ====", NAME, LANES, FRAC_BITS, ROUND_EN, ACC_W);

            // reset: nothing valid afterwards
            cur = "reset";
            rst_n = 0; in_valid = 0;
            repeat (4) @(negedge clk);
            rst_n = 1;
            bubble(8, 1'b0);                 // garbage with in_valid = 0 right after reset: no output may appear
            flush();

            directed_literals();

            // ---- every pair of corner values through ADD, SUB, MUL (reference function), spread over the lanes ----
            cur = "corner pairs ADD / SUB / MUL";
            for (int o = 0; o < 3; o++)
                for (int i = 0; i < 14; i++) begin
                    for (int l = 0; l < LANES; l++) begin
                        wa[16*l +: 16] = cv[i];
                        wb[16*l +: 16] = cv[(i + l) % 14];
                    end
                    t_alu((o == 0) ? OP_ADD : (o == 1) ? OP_SUB : OP_MUL, wa, wb, {LANES{1'b1}}, 1'b0);
                    // and the same pairs swapped, back to back (no idle cycle)
                    t_alu((o == 0) ? OP_ADD : (o == 1) ? OP_SUB : OP_MUL, wb, wa, {LANES{1'b1}}, 1'b0);
                end
            flush();

            // ---- random words, random masks, back to back and with bubbles; the operation changes every cycle ----
            cur = "random ADD / SUB / MUL words";
            for (int i = 0; i < 400; i++) begin
                mask = rnd32();
                if (i % 3 == 0) mask = {LANES{1'b1}};
                k = rnd_range(0, 2);
                wa = rword(i[0]);                 // one random call per statement: the order is the same in every simulator
                wb = rword(i[1]);
                t_alu((k == 0) ? OP_ADD : (k == 1) ? OP_SUB : OP_MUL, wa, wb, mask, 1'b0);
                maybe_bubble(25);
            end
            flush();

            // ---- scalar operand: lane 0 of a for every PE, garbage in the other lanes of a ----
            cur = "MUL with a scalar a (broadcast)";
            for (int i = 0; i < 60; i++) begin
                wa = rword(0);
                wa[15:0] = cv[i % 14];
                wb = rword(1);
                t_alu(OP_MUL, wa, wb, {LANES{1'b1}}, 1'b1);
            end
            flush();

            // ---- dot products ----
            cur = "dot product, one word";
            for (int i = 0; i < 14; i++) begin
                for (int l = 0; l < LANES; l++) begin
                    wa[16*l +: 16] = cv[i];
                    wb[16*l +: 16] = cv[(i + 3 * l) % 14];
                end
                t_mac_word(wa, wb, {LANES{1'b1}});
            end
            cur = "dot product, one word, one valid lane each";
            for (int l = 0; l < LANES; l++) begin
                wa = rword(1);
                wb = rword(1);
                t_mac_word(wa, wb, ({{(LANES-1){1'b0}}, 1'b1} << l));
            end
            cur = "dot product, all lanes masked";
            wa = rword(0);
            wb = rword(0);
            t_mac_word(wa, wb, '0);
            cur = "dot products of 2..40 words, bubbles, masked last word";
            for (int i = 0; i < 60; i++) begin
                n    = rnd_range(2, 40);
                mask = rnd32();
                if (mask == 0) mask = 1;
                t_mac(n, i % 2, (i % 4 == 0) ? {LANES{1'b1}} : mask, (i % 3 == 0) ? 0 : 30);
            end
            cur = "dot product, full-scale products (0x8000 * 0x8000 everywhere)";
            t_mac(64, 2, {LANES{1'b1}}, 0);
            t_mac(1000, 2, {LANES{1'b1}}, 5);
            if (LONG_RUN) begin
                // LANES * n * 2^30 reaches 2^47 after n = 2^17 / LANES words: the 48-bit sum wraps.
                // Only bits [FRAC_BITS+15 : FRAC_BITS] reach the result, so it still is the true sum modulo 2^16.
                cur = "dot product long enough to wrap the 48-bit accumulators";
                n = (131072 / LANES) + 3;
                t_mac(n, 2, {LANES{1'b1}}, 0);
                $display("     %0s: %0d words of full-scale products, total %0d = 0x%016h (does not fit 48 bits signed)",
                         NAME, n, m_total, m_total);
            end

            // ---- matmul words ----
            cur = "matmul words, K = 1 ...";
            for (int kk = 1; kk <= 3 * LANES + 2; kk++) begin
                t_matmul_word(kk, kk % 2, {LANES{1'b1}}, 0);
            end
            flush();
            cur = "matmul words back to back, masks, bubbles";
            for (int i = 0; i < 80; i++) begin
                k    = rnd_range(1, 2 * LANES + 3);
                mask = rnd32();
                t_matmul_word(k, i % 2, (i % 3 == 0) ? {LANES{1'b1}} : mask, (i % 4 == 0) ? 20 : 0);
            end
            flush();
            cur = "matmul, K = 1 words back to back";
            for (int i = 0; i < 20; i++) t_matmul_word(1, 1, {LANES{1'b1}}, 0);
            flush();
            cur = "matmul, long accumulation (K = 1500)";
            t_matmul_word(1500, 1, {LANES{1'b1}}, 0);
            flush();

            // ---- transpose gather ----
            cur = "gather words";
            for (int i = 0; i < 60; i++)
            begin
                n = rnd_range(1, LANES);
                if (i % 5 == 0) n = LANES;
                t_gather_word(n, i % LANES, (i % 3 == 0) ? 25 : 0);
            end
            flush();

            // ---- a dot product right after a matmul word and after a gather word (the accumulators restart) ----
            cur = "dot product after a matmul / gather word";
            t_matmul_word(LANES + 1, 0, {LANES{1'b1}}, 0);
            flush();
            t_mac(5, 1, {LANES{1'b1}}, 0);
            t_gather_word(LANES, 0, 0);
            flush();
            t_mac(3, 1, {LANES{1'b1}}, 0);
            wa = rword(0);
            wb = rword(0);
            t_alu(OP_ADD, wa, wb, {LANES{1'b1}}, 1'b0);
            flush();

            // nothing may come out any more
            cur = "idle at the end";
            bubble(20, 1'b0);
            flush();
            $display("---- %0s: %0d checks, %0d result words, %0d errors", NAME, checks, n_out, errors);
        end
    endtask
endmodule

module dpu_corner_tb;
    logic clk = 0;
    always #5 clk = ~clk;

    dpu_unit #(.LANES(16), .FRAC_BITS(15), .ROUND_EN(1), .LONG_RUN(1), .NAME("16 PEs Q1.15 round"))    u0 (.clk(clk));
    dpu_unit #(.LANES(16), .FRAC_BITS(15), .ROUND_EN(0),               .NAME("16 PEs Q1.15 truncate")) u1 (.clk(clk));
    dpu_unit #(.LANES(4),  .FRAC_BITS(8),  .ROUND_EN(1),               .NAME("4 PEs Q8.8 round"))      u2 (.clk(clk));
    dpu_unit #(.LANES(16), .FRAC_BITS(0),  .ROUND_EN(1),               .NAME("16 PEs integers"))       u3 (.clk(clk));
    dpu_unit #(.LANES(2),  .FRAC_BITS(1),  .ROUND_EN(1),               .NAME("2 PEs Q15.1 round"))     u4 (.clk(clk));
    dpu_unit #(.LANES(1),  .FRAC_BITS(15), .ROUND_EN(1),               .NAME("1 PE Q1.15 round"))      u5 (.clk(clk));

    int seed = 1;
    int total;
    initial begin
        if ($value$plusargs("seed=%d", seed)) $display("seed = %0d", seed);
        u0.run_all(seed);
        u1.run_all(seed);
        u2.run_all(seed);
        u3.run_all(seed);
        u4.run_all(seed);
        u5.run_all(seed);
        total = u0.errors + u1.errors + u2.errors + u3.errors + u4.errors + u5.errors;
        $display("");
        $display("================ DPU corner-case testbench: summary ================");
        $display("  %-26s %0d checks, %0d errors, random generator at the end %08h", "16 PEs Q1.15 round",    u0.checks, u0.errors, u0.rng);
        $display("  %-26s %0d checks, %0d errors, random generator at the end %08h", "16 PEs Q1.15 truncate", u1.checks, u1.errors, u1.rng);
        $display("  %-26s %0d checks, %0d errors, random generator at the end %08h", "4 PEs Q8.8 round",      u2.checks, u2.errors, u2.rng);
        $display("  %-26s %0d checks, %0d errors, random generator at the end %08h", "16 PEs integers",       u3.checks, u3.errors, u3.rng);
        $display("  %-26s %0d checks, %0d errors, random generator at the end %08h", "2 PEs Q15.1 round",     u4.checks, u4.errors, u4.rng);
        $display("  %-26s %0d checks, %0d errors, random generator at the end %08h", "1 PE Q1.15 round",      u5.checks, u5.errors, u5.rng);
        if (total == 0) $display("*** TEST PASSED: 6 DPU configurations ***");
        else            $display("*** TEST FAILED: %0d errors ***", total);
        $finish;
    end

    initial begin
        #400_000_000;
        $display("*** GLOBAL TIMEOUT ***");
        $finish;
    end
endmodule
