`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// decoder_jump_tb: cycle-accurate test of JUMP / JUMP-with-wait and the PS trigger (GO).
//
// Only the decoder is under test; the AGU and DFU are not present. The programs use SET_DDR_LO (a harmless
// instruction that shows up as one cfg_we pulse carrying its 16-bit value, so the order of the executed
// instructions is visible) and JUMP. The environment is driven per clock cycle:
//   go / any_busy / dma_error  : stimulus schedule, one value per clock edge
//   expected table             : for every cycle after the START edge: state, pc, done, go_pend
//
// Cycle numbering: edge E0 is the edge that samples start = 1. "cK" is the state observed just after edge EK
// (so c0 is the first cycle of the program). A stimulus value scheduled at index K is presented to edge EK.
//
// Decoder timing used in the tables (see rtl/decoder.sv):
//   every instruction takes S_FETCH + S_EXEC (2 cycles); pc moves on the S_EXEC edge
//   JUMP (no wait)   : S_EXEC edge sets pc = target, next state S_FETCH
//   JUMP (wait)      : S_EXEC edge goes to S_SYNC; the next edge raises done if drained and no GO is pending;
//                      a GO write clears done on its own edge and sets go_pend; the edge after, S_SYNC consumes
//                      go_pend (if drained) and jumps
//   last instruction : S_DRAIN, then S_IDLE with done = 1
//
// Run:  iverilog -g2012 -o decoder_jump_tb.vvp rtl/decoder.sv sim/decoder_jump_tb.sv && vvp decoder_jump_tb.vvp
//////////////////////////////////////////////////////////////////////////////////
module decoder_jump_tb;

    localparam int CNT_W = 10;

    // decoder states (rtl/decoder.sv)
    localparam [2:0] S_IDLE = 3'd0, S_FETCH = 3'd1, S_EXEC = 3'd2, S_DRAIN = 3'd5, S_SYNC = 3'd7;
    localparam [4:0] OP_SET_DDR_LO = 5'b10001, OP_JUMP = 5'b11110;
    localparam [2:0] ERR_DMA = 3'd3, ERR_OVERRUN = 3'd5;

    // ---------------- clock and DUT ----------------
    logic clk = 0;
    always #5 clk = ~clk;

    logic                rst_n = 0;
    logic                start = 0, go = 0, clr_err = 0;
    logic [CNT_W-1:0]    inst_count = 0;
    logic                any_pending = 0, any_busy = 0, dma_error = 0;

    logic [31:0] rom [0:31];
    wire  [4:0]  instr_addr;
    wire  [31:0] instr_data = rom[instr_addr];

    wire                busy, done, error;
    wire [2:0]          err_code;
    wire [CNT_W-1:0]    pc_out;
    wire                cfg_we;
    wire [15:0]         cfg_value;

    decoder dut (
        .clk (clk), .rst_n (rst_n),
        .start (start), .go (go), .clr_err (clr_err), .inst_count (inst_count),
        .busy (busy), .done (done), .error (error), .err_code (err_code), .pc_out (pc_out),
        .instr_addr (instr_addr), .instr_data (instr_data),
        .cfg_we (cfg_we), .cfg_desc (), .cfg_field (), .cfg_value (cfg_value), .cfg_dpool (),
        .cfg_rows (), .cfg_cols (), .cfg_busy (1'b0),
        .issue_req (), .issue_kind (), .issue_desc_a (), .issue_desc_b (), .issue_pool (),
        .issue_ack (1'b0), .issue_fail (1'b0), .issue_fail_code (3'd0), .wait_desc (),
        .comp_req (), .comp_op (), .comp_mat (), .comp_sa (), .comp_dst (), .comp_a (), .comp_b (),
        .comp_ack (1'b0), .comp_fail (1'b0), .comp_fail_code (3'd0),
        .any_pending (any_pending), .any_busy (any_busy),
        .wait_ready (1'b0), .wait_pending (1'b0), .wait_busy (1'b0), .dma_error (dma_error)
    );

    // ---------------- instruction builders ----------------
    function automatic [31:0] f_set(input [15:0] v);
        f_set = {OP_SET_DDR_LO, 5'd0, 6'b0, v};
    endfunction
    function automatic [31:0] f_jump(input [9:0] target, input w);
        f_jump = {OP_JUMP, w, 16'b0, target};
    endfunction

    // ---------------- per-test description ----------------
    int  e_state [0:63];
    int  e_pc    [0:63];
    int  e_done  [0:63];
    int  e_gp    [0:63];
    int  ne;                                  // number of expected cycles
    int  s_go    [0:63];                      // stimulus per edge
    int  s_busy  [0:63];
    int  s_derr  [0:63];
    int  e_log   [0:15];                      // expected executed SET values, in order
    int  n_elog;
    int  e_err;                               // expected err_code at the end (0 = no error)
    int  g_log   [0:15];
    int  n_glog;
    int  errors = 0;
    int  ntests = 0;

    function [39:0] sname(input [2:0] s);
        case (s)
            S_IDLE:  sname = "IDLE ";
            S_FETCH: sname = "FETCH";
            S_EXEC:  sname = "EXEC ";
            S_DRAIN: sname = "DRAIN";
            S_SYNC:  sname = "SYNC ";
            default: sname = "?????";
        endcase
    endfunction

    task automatic fail(input [8*120-1:0] msg);
        begin
            errors = errors + 1;
            $display("    ERROR: %0s", msg);
        end
    endtask

    // expected state of the next cycle: state, pc, done, go_pend
    task automatic E(input [2:0] st, input int pc, input int dn, input int gp);
        begin
            e_state[ne] = st; e_pc[ne] = pc; e_done[ne] = dn; e_gp[ne] = gp;
            ne = ne + 1;
        end
    endtask

    task automatic L(input int v);              // an expected executed SET value
        begin e_log[n_elog] = v; n_elog = n_elog + 1; end
    endtask

    task automatic begin_test(input [8*120-1:0] name);
        begin
            ntests = ntests + 1;
            $display("\n==== test %0d: %0s ====", ntests, name);
            ne = 0; n_elog = 0; n_glog = 0; e_err = 0;
            for (int i = 0; i < 64; i++) begin s_go[i] = 0; s_busy[i] = 0; s_derr[i] = 0; end
            for (int i = 0; i < 32; i++) rom[i] = 32'hF800_0000;   // illegal opcode: never executed in a good test
        end
    endtask

    // one clock: the inputs set before this call are sampled by the coming edge; observe 1 ns after it
    task automatic tick();
        begin @(posedge clk); #1; end
    endtask

    task automatic run_test(input int icount);
        begin
            // reset
            rst_n = 0; start = 0; go = 0; any_busy = 0; any_pending = 0; dma_error = 0;
            tick(); tick(); tick();
            rst_n = 1;
            inst_count = icount;
            $display("   cycle  state  pc  done go_pend busy | stimulus: go any_busy dma_error | expected");
            for (int k = 0; k < ne; k++) begin
                start     = (k == 0);
                go        = s_go[k];
                any_busy  = s_busy[k];
                dma_error = s_derr[k];
                tick();
                start = 0;

                // trace (stimulus shown is what the edge Ek just sampled)
                $display("   c%-4d %0s %3d   %0b     %0b       %0b   |            %0b     %0b        %0b      | %0s pc=%0d done=%0d gp=%0d",
                         k, sname(dut.state), pc_out, done, dut.go_pend, busy, s_go[k], s_busy[k], s_derr[k],
                         sname(e_state[k]), e_pc[k], e_done[k], e_gp[k]);

                if (dut.state !== e_state[k] || pc_out !== e_pc[k] || done !== e_done[k] || dut.go_pend !== e_gp[k]) begin
                    fail("differs from the expected table in the cycle above (state / pc / done / go_pend)");
                    $display("    cycle c%0d: got %0s pc=%0d done=%0b go_pend=%0b, expected %0s pc=%0d done=%0d go_pend=%0d",
                             k, sname(dut.state), pc_out, done, dut.go_pend,
                             sname(e_state[k]), e_pc[k], e_done[k], e_gp[k]);
                end
                if (busy !== (dut.state != S_IDLE)) fail("busy does not match (state != IDLE)");
                if (cfg_we) begin
                    g_log[n_glog] = cfg_value; n_glog = n_glog + 1;
                end
            end
            go = 0; any_busy = 0; dma_error = 0;

            // executed instructions, in order
            if (n_glog !== n_elog) begin
                fail("number of executed SET instructions differs");
                $display("    executed %0d, expected %0d", n_glog, n_elog);
            end else begin
                for (int i = 0; i < n_elog; i++)
                    if (g_log[i] !== e_log[i]) begin
                        fail("executed instruction order differs");
                        $display("    executed #%0d = %0d, expected %0d", i, g_log[i], e_log[i]);
                    end
            end
            // error status at the end
            if (e_err == 0) begin
                if (error !== 1'b0) fail("unexpected ERROR");
            end else begin
                if (error !== 1'b1)            fail("expected ERROR was not raised");
                else if (err_code !== e_err[2:0]) begin
                    fail("wrong err_code");
                    $display("    err_code = %0d, expected %0d", err_code, e_err);
                end
            end
            $display("   executed SET values:%s", "");
            for (int i = 0; i < n_glog; i++) $display("      [%0d] %0d", i, g_log[i]);
            repeat (2) tick();
        end
    endtask

    // ========================================================================
    initial begin
        for (int i = 0; i < 32; i++) rom[i] = 32'hF800_0000;

        // ---- A: plain forward jump skips two instructions ----
        begin_test("A  JUMP (no wait) forward: [0]SET1 [1]JUMP 3 [2]SET2(skipped) [3]SET3");
        rom[0] = f_set(1); rom[1] = f_jump(3, 0); rom[2] = f_set(2); rom[3] = f_set(3);
        E(S_FETCH,0,0,0); E(S_EXEC,0,0,0);       // c0 c1   SET 1
        E(S_FETCH,1,0,0); E(S_EXEC,1,0,0);       // c2 c3   JUMP: pc = 3 on the EXEC edge
        E(S_FETCH,3,0,0); E(S_EXEC,3,0,0);       // c4 c5   SET 3
        E(S_DRAIN,4,0,0); E(S_IDLE,4,1,0);       // c6 c7   last instruction: drain, then done
        L(1); L(3);
        run_test(4);

        // ---- B: two jumps in a row ----
        begin_test("B  back-to-back JUMPs: [0]JUMP 2 [1]SET9 [2]JUMP 4 [3]SET8 [4]SET1");
        rom[0] = f_jump(2, 0); rom[1] = f_set(9); rom[2] = f_jump(4, 0); rom[3] = f_set(8); rom[4] = f_set(1);
        E(S_FETCH,0,0,0); E(S_EXEC,0,0,0);
        E(S_FETCH,2,0,0); E(S_EXEC,2,0,0);
        E(S_FETCH,4,0,0); E(S_EXEC,4,0,0);
        E(S_DRAIN,5,0,0); E(S_IDLE,5,1,0);
        L(1);
        run_test(5);

        // ---- C: JUMP with wait, GO from the PS at edge 8 ----
        begin_test("C  JUMP 0,wait: DONE raised after the drain, GO at E8 clears DONE the same edge, then jump");
        rom[0] = f_set(1); rom[1] = f_jump(0, 1);
        s_go[8] = 1;
        E(S_FETCH,0,0,0); E(S_EXEC,0,0,0);       // c0 c1   SET 1
        E(S_FETCH,1,0,0); E(S_EXEC,1,0,0);       // c2 c3   JUMP (wait)
        E(S_SYNC,1,0,0);                         // c4      waiting, nothing raised yet
        E(S_SYNC,1,1,0); E(S_SYNC,1,1,0); E(S_SYNC,1,1,0);   // c5..c7  DONE up, busy stays 1
        E(S_SYNC,1,0,1);                         // c8      GO sampled: DONE cleared on this very edge, go_pend set
        E(S_FETCH,0,0,0);                        // c9      trigger consumed, pc = target
        E(S_EXEC,0,0,0); E(S_FETCH,1,0,0); E(S_EXEC,1,0,0);  // c10..c12  SET 1 again, JUMP
        E(S_SYNC,1,0,0); E(S_SYNC,1,1,0);        // c13 c14   waiting again, DONE up again
        L(1); L(1);
        run_test(2);

        // ---- D: not drained: DONE only after any_busy falls; late GO ----
        begin_test("D  wait not drained: any_busy high until E9 holds DONE back; GO at E14");
        rom[0] = f_set(1); rom[1] = f_jump(0, 1);
        for (int i = 0; i <= 9; i++) s_busy[i] = 1;
        s_go[14] = 1;
        E(S_FETCH,0,0,0); E(S_EXEC,0,0,0); E(S_FETCH,1,0,0); E(S_EXEC,1,0,0);   // c0..c3
        E(S_SYNC,1,0,0);                                                         // c4
        E(S_SYNC,1,0,0); E(S_SYNC,1,0,0); E(S_SYNC,1,0,0); E(S_SYNC,1,0,0); E(S_SYNC,1,0,0);  // c5..c9  busy: no DONE
        E(S_SYNC,1,1,0);                                                         // c10     first edge with any_busy = 0
        E(S_SYNC,1,1,0); E(S_SYNC,1,1,0); E(S_SYNC,1,1,0);                       // c11..c13
        E(S_SYNC,1,0,1);                                                         // c14     GO
        E(S_FETCH,0,0,0);                                                        // c15
        L(1);
        run_test(2);

        // ---- E: GO while not drained: remembered, the jump comes as soon as drained, DONE never rises ----
        begin_test("E  GO at E7 while any_busy: remembered; at E10 (drained) the jump happens, no DONE");
        rom[0] = f_set(1); rom[1] = f_jump(0, 1);
        for (int i = 0; i <= 9; i++) s_busy[i] = 1;
        s_go[7] = 1;
        E(S_FETCH,0,0,0); E(S_EXEC,0,0,0); E(S_FETCH,1,0,0); E(S_EXEC,1,0,0);   // c0..c3
        E(S_SYNC,1,0,0); E(S_SYNC,1,0,0); E(S_SYNC,1,0,0);                       // c4..c6
        E(S_SYNC,1,0,1); E(S_SYNC,1,0,1); E(S_SYNC,1,0,1);                       // c7..c9  go_pend held while busy
        E(S_FETCH,0,0,0);                                                        // c10     drained: consumed, no DONE
        E(S_EXEC,0,0,0); E(S_FETCH,1,0,0); E(S_EXEC,1,0,0);                      // c11..c13
        E(S_SYNC,1,0,0); E(S_SYNC,1,1,0);                                        // c14 c15 second round: DONE up
        L(1); L(1);
        run_test(2);

        // ---- F: early GO, before the program reaches the wait ----
        begin_test("F  early GO at E2 is remembered: the wait passes at once, DONE never raised for that round");
        rom[0] = f_set(1); rom[1] = f_jump(0, 1);
        s_go[2] = 1;
        E(S_FETCH,0,0,0); E(S_EXEC,0,0,0);       // c0 c1
        E(S_FETCH,1,0,1); E(S_EXEC,1,0,1);       // c2 c3   go_pend set, program keeps running
        E(S_SYNC,1,0,1);                         // c4      reaches the wait with the trigger pending
        E(S_FETCH,0,0,0);                        // c5      consumed at once, no DONE
        E(S_EXEC,0,0,0); E(S_FETCH,1,0,0); E(S_EXEC,1,0,0);   // c6..c8  second round
        E(S_SYNC,1,0,0); E(S_SYNC,1,1,0);        // c9 c10  now it waits: DONE up
        L(1); L(1);
        run_test(2);

        // ---- G: GO on the very edge that would raise DONE ----
        begin_test("G  GO at E5 (the edge that raises DONE): GO wins, DONE is never visible");
        rom[0] = f_set(1); rom[1] = f_jump(0, 1);
        s_go[5] = 1;
        E(S_FETCH,0,0,0); E(S_EXEC,0,0,0); E(S_FETCH,1,0,0); E(S_EXEC,1,0,0);   // c0..c3
        E(S_SYNC,1,0,0);                         // c4
        E(S_SYNC,1,0,1);                         // c5      DONE not raised, trigger pending
        E(S_FETCH,0,0,0);                        // c6      consumed
        E(S_EXEC,0,0,0); E(S_FETCH,1,0,0); E(S_EXEC,1,0,0);   // c7..c9
        E(S_SYNC,1,0,0); E(S_SYNC,1,1,0);        // c10 c11
        L(1); L(1);
        run_test(2);

        // ---- H: second GO on the consume edge counts as a new trigger ----
        begin_test("H  GO at E8 and E9 (E9 is the consume edge): the second GO is kept, the next wait passes");
        rom[0] = f_set(1); rom[1] = f_jump(0, 1);
        s_go[8] = 1; s_go[9] = 1;
        E(S_FETCH,0,0,0); E(S_EXEC,0,0,0); E(S_FETCH,1,0,0); E(S_EXEC,1,0,0);   // c0..c3
        E(S_SYNC,1,0,0);                                                         // c4
        E(S_SYNC,1,1,0); E(S_SYNC,1,1,0); E(S_SYNC,1,1,0);                       // c5..c7
        E(S_SYNC,1,0,1);                                                         // c8     first GO
        E(S_FETCH,0,0,1);                                                        // c9     consumed, second GO set it again
        E(S_EXEC,0,0,1); E(S_FETCH,1,0,1); E(S_EXEC,1,0,1);                      // c10..c12
        E(S_SYNC,1,0,1);                                                         // c13    reaches the wait with the trigger pending
        E(S_FETCH,0,0,0);                                                        // c14    passes at once, no DONE
        E(S_EXEC,0,0,0); E(S_FETCH,1,0,0); E(S_EXEC,1,0,0);                      // c15..c17
        E(S_SYNC,1,0,0); E(S_SYNC,1,1,0);                                        // c18 c19
        L(1); L(1); L(1);
        run_test(2);

        // ---- I: GO while idle is ignored ----
        begin_test("I  GO while idle (after the program ended) is ignored; DONE stays");
        rom[0] = f_set(1);
        s_go[4] = 1; s_go[5] = 1;
        E(S_FETCH,0,0,0); E(S_EXEC,0,0,0);       // c0 c1
        E(S_DRAIN,1,0,0); E(S_IDLE,1,1,0);       // c2 c3
        E(S_IDLE,1,1,0); E(S_IDLE,1,1,0);        // c4 c5   GO written: nothing remembered, DONE not cleared
        L(1);
        run_test(1);

        // ---- J: target = last instruction ----
        begin_test("J  JUMP to the last instruction: [0]JUMP 1 [1]SET7");
        rom[0] = f_jump(1, 0); rom[1] = f_set(7);
        E(S_FETCH,0,0,0); E(S_EXEC,0,0,0);
        E(S_FETCH,1,0,0); E(S_EXEC,1,0,0);
        E(S_DRAIN,2,0,0); E(S_IDLE,2,1,0);
        L(7);
        run_test(2);

        // ---- K: target beyond the program ----
        begin_test("K  JUMP 7 in a 1-instruction program: ERR_OVERRUN on the EXEC edge, no jump");
        rom[0] = f_jump(7, 0);
        E(S_FETCH,0,0,0); E(S_EXEC,0,0,0);       // c0 c1
        E(S_IDLE,0,0,0); E(S_IDLE,0,0,0);        // c2 c3   stopped, DONE not raised
        e_err = ERR_OVERRUN;
        run_test(1);

        begin_test("L  JUMP 2 in a 2-instruction program (target == inst_count): ERR_OVERRUN");
        rom[0] = f_set(1); rom[1] = f_jump(2, 0);
        E(S_FETCH,0,0,0); E(S_EXEC,0,0,0); E(S_FETCH,1,0,0); E(S_EXEC,1,0,0);
        E(S_IDLE,1,0,0);
        L(1);
        e_err = ERR_OVERRUN;
        run_test(2);

        begin_test("M  JUMP 1,wait in a 1-instruction program: ERR_OVERRUN (the wait bit does not change the check)");
        rom[0] = f_jump(1, 1);
        E(S_FETCH,0,0,0); E(S_EXEC,0,0,0); E(S_IDLE,0,0,0);
        e_err = ERR_OVERRUN;
        run_test(1);

        // ---- N: error while waiting with a pending GO ----
        begin_test("N  DMA error at E9 while waiting with a pending GO: stops, go_pend cleared one cycle later");
        rom[0] = f_set(1); rom[1] = f_jump(0, 1);
        for (int i = 0; i <= 14; i++) s_busy[i] = 1;     // never drained: the wait cannot pass
        s_go[6] = 1; s_derr[9] = 1;
        E(S_FETCH,0,0,0); E(S_EXEC,0,0,0); E(S_FETCH,1,0,0); E(S_EXEC,1,0,0);   // c0..c3
        E(S_SYNC,1,0,0); E(S_SYNC,1,0,0);                                        // c4 c5
        E(S_SYNC,1,0,1); E(S_SYNC,1,0,1); E(S_SYNC,1,0,1);                       // c6..c8  GO pending
        E(S_IDLE,1,0,1);                                                         // c9      error: stopped (flag still set)
        E(S_IDLE,1,0,0);                                                         // c10     idle clears the flag
        L(1);
        e_err = ERR_DMA;
        run_test(2);

        $display("\n==========================================");
        if (errors == 0) $display("PASS: %0d tests, no errors", ntests);
        else             $display("FAIL: %0d tests, %0d errors", ntests, errors);
        $display("==========================================");
        $finish;
    end

    // safety net
    initial begin
        #200000;
        $display("TIMEOUT");
        $finish;
    end

endmodule
