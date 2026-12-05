`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// decoder_tb: self-checking testbench of rtl/decoder.sv alone.
//
// The instruction memory is modelled like the block RAM (instr_data one cycle after instr_addr). The AGU and the
// DFU are replaced by small responders that accept or reject a request after a chosen number of cycles. Inputs
// are changed on the falling edge; monitors sample on the rising edge.
//
// Run (Vivado simulator, from an empty folder):
//   xvlog -sv <repo>/rtl/decoder.sv <repo>/sim/decoder_tb.sv
//   xelab decoder_tb -s decoder_tb
//   xsim decoder_tb -R
// or in the Vivado GUI: add both files to the simulation sources and set decoder_tb as the top.
//////////////////////////////////////////////////////////////////////////////////
module decoder_tb;

    localparam int INSTR_COUNT = 512;
    localparam int PC_W = 9, CNT_W = 10;

    localparam [4:0] VADD = 5'b00000, VSUB = 5'b00001, MADD = 5'b00010, MSUB = 5'b00011, MMUL = 5'b00100,
                     VMUL = 5'b00101, VDOT = 5'b00110, MTRANS = 5'b00111,
                     SET_DDR_HI = 5'b10000, SET_DDR_LO = 5'b10001, SET_LBASE = 5'b10010, SET_STRIDE = 5'b10011,
                     SET_SHAPE = 5'b10100, VLOAD = 5'b11000, VLOAD_PAIR = 5'b11001, VSTORE = 5'b11010,
                     WAIT = 5'b11101, JUMP = 5'b11110;

    localparam [2:0] ERR_NONE = 0, ERR_OPCODE = 1, ERR_DESC = 2, ERR_DMA = 3, ERR_BOUNDS = 4, ERR_COUNT = 5;

    // ---------------------------------------------------------------- clock and DUT
    logic clk = 0;
    always #10 clk = ~clk;                       // 50 MHz

    logic             rst_n = 0, start = 0, go = 0, clr_err = 0;
    logic [CNT_W-1:0] inst_count = 0;
    logic             cfg_busy = 0, any_pending = 0, any_busy = 0, dma_error = 0;
    logic             wait_ready = 0, wait_pending = 0, wait_busy = 0;

    wire              busy, done, error, cfg_we, issue_req, comp_req, comp_mat, comp_sa;
    wire [2:0]        err_code, cfg_field, comp_op;
    wire [CNT_W-1:0]  pc_out;
    wire [PC_W-1:0]   instr_addr;
    wire [3:0]        cfg_desc, issue_desc_a, issue_desc_b, wait_desc, comp_dst, comp_a, comp_b;
    wire [15:0]       cfg_value;
    wire [1:0]        cfg_dpool, issue_kind, issue_pool;
    wire [10:0]       cfg_rows, cfg_cols;

    // instruction memory: synchronous read, like blk_mem_gen_3
    logic [31:0] imem [0:INSTR_COUNT-1];
    logic [31:0] instr_data;
    always @(posedge clk) instr_data <= imem[instr_addr];

    // AGU and DFU responders
    int  issue_delay = 0, comp_delay = 0, issue_cnt = 0, comp_cnt = 0;
    bit  issue_reject = 0, comp_reject = 0;
    wire issue_ack  = issue_req && !issue_reject && (issue_cnt >= issue_delay);
    wire issue_fail = issue_req &&  issue_reject && (issue_cnt >= issue_delay);
    wire comp_ack   = comp_req  && !comp_reject  && (comp_cnt  >= comp_delay);
    wire comp_fail  = comp_req  &&  comp_reject  && (comp_cnt  >= comp_delay);
    logic [2:0] issue_fail_code = ERR_DESC, comp_fail_code = ERR_BOUNDS;
    always @(posedge clk) begin
        issue_cnt <= (issue_req && !issue_ack && !issue_fail) ? issue_cnt + 1 : 0;
        comp_cnt  <= (comp_req  && !comp_ack  && !comp_fail)  ? comp_cnt + 1  : 0;
    end

    decoder #(.INSTR_COUNT(INSTR_COUNT), .CNT_W(CNT_W), .DESC_ID_W(5), .TAB_ID_W(4)) dut (
        .clk(clk), .rst_n(rst_n), .start(start), .go(go), .clr_err(clr_err), .inst_count(inst_count),
        .busy(busy), .done(done), .error(error), .err_code(err_code), .pc_out(pc_out),
        .instr_addr(instr_addr), .instr_data(instr_data),
        .cfg_we(cfg_we), .cfg_desc(cfg_desc), .cfg_field(cfg_field), .cfg_value(cfg_value),
        .cfg_dpool(cfg_dpool), .cfg_rows(cfg_rows), .cfg_cols(cfg_cols), .cfg_busy(cfg_busy),
        .issue_req(issue_req), .issue_kind(issue_kind), .issue_desc_a(issue_desc_a),
        .issue_desc_b(issue_desc_b), .issue_pool(issue_pool), .issue_ack(issue_ack),
        .issue_fail(issue_fail), .issue_fail_code(issue_fail_code), .wait_desc(wait_desc),
        .comp_req(comp_req), .comp_op(comp_op), .comp_mat(comp_mat), .comp_sa(comp_sa),
        .comp_dst(comp_dst), .comp_a(comp_a), .comp_b(comp_b), .comp_ack(comp_ack),
        .comp_fail(comp_fail), .comp_fail_code(comp_fail_code),
        .any_pending(any_pending), .any_busy(any_busy), .wait_ready(wait_ready),
        .wait_pending(wait_pending), .wait_busy(wait_busy), .dma_error(dma_error));

    // ---------------------------------------------------------------- monitors
    typedef struct { logic [3:0] desc; logic [2:0] field; logic [15:0] value; logic [1:0] dpool;
                     logic [10:0] rows, cols; longint cycle; } cfg_t;
    typedef struct { logic [1:0] kind, pool; logic [3:0] a, b; int held; } issue_t;
    typedef struct { logic [2:0] op; logic mat, sa; logic [3:0] dst, a, b; int held; } comp_t;

    cfg_t   cfgs[$];
    issue_t issues[$];
    comp_t  comps[$];
    longint cycle = 0;
    int     errors = 0, checks = 0;

    always @(posedge clk) begin
        cycle <= cycle + 1;
        if (rst_n && cfg_we) begin
            cfg_t c;
            c.desc = cfg_desc; c.field = cfg_field; c.value = cfg_value; c.dpool = cfg_dpool;
            c.rows = cfg_rows; c.cols = cfg_cols; c.cycle = cycle;
            cfgs.push_back(c);
        end
        if (rst_n && issue_ack) begin
            issue_t i;
            i.kind = issue_kind; i.pool = issue_pool; i.a = issue_desc_a; i.b = issue_desc_b; i.held = issue_cnt;
            issues.push_back(i);
        end
        if (rst_n && comp_ack) begin
            comp_t k;
            k.op = comp_op; k.mat = comp_mat; k.sa = comp_sa; k.dst = comp_dst; k.a = comp_a; k.b = comp_b;
            k.held = comp_cnt;
            comps.push_back(k);
        end
    end

    // ---------------------------------------------------------------- helpers
    task automatic check(input bit ok, input string what);
        checks++;
        if (!ok) begin
            errors++;
            $display("    FAIL: %s   (t = %0t, pc = %0d, busy = %b, done = %b, error = %b, code = %0d)",
                     what, $time, pc_out, busy, done, error, err_code);
        end
    endtask

    task automatic cycles(input int n);
        repeat (n) @(negedge clk);
    endtask

    task automatic reset_all();
        rst_n = 0; start = 0; go = 0; clr_err = 0; inst_count = 0;
        cfg_busy = 0; any_pending = 0; any_busy = 0; dma_error = 0;
        wait_ready = 0; wait_pending = 0; wait_busy = 0;
        issue_delay = 0; comp_delay = 0; issue_reject = 0; comp_reject = 0;
        issue_fail_code = ERR_DESC; comp_fail_code = ERR_BOUNDS;
        for (int i = 0; i < INSTR_COUNT; i++) imem[i] = 32'hF800_0000;      // illegal opcode
        cycles(3);
        rst_n = 1;
        cycles(2);
        cfgs.delete(); issues.delete(); comps.delete();
    endtask

    task automatic title(input string name);
        $display("\n== %s", name);
        reset_all();
    endtask

    task automatic run(input int count);
        inst_count = count;
        start = 1; cycles(1); start = 0;
    endtask

    task automatic wait_idle(input int limit = 2000);
        int n = 0;
        while (busy && n < limit) begin cycles(1); n++; end
        check(n < limit, "the program ends (no time-out)");
    endtask

    task automatic expect_ok(input string what);
        check(done && !error && !busy && err_code == ERR_NONE, {what, ": finishes with DONE and no error"});
    endtask

    task automatic expect_error(input logic [2:0] code, input int at_pc, input string what);
        wait_idle();
        check(error && err_code == code && !busy && !done, $sformatf("%s: stops with error %0d", what, code));
        check(pc_out == at_pc, $sformatf("%s: PC stays at instruction %0d", what, at_pc));
    endtask

    // instruction builders
    function automatic [31:0] f_set(input [4:0] op, input [4:0] d, input [21:0] x);
        f_set = {op, d, x};
    endfunction
    function automatic [31:0] f_comp(input [4:0] op, input [4:0] d, a, b, input bit s = 0);
        f_comp = {op, d, a, b, s, 11'b0};
    endfunction
    function automatic [31:0] f_load(input [4:0] d, input [1:0] pool);
        f_load = {VLOAD, d, pool, 20'b0};
    endfunction
    function automatic [31:0] f_pair(input [4:0] a, b);
        f_pair = {VLOAD_PAIR, a, b, 17'b0};
    endfunction
    function automatic [31:0] f_store(input [4:0] d);
        f_store = {VSTORE, d, 22'b0};
    endfunction
    function automatic [31:0] f_wait(input [4:0] d, input bit mode);
        f_wait = {WAIT, d, mode, 21'b0};
    endfunction
    function automatic [31:0] f_jump(input [9:0] target, input bit w);
        f_jump = {JUMP, w, 16'b0, target};
    endfunction

    // ---------------------------------------------------------------- tests
    task automatic t_reset_and_count();
        title("reset values, empty program, program longer than the memory");
        check(!busy && !done && !error && pc_out == 0, "idle after reset");
        run(0);
        check(done && !busy && !error, "INST_COUNT = 0 gives DONE at once");
        run(INSTR_COUNT + 1);
        check(error && err_code == ERR_COUNT && !busy, "INST_COUNT = 513 gives error 5");
        clr_err = 1; cycles(1); clr_err = 0;
        check(!error && err_code == ERR_NONE, "CLR_ERR clears the error");
    endtask

    task automatic t_set();
        title("descriptor instructions: fields and 3 cycles per instruction");
        imem[0] = f_set(SET_DDR_HI, 3, 22'h001234);
        imem[1] = f_set(SET_DDR_LO, 4, 22'h00ABCD);
        imem[2] = f_set(SET_LBASE, 5, {4'b0, 2'b10, 16'h0123});
        imem[3] = f_set(SET_STRIDE, 6, 22'h000040);
        imem[4] = f_set(SET_SHAPE, 15, {11'd7, 11'd33});
        run(5);
        wait_idle();
        expect_ok("SET program");
        check(cfgs.size() == 5, "five descriptor writes");
        if (cfgs.size() == 5) begin
            for (int i = 0; i < 5; i++) check(cfgs[i].field == i, $sformatf("write %0d has field %0d", i, i));
            check(cfgs[0].desc == 3 && cfgs[0].value == 16'h1234, "SET_DDR_HI descriptor and value");
            check(cfgs[1].desc == 4 && cfgs[1].value == 16'hABCD, "SET_DDR_LO descriptor and value");
            check(cfgs[2].desc == 5 && cfgs[2].value == 16'h0123 && cfgs[2].dpool == 2'b10, "SET_LBASE address and pool");
            check(cfgs[3].desc == 6 && cfgs[3].value == 16'h0040, "SET_STRIDE value");
            check(cfgs[4].desc == 15 && cfgs[4].rows == 7 && cfgs[4].cols == 33, "SET_SHAPE rows and columns");
            for (int i = 1; i < 5; i++) check(cfgs[i].cycle - cfgs[i-1].cycle == 3, "FETCH, FETCHW, EXEC = 3 cycles");
        end

        title("SET_SHAPE waits while the footprint unit is busy");
        imem[0] = f_set(SET_SHAPE, 1, {11'd2, 11'd16});
        cfg_busy = 1;
        run(1);
        cycles(12);
        check(busy && cfgs.size() == 0, "no write while cfg_busy");
        cfg_busy = 0;
        wait_idle();
        check(cfgs.size() == 1, "one write after cfg_busy falls");
        expect_ok("SET_SHAPE");
    endtask

    task automatic t_load_store();
        title("VLOAD, VLOAD_PAIR, VSTORE: request is held until accepted");
        imem[0] = f_load(2, 1);
        imem[1] = f_pair(3, 9);
        imem[2] = f_store(12);
        issue_delay = 4;
        run(3);
        wait_idle();
        expect_ok("load / store program");
        check(issues.size() == 3, "three accepted requests");
        if (issues.size() == 3) begin
            check(issues[0].kind == 0 && issues[0].a == 2 && issues[0].pool == 1, "VLOAD d2 into pool B");
            check(issues[1].kind == 1 && issues[1].a == 3 && issues[1].b == 9, "VLOAD_PAIR d3, d9");
            check(issues[2].kind == 2 && issues[2].a == 12, "VSTORE d12");
            for (int i = 0; i < 3; i++) check(issues[i].held == 4, "request held for the 4 wait cycles");
        end
    endtask

    task automatic t_compute();
        logic [4:0] ops [0:8];
        int         op_e [0:8];
        bit         mat_e [0:8], sa_e [0:8], s [0:8];
        ops   = '{VADD, VSUB, MADD, MSUB, MMUL, VMUL, VMUL, VDOT, MTRANS};
        op_e  = '{0, 1, 0, 1, 4, 3, 3, 2, 5};
        mat_e = '{0, 0, 1, 1, 0, 0, 0, 1, 1};
        s     = '{0, 0, 0, 0, 0, 0, 1, 0, 0};
        sa_e  = '{0, 0, 0, 0, 0, 0, 1, 0, 0};
        title("compute instructions: operation, flags and descriptors");
        for (int i = 0; i < 9; i++) imem[i] = f_comp(ops[i], i + 1, i + 2, i + 3, s[i]);
        comp_delay = 3;
        run(9);
        wait_idle();
        expect_ok("compute program");
        check(comps.size() == 9, "nine accepted requests");
        if (comps.size() == 9)
            for (int i = 0; i < 9; i++) begin
                check(comps[i].op == op_e[i] && comps[i].mat == mat_e[i] && comps[i].sa == sa_e[i],
                      $sformatf("instruction %0d: comp_op %0d, comp_mat %0d, comp_sa %0d", i, op_e[i], mat_e[i], sa_e[i]));
                check(comps[i].dst == i + 1 && comps[i].a == i + 2 && comps[i].b == i + 3,
                      $sformatf("instruction %0d: dst, srcA, srcB", i));
                check(comps[i].held == 3, "request held for the 3 wait cycles");
            end

        title("MTRANS ignores the srcB field, even with a descriptor number above 15");
        imem[0] = f_comp(MTRANS, 1, 2, 31);
        run(1);
        wait_idle();
        expect_ok("MTRANS");
        check(comps.size() == 1, "request accepted");
    endtask

    task automatic t_wait();
        title("WAIT mode 0: until ready");
        imem[0] = f_wait(7, 0);
        run(1);
        cycles(10);
        check(busy && wait_desc == 7, "waits on descriptor 7");
        wait_ready = 1;
        wait_idle();
        expect_ok("WAIT ready");

        title("WAIT mode 1: until idle (not pending and not busy)");
        imem[0] = f_wait(8, 1);
        wait_pending = 1; wait_busy = 1; wait_ready = 1;
        run(1);
        cycles(8);
        check(busy, "waits while pending and busy");
        wait_pending = 0;
        cycles(5);
        check(busy, "still waits while busy");
        wait_busy = 0;
        wait_idle();
        expect_ok("WAIT idle");
    endtask

    task automatic t_drain();
        title("end of program: DONE only after all transfers and computations");
        imem[0] = f_set(SET_DDR_LO, 0, 22'h1);
        any_busy = 1;
        run(1);
        cycles(12);
        check(busy && !done, "no DONE while something is busy");
        any_busy = 0; any_pending = 1;
        cycles(5);
        check(busy && !done, "no DONE while a load is pending");
        any_pending = 0;
        wait_idle();
        expect_ok("drain");
    endtask

    task automatic t_jump();
        title("JUMP without wait skips instructions");
        imem[0] = f_set(SET_DDR_LO, 0, 22'h11);
        imem[1] = f_jump(3, 0);
        imem[2] = f_set(SET_DDR_LO, 0, 22'h22);                   // skipped
        imem[3] = f_set(SET_DDR_LO, 0, 22'h33);
        run(4);
        wait_idle();
        expect_ok("JUMP");
        check(cfgs.size() == 2 && cfgs[0].value == 16'h11 && cfgs[1].value == 16'h33, "instructions 0 and 3 only");

        title("JUMP with wait: drain, DONE, then GO continues the loop");
        imem[0] = f_set(SET_DDR_LO, 0, 22'h55);
        imem[1] = f_jump(0, 1);
        any_busy = 1;
        run(2);
        cycles(15);
        check(busy && !done, "no DONE before the drain");
        any_busy = 0;
        cycles(3);
        check(busy && done, "DONE while BUSY stays set");
        check(cfgs.size() == 1, "waiting at the JUMP");
        go = 1; cycles(1); go = 0;
        check(!done, "GO clears DONE");
        cycles(15);
        check(cfgs.size() == 2 && done, "one more round, then waiting again");

        title("an early GO is remembered and used by the JUMP");
        imem[0] = f_set(SET_DDR_LO, 0, 22'h66);
        imem[1] = f_jump(0, 1);
        any_busy = 1;
        run(2);
        cycles(10);
        go = 1; cycles(1); go = 0;
        cycles(5);
        check(cfgs.size() == 1, "still waiting for the drain");
        any_busy = 0;
        cycles(12);
        check(cfgs.size() == 2, "jumped once without a new GO");

        title("a GO while idle is ignored");
        imem[0] = f_jump(0, 1);
        go = 1; cycles(1); go = 0;
        run(1);
        cycles(10);
        check(busy && done, "the JUMP still waits for a new GO");
    endtask

    task automatic t_errors();
        title("illegal opcode");
        imem[0] = f_set(SET_DDR_LO, 0, 22'h1);
        imem[1] = {5'b01000, 27'b0};
        run(2);
        expect_error(ERR_OPCODE, 1, "opcode 01000");

        title("SET_LBASE with destination pool 11");
        imem[0] = f_set(SET_LBASE, 0, {4'b0, 2'b11, 16'h0});
        run(1);
        expect_error(ERR_OPCODE, 0, "pool 11");
        check(cfgs.size() == 0, "nothing written");

        title("descriptor number above 15");
        imem[0] = f_set(SET_DDR_LO, 16, 22'h1);
        run(1);
        expect_error(ERR_DESC, 0, "SET on descriptor 16");

        title("descriptor number above 15 in VLOAD_PAIR");
        imem[0] = f_pair(1, 16);
        run(1);
        expect_error(ERR_DESC, 0, "VLOAD_PAIR second descriptor");

        title("descriptor number above 15 as the second source");
        imem[0] = f_comp(VADD, 1, 2, 16);
        run(1);
        expect_error(ERR_DESC, 0, "VADD srcB");

        title("jump target outside the program");
        imem[0] = f_jump(1, 0);
        run(1);
        expect_error(ERR_COUNT, 0, "JUMP target = INST_COUNT");

        title("load rejected by the AGU");
        imem[0] = f_load(1, 0);
        issue_reject = 1; issue_fail_code = ERR_BOUNDS; issue_delay = 2;
        run(1);
        expect_error(ERR_BOUNDS, 0, "issue_fail");

        title("compute rejected by the DFU");
        imem[0] = f_comp(VADD, 1, 2, 3);
        comp_reject = 1; comp_fail_code = ERR_DESC;
        run(1);
        expect_error(ERR_DESC, 0, "comp_fail");

        title("DMA error while waiting, and recovery");
        imem[0] = f_load(1, 0);
        issue_delay = 1000;
        run(1);
        cycles(8);
        dma_error = 1; cycles(1); dma_error = 0;
        expect_error(ERR_DMA, 0, "dma_error");
        issue_delay = 0;
        run(1);                                                     // a new START clears the error
        check(!error, "START clears the error");
        wait_idle();
        expect_ok("run after an error");
    endtask

    task automatic t_long();
        title("a program that fills all 512 instruction slots");
        for (int i = 0; i < INSTR_COUNT; i++) imem[i] = f_set(SET_DDR_LO, i % 16, i);
        run(INSTR_COUNT);
        wait_idle(4000);
        expect_ok("512 instructions");
        check(cfgs.size() == INSTR_COUNT, "512 writes");
        for (int i = 0; i < cfgs.size(); i++)
            if (cfgs[i].value !== i) begin check(0, $sformatf("instruction %0d executed in order", i)); break; end
    endtask

    initial begin
        t_reset_and_count();
        t_set();
        t_load_store();
        t_compute();
        t_wait();
        t_drain();
        t_jump();
        t_errors();
        t_long();
        $display("\n%0d checks, %0d failed", checks, errors);
        if (errors == 0) $display("ALL TESTS PASSED");
        else             $display("TESTS FAILED");
        $finish;
    end

    initial begin
        #2_000_000;
        $display("TIME-OUT");
        $finish;
    end

endmodule
