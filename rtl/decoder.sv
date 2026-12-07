`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Module Name: decoder
// Instruction sequencer. Runs the program stored in instruction memory:
//   START -> pc = 0 -> fetch instr[pc] -> decode -> execute -> pc + 1 ... until
//   pc == inst_count, then wait for all DMA traffic to drain and raise `done`.
//////////////////////////////////////////////////////////////////////////////////
// How to read this file
//   1. Ports            : what the decoder talks to (host interface, instruction memory, AGU, DFU)
//   2. Constants        : opcodes (OP_), request kinds (K_), error codes (ERR_), states (S_)
//   3. Field decoding   : pure wires that cut the instruction register `ir` into its fields
//   4. Combinational    : looks at the state and `ir`, decides the requests and the next state
//   5. Sequential       : the registers (state, pc, ir, busy, done, error) are updated on the clock edge
//   6. go_pend          : remembers a GO from the ARM until a waiting JUMP uses it
//
// The decoder does no arithmetic and moves no data. It only hands each instruction to the unit that does the work:
//   SET_*                      -> descriptor table (cfg_*)
//   VLOAD, VLOAD_PAIR, VSTORE  -> AGU              (issue_*)
//   compute instructions       -> DFU              (comp_*)
//   WAIT, JUMP                 -> handled here
// A request is "accepted" (ack) when the unit has taken it, not when the work is finished. The decoder then goes
// on to the next instruction while the transfer or computation runs in the background.
module decoder #(
    parameter INSTR_COUNT = 32,                    // instruction slots
    parameter PC_W        = $clog2(INSTR_COUNT),   // bits needed to index them
    parameter CNT_W       = 10,                    // width of inst_count / pc (0..512)
    parameter DESC_ID_W   = 5,    // width of the descriptor id FIELD in the instructions (SET_SHAPE fixes the maximum at 5 bits)
    parameter TAB_ID_W    = 4     // width of the descriptor TABLE index: 2**TAB_ID_W descriptors (ids above that raise ERR_DESC)
)(
    input  logic                    clk,
    input  logic                    rst_n,

    // ---------------- control / status (CSR side) ----------------
    // START, GO and CLR_ERR are one-cycle pulses made by the host interface when the ARM writes PROC_CTRL.
    // The status outputs are read by the ARM through the host interface.
    input  logic                    start,         // pulse: run the program
    input  logic                    go,            // pulse: PS trigger for a JUMP with the wait bit (sticky until consumed)
    input  logic                    clr_err,       // pulse: clear error + err_code
    input  logic [CNT_W-1:0]         inst_count,    // program length in instructions
    output logic                    busy,
    output logic                    done,          // sticky, cleared by the next start
    output logic                    error,
    output logic  [2:0]             err_code,
    output logic [CNT_W-1:0]        pc_out,

    // ---------------- instruction memory (BRAM: instr_data is valid one cycle after instr_addr) ----------------
    output logic [PC_W-1:0]          instr_addr,
    input  logic [31:0]              instr_data,

    // ---------------- AGU: descriptor config ----------------
    // cfg_we is high for exactly one cycle per SET_* instruction; the other cfg_ signals say what to write.
    output logic                    cfg_we,
    output logic [TAB_ID_W-1:0]      cfg_desc,
    output logic [2:0]               cfg_field,
    output logic [15:0]              cfg_value,      // SET_DDR_HI / SET_DDR_LO
    output logic [1:0]               cfg_dpool,      // SET_LBASE [17:16]: result of a compute into 00 output buffer, 01 pool A, 10 pool B
    output logic [10:0]              cfg_rows,       // SET_SHAPE
    output logic [10:0]              cfg_cols,       // SET_SHAPE (16-bit elements per row)
    input  logic                    cfg_busy,       // AGU footprint unit running: SET_SHAPE waits

    // ---------------- AGU: DMA issue request ----------------
    // Request / acknowledge handshake: issue_req stays high until the AGU answers with issue_ack (taken)
    // or issue_fail (the program stops with issue_fail_code).
    output logic                    issue_req,     // held until issue_ack or issue_fail
    output logic [1:0]               issue_kind,    // K_VLOAD / K_PAIR / K_VSTORE
    output logic [TAB_ID_W-1:0]      issue_desc_a,
    output logic [TAB_ID_W-1:0]      issue_desc_b,
    output logic [1:0]               issue_pool,     // VLOAD only: which input pool
    input  logic                    issue_ack,
    input  logic                    issue_fail,
    input  logic [2:0]               issue_fail_code,
    output logic [TAB_ID_W-1:0]      wait_desc,

    // ---------------- DFU: compute request ----------------
    // The same handshake with the DFU. comp_dst, comp_a and comp_b are descriptor numbers, not data.
    output logic                    comp_req,      // held until comp_ack or comp_fail
    output logic [2:0]               comp_op,       // 0 = add, 1 = subtract, 2 = dot product, 3 = multiply, 4 = matrix multiply, 5 = transpose
    output logic                    comp_mat,      // 0 = vector op (flat), 1 = matrix op / dot product (row by row)
    output logic                    comp_sa,       // VMUL with bit 14: srcA is a 1 x 1 scalar, broadcast to every lane
    output logic [TAB_ID_W-1:0]      comp_dst,
    output logic [TAB_ID_W-1:0]      comp_a,
    output logic [TAB_ID_W-1:0]      comp_b,
    input  logic                    comp_ack,
    input  logic                    comp_fail,
    input  logic [2:0]               comp_fail_code,

    // ---------------- feedback from AGU / DMA ----------------
    // any_pending / any_busy : some descriptor still has a load, computation or store in progress
    // wait_*                 : status of the one descriptor named by the current WAIT instruction (wait_desc)
    // dma_error              : one of the three DMA engines reported an error
    input  logic                    any_pending,
    input  logic                    any_busy,
    input  logic                    wait_ready,
    input  logic                    wait_pending,
    input  logic                    wait_busy,
    input  logic                    dma_error
);

    // ---------------- opcodes (ISA doc) ----------------
    localparam [4:0] OP_VADD        = 5'b00000;   // dst = srcA + srcB
    localparam [4:0] OP_VSUB        = 5'b00001;   // dst = srcA - srcB
    localparam [4:0] OP_MADD        = 5'b00010;   // matrix: dst = srcA + srcB, row by row
    localparam [4:0] OP_MSUB        = 5'b00011;   // matrix: dst = srcA - srcB, row by row
    localparam [4:0] OP_MMUL        = 5'b00100;   // dst = srcA x srcB, matrix multiply (A is M x K, B is K x N)
    localparam [4:0] OP_VMUL        = 5'b00101;   // dst = srcA * srcB, element by element (vector, flat)
    localparam [4:0] OP_VDOT        = 5'b00110;   // dst = sum(srcA * srcB), one signed 16-bit scalar
    localparam [4:0] OP_MTRANS      = 5'b00111;   // dst = srcA transposed (cols x rows); the srcB field is unused
    localparam [4:0] OP_SET_DDR_HI  = 5'b10000;
    localparam [4:0] OP_SET_DDR_LO  = 5'b10001;
    localparam [4:0] OP_SET_LBASE   = 5'b10010;
    localparam [4:0] OP_SET_STRIDE  = 5'b10011;
    localparam [4:0] OP_SET_SHAPE   = 5'b10100;
    localparam [4:0] OP_VLOAD       = 5'b11000;
    localparam [4:0] OP_VLOAD_PAIR  = 5'b11001;
    localparam [4:0] OP_VSTORE      = 5'b11010;
    localparam [4:0] OP_WAIT        = 5'b11101;
    localparam [4:0] OP_JUMP        = 5'b11110;   // pc = target; bit 26 = wait for the PS trigger first

    // issue_kind encoding (keep in sync with AGU.sv)
    localparam [1:0] K_VLOAD  = 2'd0;
    localparam [1:0] K_PAIR   = 2'd1;
    localparam [1:0] K_VSTORE = 2'd2;

    // ---------------- error codes (register file doc) ----------------
    localparam [2:0] ERR_NONE       = 3'd0;
    localparam [2:0] ERR_ILLEGAL_OP = 3'd1;
    localparam [2:0] ERR_DESC       = 3'd2;   // invalid descriptor used
    localparam [2:0] ERR_DMA        = 3'd3;
    localparam [2:0] ERR_BOUNDS     = 3'd4;   // zero or too large transfer
    localparam [2:0] ERR_OVERRUN    = 3'd5;   // inst_count above instruction memory size

    // States of the sequencer. A typical instruction goes  S_FETCH -> S_FETCHW -> S_EXEC  and then either
    // finishes at once (SET_*, JUMP) or waits in S_ISSUE, S_COMP, S_WAIT or S_SYNC.
    // After the last instruction: S_DRAIN -> S_IDLE.
    // WHAT EACH STATE DOES                                               leaves the state when ...
    // S_IDLE   Nothing is running. On START: pc = 0, old done / error    START with a valid length -> S_FETCH
    //          cleared, program length checked (0: done at once;         (length 0 or too long: stays here)
    //          more than the memory holds: error 5).
    // S_FETCH  pc is on the address lines of the instruction block RAM,  always after one cycle -> S_FETCHW
    //          which is reading.
    // S_FETCHW The instruction has arrived; it is stored in ir.          always after one cycle -> S_EXEC
    // S_EXEC   Decodes ir and checks it. SET_*: writes the descriptor    SET_* done -> S_FETCH
    //          (SET_SHAPE waits here while the footprint unit is busy).  load / store -> S_ISSUE
    //          JUMP without wait: pc = target. Other instructions        compute -> S_COMP, WAIT -> S_WAIT
    //          move to the state that waits for them.                    JUMP with wait -> S_SYNC
    // S_ISSUE  Holds issue_req: asks the AGU to start a load or store.   issue_ack -> next instruction
    // S_COMP   Holds comp_req: asks the DFU to start a computation.      comp_ack -> next instruction
    // S_WAIT   Executes WAIT: watches one descriptor.                    mode 0: it is ready
    //                                                                    mode 1: no load, compute or store left
    // S_SYNC   JUMP with wait: waits until everything has finished,      drained and a GO has arrived:
    //          raises done (busy stays 1) and waits for the ARM.         pc = target -> S_FETCH
    // S_DRAIN  All instructions issued: waits for the remaining loads,   nothing pending or busy:
    //          computations and stores.                                  done = 1, busy = 0 -> S_IDLE
    //
    // "Next instruction" means pc + 1 and S_FETCH, or S_DRAIN after the last instruction.
    // An error in any state (also a DMA error) sets error and err_code and returns to S_IDLE.
    localparam [3:0] S_IDLE   = 4'd0,
                     S_FETCH  = 4'd1,    // pc is presented to the instruction BRAM
                     S_EXEC   = 4'd2,
                     S_ISSUE  = 4'd3,
                     S_WAIT   = 4'd4,
                     S_DRAIN  = 4'd5,
                     S_COMP   = 4'd6,
                     S_SYNC   = 4'd7,    // JUMP with the wait bit: drained, waiting for the PS trigger
                     S_FETCHW = 4'd8;    // the BRAM has one cycle of read latency: instr_data is valid in this state

    // The registers of the decoder.
    // state : current state             pc : number of the current instruction (program counter)
    // ir    : the instruction itself (instruction register), stable while the instruction executes
    logic [3:0]       state;
    logic [CNT_W-1:0] pc;
    logic [31:0]      ir;
    logic             go_pend;           // PS trigger received, not yet consumed by a JUMP

    // pc is both shown to the ARM and used as the read address of the instruction memory.
    assign pc_out     = pc;
    assign instr_addr = pc[PC_W-1:0];

    // ---------------- instruction fields ----------------
    // These wires only select bits of `ir`. The same bits mean different things for different instructions;
    // the opcode decides which of them are used.
    wire [4:0]            opcode  = ir[31:27];
    wire [DESC_ID_W-1:0]  f_desc  = ir[26 -: DESC_ID_W];
    // every field below the first id starts right under it: for DESC_ID_W = 5 the id is [26:22], the next field [21:...]
    localparam F2 = 26 - DESC_ID_W;               // top bit of the field under the first id
    wire                  f_mode  = ir[F2];       // WAIT mode
    wire                  f_jwait = ir[26];                 // JUMP: wait for the PS trigger first
    wire [CNT_W-1:0]      f_jtgt  = ir[CNT_W-1:0];          // JUMP: target instruction index

    // 1 for any of the five descriptor setup instructions.
    wire is_set = (opcode == OP_SET_DDR_HI) || (opcode == OP_SET_DDR_LO) || (opcode == OP_SET_LBASE)
              || (opcode == OP_SET_STRIDE)
              || (opcode == OP_SET_SHAPE);

    // the three descriptor id fields of an instruction; only the low TAB_ID_W bits index the table
    wire [DESC_ID_W-1:0]  id_1 = f_desc;
    wire [DESC_ID_W-1:0]  id_2 = ir[F2 -: DESC_ID_W];
    wire [DESC_ID_W-1:0]  id_3 = ir[F2 - DESC_ID_W -: DESC_ID_W];

    // SET_* opcodes 5'b10000, 10001, 10010, 10011, 10100 map to field 0, 1, 2, 3, 4 through opcode[2:0]
    assign cfg_desc   = id_1[TAB_ID_W-1:0];
    assign cfg_field  = opcode[2:0];
    assign cfg_value  = ir[15:0];
    assign cfg_rows   = ir[21:11];
    assign cfg_cols   = ir[10:0];
    assign wait_desc = id_1[TAB_ID_W-1:0];

    // VLOAD/VSTORE: desc at [26:22]; VLOAD: pool at [21:20]; VLOAD_PAIR: descA at [26:22], descB at [21:17]
    assign issue_desc_a = id_1[TAB_ID_W-1:0];
    assign issue_desc_b = id_2[TAB_ID_W-1:0];
    assign issue_pool   = ir[F2 -: 2];
    assign issue_kind   = (opcode == OP_VLOAD_PAIR) ? K_PAIR   :
                          (opcode == OP_VSTORE)     ? K_VSTORE : K_VLOAD;

    // compute: dst [26:22], srcA [21:17], srcB [16:12], flag [11]; the operation comes from opcode[1:0]
    assign comp_dst = id_1[TAB_ID_W-1:0];
    assign comp_a   = id_2[TAB_ID_W-1:0];
    assign comp_b   = id_3[TAB_ID_W-1:0];
    // VADD/VSUB/MADD/MSUB: opcode[0] = subtract, opcode[1] = matrix (row-wise) instead of vector
    // VDOT: dot product (DPU op 2); it walks row by row so the padding lanes of the last word add 0
    // VMUL: element-wise multiply (DPU op 3), flat walk like VADD
    // One flag per special compute instruction, used to build comp_op, comp_mat and comp_sa.
    wire is_dot     = (opcode == OP_VDOT);
    wire is_vmul    = (opcode == OP_VMUL);
    wire is_mmul    = (opcode == OP_MMUL);
    wire is_mtrans  = (opcode == OP_MTRANS);               // transpose: srcA only, the srcB field is ignored
    assign comp_op  = is_dot    ? 3'd2 :
                      is_vmul   ? 3'd3 :
                      is_mmul   ? 3'd4 :
                      is_mtrans ? 3'd5 : {2'b00, opcode[0]};
    assign comp_mat = is_dot ? 1'b1 : opcode[1];
    assign comp_sa  = is_vmul && ir[F2 - 2 * DESC_ID_W];   // VMUL flag [11] (the bit under srcB): scalar x vector / matrix (srcA is the scalar)
    // SET_LBASE bits [17:16]: where a compute writes this descriptor's result: 00 output buffer, 01 pool A,
    // 10 pool B (11 is illegal)
    assign cfg_dpool = ir[17:16];
    wire   dpool_illegal = (cfg_dpool == 2'b11);

    // a descriptor id beyond the table (fewer descriptors than the id field can name) is an error, never an alias
    // Descriptor number check. The field is 5 bits (0..31) but the table has only 16 descriptors, so a set
    // bit above the lowest 4 means the number is too large. Only the fields that the instruction really uses
    // are checked: id_bad then stops the program with ERR_DESC.
    wire is_comp    = (opcode == OP_VADD) || (opcode == OP_VSUB) || (opcode == OP_MADD) || (opcode == OP_MSUB)
                   || is_mmul || is_vmul || is_dot || is_mtrans;
    wire one_id_op  = is_set || (opcode == OP_VLOAD) || (opcode == OP_VSTORE) || (opcode == OP_WAIT);
    wire hi_1       = |(id_1 >> TAB_ID_W);
    wire hi_2       = |(id_2 >> TAB_ID_W);
    wire hi_3       = |(id_3 >> TAB_ID_W);
    wire id_bad     = (one_id_op && hi_1)
                   || ((opcode == OP_VLOAD_PAIR) && (hi_1 || hi_2))
                   || (is_comp && (hi_1 || hi_2 || (hi_3 && !is_mtrans)));      // a transpose has no srcB

    // 1 while the last instruction of the program is executing: after it the decoder goes to S_DRAIN.
    wire last_instr = (pc + 1'b1 == inst_count);

    // JUMP: a target outside the program is an error; with the wait bit the jump happens in S_SYNC
    // drained   : nothing is loading, computing or storing
    // sync_take : the waiting JUMP may continue now (drained and a GO has arrived)
    // go_ok     : a GO that counts, i.e. one received while a program is running
    wire jump_bad   = (f_jtgt >= inst_count);
    wire drained    = !any_pending && !any_busy;       // loads, stores and computes all finished
    wire sync_take  = (state == S_SYNC) && drained && go_pend;
    wire go_ok      = go && (state != S_IDLE);         // a trigger while idle is ignored

    // ---------------- combinational control ----------------
    // Signals from the combinational block to the sequential block: what should happen at the next clock edge.
    logic       adv;          // instruction finished: move to the next one
    logic       jmp;          // JUMP taken: pc = target
    logic       fail;
    logic [2:0] fail_code;
    logic [3:0] next_state;

    // Combinational block. First every output gets its inactive default, then the current state may override it.
    // Giving defaults first means no latches are created.
    always_comb begin
        cfg_we     = 1'b0;
        issue_req  = 1'b0;
        comp_req   = 1'b0;
        adv        = 1'b0;
        jmp        = 1'b0;
        fail       = 1'b0;
        fail_code  = ERR_NONE;
        next_state = state;

        // A DMA error has the highest priority and stops the program from any running state.
        if (state != S_IDLE && dma_error) begin
            fail      = 1'b1;
            fail_code = ERR_DMA;
        end else begin
            case (state)
                // Fetch: pc is presented to the instruction block RAM, and its data arrives one cycle later.
                S_FETCH:  next_state = S_FETCHW;
                S_FETCHW: next_state = S_EXEC;

                S_EXEC: begin
                    // Decode and dispatch. Checks come first (bad descriptor number), then the instruction type.
                    // SET_* and JUMP finish here; everything else moves to a waiting state.
                    if (id_bad) begin                                        // descriptor id beyond the table
                        fail      = 1'b1;
                        fail_code = ERR_DESC;
                    end else if (is_set) begin
                        if (opcode == OP_SET_LBASE && dpool_illegal) begin    // no such destination pool
                            fail      = 1'b1;
                            fail_code = ERR_ILLEGAL_OP;
                        // SET_SHAPE starts the AGU's shared footprint unit: wait if it is still busy
                        end else if (!(opcode == OP_SET_SHAPE && cfg_busy)) begin
                            cfg_we = 1'b1;
                            adv    = 1'b1;
                        end
                    end else begin
                        case (opcode)
                            OP_VLOAD,
                            OP_VLOAD_PAIR,
                            OP_VSTORE: next_state = S_ISSUE;
                            OP_VADD,
                            OP_VSUB,
                            OP_MADD,
                            OP_MSUB,
                            OP_MMUL,
                            OP_VMUL,
                            OP_VDOT,
                            OP_MTRANS: next_state = S_COMP;
                            OP_WAIT:   next_state = S_WAIT;
                            OP_JUMP: begin
                                if (jump_bad) begin                              // target outside the program
                                    fail      = 1'b1;
                                    fail_code = ERR_OVERRUN;
                                end else if (f_jwait) begin
                                    next_state = S_SYNC;                         // sync with the PS first
                                end else begin
                                    jmp = 1'b1;
                                end
                            end
                            default: begin
                                fail      = 1'b1;
                                fail_code = ERR_ILLEGAL_OP;
                            end
                        endcase
                    end
                end

                // the AGU checks the descriptor(s) and waits for free channel(s)
                // S_ISSUE: keep asking until the AGU takes the load / store (it may be busy with an earlier one) or rejects it.
                S_ISSUE: begin
                    issue_req = 1'b1;
                    if (issue_fail) begin
                        fail      = 1'b1;
                        fail_code = issue_fail_code;
                    end else if (issue_ack) begin
                        adv = 1'b1;
                    end
                end

                // the DFU checks the operands and starts when they are ready
                // S_COMP: keep asking until the DFU takes the computation (its operands may still be on the way) or rejects it.
                S_COMP: begin
                    comp_req = 1'b1;
                    if (comp_fail) begin
                        fail      = 1'b1;
                        fail_code = comp_fail_code;
                    end else if (comp_ack) begin
                        adv = 1'b1;
                    end
                end

                // S_WAIT: no request is made; the decoder only watches the status of the descriptor named in the instruction.
                S_WAIT: begin
                    if (f_mode ? (!wait_pending && !wait_busy) : wait_ready)
                        adv = 1'b1;
                end

                // JUMP with the wait bit: everything finished, `done` is up, the PS trigger releases the jump
                // S_SYNC: the meeting point with the ARM in a looping program.
                S_SYNC: begin
                    // While in this state `done` is raised (see the sequential block) so that the ARM knows the round is over.
                    if (sync_take) jmp = 1'b1;
                end

                default: ;
            endcase
        end
    end

    // ---------------- sequential state ----------------
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            state    <= S_IDLE;
            pc       <= '0;
            ir       <= '0;
            busy     <= 1'b0;
            done     <= 1'b0;
            error    <= 1'b0;
            err_code <= ERR_NONE;
        end else begin
            // CLR_ERR from the ARM clears the error flag and code.
            if (clr_err) begin
                error    <= 1'b0;
                err_code <= ERR_NONE;
            end

            case (state)
                S_IDLE: begin
                    // START: reset the program counter and the old status, then check the program length.
                    if (start) begin
                        pc       <= '0;
                        done     <= 1'b0;
                        error    <= 1'b0;
                        err_code <= ERR_NONE;
                        if (inst_count == 0) begin
                            done <= 1'b1;                       // empty program
                        end else if (inst_count > INSTR_COUNT) begin
                            error    <= 1'b1;
                            err_code <= ERR_OVERRUN;
                        end else begin
                            busy  <= 1'b1;
                            state <= S_FETCH;
                        end
                    end
                end

                // the instruction memory is a BRAM (1 cycle read latency): pc is presented in S_FETCH,
                // the instruction is on instr_data in S_FETCHW
                // First fetch cycle: only wait, the block RAM is reading address pc.
                S_FETCH: begin
                    state <= S_FETCHW;
                end

                // Second fetch cycle: the instruction is on instr_data, so store it in ir.
                S_FETCHW: begin
                    ir    <= instr_data;
                    state <= S_EXEC;
                end

                default: begin
                    // S_EXEC / S_ISSUE / S_COMP / S_WAIT / S_DRAIN
                    // Error: stop the program and go idle. pc is not advanced, so the ARM can read which instruction failed.
                    if (fail) begin
                        busy  <= 1'b0;
                        state <= S_IDLE;
                        if (!error) begin                        // only the first error is latched
                            error    <= 1'b1;
                            err_code <= fail_code;
                        end
                    // End of the program.
                    end else if (state == S_DRAIN) begin
                        // all instructions issued: finish once the DMAs are quiet
                        if (!any_pending && !any_busy) begin
                            busy  <= 1'b0;
                            done  <= 1'b1;
                            state <= S_IDLE;
                        end
                    end else begin
                        // Normal case: follow the combinational block. `adv` (next instruction) and `jmp` (go to the target)
                        // come later in this block, so they override next_state.
                        state <= next_state;
                        if (adv) begin
                            pc    <= pc + 1'b1;
                            state <= last_instr ? S_DRAIN : S_FETCH;
                        end
                        if (jmp) begin                           // JUMP taken (immediately, or released by the PS trigger)
                            pc    <= f_jtgt;
                            state <= S_FETCH;
                        end
                        if (state == S_SYNC && drained && !go_pend)
                            done <= 1'b1;                        // all finished: tell the PS, then wait for its trigger
                    end
                end
            endcase

            // the PS trigger write clears `done` on the very same clock edge (no window with a stale `done`)
            // This is the last assignment to `done` in the block, so it wins over the ones above.
            if (go_ok) done <= 1'b0;
        end
    end

    // sticky PS trigger: set by a `go` while a program runs, cleared when a JUMP consumes it. It is also
    // cleared while idle (start, error, program end), so a stale trigger never skips a later wait.
    always_ff @(posedge clk) begin
        // Priority: reset, then set by a new GO, then clear.
        if (!rst_n)                          go_pend <= 1'b0;
        else if (go_ok)                      go_pend <= 1'b1;
        else if (sync_take || state == S_IDLE) go_pend <= 1'b0;
    end

endmodule
