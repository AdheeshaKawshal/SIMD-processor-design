`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Module Name: decoder
//
// Instruction sequencer. Runs the program stored in instruction memory:
//   START -> pc = 0 -> fetch instr[pc] -> decode -> execute -> pc + 1 ... until
//   pc == inst_count, then wait for all DMA traffic to drain and raise `done`.
//
// Supported instructions (encoding: architecture/simd_memory_isa.md)
//   SET_DDR_HI / SET_DDR_LO / SET_LBASE / SET_STRIDE / SET_SHAPE (rows, cols)
//        -> written into the AGU descriptor table through the cfg_* port
//   VLOAD      d,pool -> issue request to the AGU (pool field [22:21]: A or B)
//   VLOAD_PAIR dA,dB -> issue request: input DMA A and B start in the same cycle
//   VSTORE     d     -> issue request: output DMA (needs a finished result)
//   VADD / VSUB dst,srcA,srcB -> issue request to the DFU (dst = srcA +/- srcB), flat over the footprint
//   MADD / MSUB dst,srcA,srcB -> same, but row by row on matrices (padding lanes of every row are 0)
//   Where a compute writes its result is a property of the dst descriptor: SET_LBASE bits [17:16] give the
//   destination pool: 00 the output buffer (VSTORE reads it there), 01 / 10 input buffer A / B INSTEAD, so
//   the result can be the srcA / srcB of the next compute without a trip through DRAM but cannot be stored
//   (11 raises ERR_ILLEGAL_OP).
//   MMUL dst,srcA,srcB -> same request, dst = srcA x srcB (matrix multiply, A is M x K, B is K x N, dst is M x N)
//   VMUL dst,srcA,srcB -> same request, dst = srcA * srcB element by element (signed 16-bit, low FRAC_BITS dropped)
//                         with bit 14 set, srcA is a 1 x 1 scalar multiplied with every element of srcB (VMUL.S)
//   VDOT dst,srcA,srcB -> same request, dst = sum(srcA[i] * srcB[i]) as one signed 16-bit scalar (1 word)
//   WAIT   d,m       -> stalls until descriptor d is ready (m=0) or idle (m=1)
//   JUMP   target,w  -> pc = target (an instruction index below inst_count, else ERR_OVERRUN).
//                       w = 0: jump at once.
//                       w = 1: sync with the PS first. Wait until all loads, stores and computes are finished,
//                       raise `done` (busy stays 1), wait for the PS trigger `go`, then jump. `go` is sticky:
//                       a trigger that arrives early is remembered until the wait consumes (clears) it; a `go`
//                       while the decoder is idle is ignored. The `go` write clears `done` on the same clock edge.
// Anything else (other compute opcodes, SLOAD/SSTORE, SET_SCALAR_*) raises ERR_ILLEGAL_OP.
//
// Load/store issue is non-blocking: the decoder holds the request until the AGU
// accepts it (issue_ack) or rejects it (issue_fail), then moves on to the next
// instruction. The AGU owns descriptor checks, channel selection and the DMA starts.
//////////////////////////////////////////////////////////////////////////////////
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
    input  logic                    start,         // pulse: run the program
    input  logic                    go,            // pulse: PS trigger for a JUMP with the wait bit (sticky until consumed)
    input  logic                    clr_err,       // pulse: clear error + err_code
    input  logic [CNT_W-1:0]         inst_count,    // program length in instructions
    output logic                    busy,
    output logic                    done,          // sticky, cleared by the next start
    output logic                    error,
    output logic  [2:0]             err_code,
    output logic [CNT_W-1:0]        pc_out,

    // ---------------- instruction memory (combinational read) ----------------
    output logic [PC_W-1:0]          instr_addr,
    input  logic [31:0]              instr_data,

    // ---------------- AGU: descriptor config ----------------
    output logic                    cfg_we,
    output logic [TAB_ID_W-1:0]      cfg_desc,
    output logic [2:0]               cfg_field,
    output logic [15:0]              cfg_value,      // SET_DDR_HI / SET_DDR_LO
    output logic [1:0]               cfg_dpool,      // SET_LBASE [17:16]: result of a compute into 00 output buffer, 01 pool A, 10 pool B
    output logic [10:0]              cfg_rows,       // SET_SHAPE
    output logic [10:0]              cfg_cols,       // SET_SHAPE (16-bit elements per row)
    input  logic                    cfg_busy,       // AGU footprint unit running: SET_SHAPE waits

    // ---------------- AGU: DMA issue request ----------------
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
    output logic                    comp_req,      // held until comp_ack or comp_fail
    output logic [2:0]               comp_op,       // 0 = add, 1 = subtract, 2 = dot product, 3 = multiply, 4 = matrix multiply
    output logic                    comp_mat,      // 0 = vector op (flat), 1 = matrix op / dot product (row by row)
    output logic                    comp_sa,       // VMUL with bit 14: srcA is a 1 x 1 scalar, broadcast to every lane
    output logic [TAB_ID_W-1:0]      comp_dst,
    output logic [TAB_ID_W-1:0]      comp_a,
    output logic [TAB_ID_W-1:0]      comp_b,
    input  logic                    comp_ack,
    input  logic                    comp_fail,
    input  logic [2:0]               comp_fail_code,

    // ---------------- feedback from AGU / DMA ----------------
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

    localparam [2:0] S_IDLE  = 3'd0,
                     S_FETCH = 3'd1,
                     S_EXEC  = 3'd2,
                     S_ISSUE = 3'd3,
                     S_WAIT  = 3'd4,
                     S_DRAIN = 3'd5,
                     S_COMP  = 3'd6,
                     S_SYNC  = 3'd7;     // JUMP with the wait bit: drained, waiting for the PS trigger

    logic [2:0]       state;
    logic [CNT_W-1:0] pc;
    logic [31:0]      ir;
    logic             go_pend;           // PS trigger received, not yet consumed by a JUMP

    assign pc_out     = pc;
    assign instr_addr = pc[PC_W-1:0];

    // ---------------- instruction fields ----------------
    wire [4:0]            opcode  = ir[31:27];
    wire [DESC_ID_W-1:0]  f_desc  = ir[26 -: DESC_ID_W];
    // every field below the first id starts right under it: for DESC_ID_W = 5 the id is [26:22], the next field [21:...]
    localparam F2 = 26 - DESC_ID_W;               // top bit of the field under the first id
    wire                  f_mode  = ir[F2];       // WAIT mode
    wire                  f_jwait = ir[26];                 // JUMP: wait for the PS trigger first
    wire [CNT_W-1:0]      f_jtgt  = ir[CNT_W-1:0];          // JUMP: target instruction index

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
    wire is_dot     = (opcode == OP_VDOT);
    wire is_vmul    = (opcode == OP_VMUL);
    wire is_mmul    = (opcode == OP_MMUL);
    assign comp_op  = is_dot  ? 3'd2 :
                      is_vmul ? 3'd3 :
                      is_mmul ? 3'd4 : {2'b00, opcode[0]};
    assign comp_mat = is_dot ? 1'b1 : opcode[1];
    assign comp_sa  = is_vmul && ir[F2 - 2 * DESC_ID_W];   // VMUL flag [11] (the bit under srcB): scalar x vector / matrix (srcA is the scalar)
    // SET_LBASE bits [17:16]: where a compute writes this descriptor's result: 00 output buffer, 01 pool A,
    // 10 pool B (11 is illegal)
    assign cfg_dpool = ir[17:16];
    wire   dpool_illegal = (cfg_dpool == 2'b11);

    // a descriptor id beyond the table (fewer descriptors than the id field can name) is an error, never an alias
    wire is_comp    = (opcode == OP_VADD) || (opcode == OP_VSUB) || (opcode == OP_MADD) || (opcode == OP_MSUB)
                   || is_mmul || is_vmul || is_dot;
    wire one_id_op  = is_set || (opcode == OP_VLOAD) || (opcode == OP_VSTORE) || (opcode == OP_WAIT);
    wire hi_1       = |(id_1 >> TAB_ID_W);
    wire hi_2       = |(id_2 >> TAB_ID_W);
    wire hi_3       = |(id_3 >> TAB_ID_W);
    wire id_bad     = (one_id_op && hi_1)
                   || ((opcode == OP_VLOAD_PAIR) && (hi_1 || hi_2))
                   || (is_comp && (hi_1 || hi_2 || hi_3));

    wire last_instr = (pc + 1'b1 == inst_count);

    // JUMP: a target outside the program is an error; with the wait bit the jump happens in S_SYNC
    wire jump_bad   = (f_jtgt >= inst_count);
    wire drained    = !any_pending && !any_busy;       // loads, stores and computes all finished
    wire sync_take  = (state == S_SYNC) && drained && go_pend;
    wire go_ok      = go && (state != S_IDLE);         // a trigger while idle is ignored

    // ---------------- combinational control ----------------
    logic       adv;          // instruction finished: move to the next one
    logic       jmp;          // JUMP taken: pc = target
    logic       fail;
    logic [2:0] fail_code;
    logic [2:0] next_state;

    always_comb begin
        cfg_we     = 1'b0;
        issue_req  = 1'b0;
        comp_req   = 1'b0;
        adv        = 1'b0;
        jmp        = 1'b0;
        fail       = 1'b0;
        fail_code  = ERR_NONE;
        next_state = state;

        if (state != S_IDLE && dma_error) begin
            fail      = 1'b1;
            fail_code = ERR_DMA;
        end else begin
            case (state)
                S_FETCH: next_state = S_EXEC;

                S_EXEC: begin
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
                            OP_VDOT:   next_state = S_COMP;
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
                S_COMP: begin
                    comp_req = 1'b1;
                    if (comp_fail) begin
                        fail      = 1'b1;
                        fail_code = comp_fail_code;
                    end else if (comp_ack) begin
                        adv = 1'b1;
                    end
                end

                S_WAIT: begin
                    if (f_mode ? (!wait_pending && !wait_busy) : wait_ready)
                        adv = 1'b1;
                end

                // JUMP with the wait bit: everything finished, `done` is up, the PS trigger releases the jump
                S_SYNC: begin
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
            if (clr_err) begin
                error    <= 1'b0;
                err_code <= ERR_NONE;
            end

            case (state)
                S_IDLE: begin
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

                S_FETCH: begin
                    ir    <= instr_data;
                    state <= S_EXEC;
                end

                default: begin
                    // S_EXEC / S_ISSUE / S_COMP / S_WAIT / S_DRAIN
                    if (fail) begin
                        busy  <= 1'b0;
                        state <= S_IDLE;
                        if (!error) begin                        // only the first error is latched
                            error    <= 1'b1;
                            err_code <= fail_code;
                        end
                    end else if (state == S_DRAIN) begin
                        // all instructions issued: finish once the DMAs are quiet
                        if (!any_pending && !any_busy) begin
                            busy  <= 1'b0;
                            done  <= 1'b1;
                            state <= S_IDLE;
                        end
                    end else begin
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
            if (go_ok) done <= 1'b0;
        end
    end

    // sticky PS trigger: set by a `go` while a program runs, cleared when a JUMP consumes it. It is also
    // cleared while idle (start, error, program end), so a stale trigger never skips a later wait.
    always_ff @(posedge clk) begin
        if (!rst_n)                          go_pend <= 1'b0;
        else if (go_ok)                      go_pend <= 1'b1;
        else if (sync_take || state == S_IDLE) go_pend <= 1'b0;
    end

endmodule
