`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Module Name: decoder
//
// Instruction sequencer. Runs the program stored in instruction memory:
//   START -> pc = 0 -> fetch instr[pc] -> decode -> execute -> pc + 1 ... until
//   pc == inst_count, then wait for all DMA traffic to drain and raise `done`.
//
// Supported instructions (encoding: architecture/simd_memory_isa.md)
//   SET_DDR_HI / SET_DDR_LO / SET_SHAPE (rows, length)
//        -> written into the AGU descriptor table through the cfg_* port
//   VLOAD      d,pool -> issue request to the AGU (pool field [22:21]: A or B)
//   VLOAD_PAIR dA,dB -> issue request: input DMA A and B start in the same cycle
//   VSTORE     d     -> issue request: output DMA (needs a finished result)
//   WAIT   d,m       -> stalls until descriptor d is ready (m=0) or idle (m=1)
// Anything else (compute, SLOAD/SSTORE, SET_SCALAR_*) raises ERR_ILLEGAL_OP.
//
// Load/store issue is non-blocking: the decoder holds the request until the AGU
// accepts it (issue_ack) or rejects it (issue_fail), then moves on to the next
// instruction. The AGU owns descriptor checks, channel selection and the DMA starts.
//////////////////////////////////////////////////////////////////////////////////
module decoder #(
    parameter INSTR_COUNT = 32,                    // instruction slots
    parameter PC_W        = $clog2(INSTR_COUNT),   // bits needed to index them
    parameter CNT_W       = 10,                    // width of inst_count / pc (0..512)
    parameter DESC_ID_W   = 4
)(
    input  logic                    clk,
    input  logic                    rst_n,

    // ---------------- control / status (CSR side) ----------------
    input  logic                    start,         // pulse: run the program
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
    output logic [DESC_ID_W-1:0]     cfg_desc,
    output logic [2:0]               cfg_field,
    output logic [15:0]              cfg_value,      // SET_DDR_HI / SET_DDR_LO
    output logic [10:0]              cfg_rows,       // SET_SHAPE
    output logic [10:0]              cfg_length,     // SET_SHAPE

    // ---------------- AGU: DMA issue request ----------------
    output logic                    issue_req,     // held until issue_ack or issue_fail
    output logic [1:0]               issue_kind,    // K_VLOAD / K_PAIR / K_VSTORE
    output logic [DESC_ID_W-1:0]     issue_desc_a,
    output logic [DESC_ID_W-1:0]     issue_desc_b,
    output logic [1:0]               issue_pool,     // VLOAD only: which input pool
    input  logic                    issue_ack,
    input  logic                    issue_fail,
    input  logic [2:0]               issue_fail_code,
    output logic [DESC_ID_W-1:0]     wait_desc,

    // ---------------- feedback from AGU / DMA ----------------
    input  logic                    any_pending,
    input  logic                    any_busy,
    input  logic                    wait_ready,
    input  logic                    wait_pending,
    input  logic                    wait_busy,
    input  logic                    dma_error
);

    // ---------------- opcodes (ISA doc) ----------------
    localparam [4:0] OP_SET_DDR_HI  = 5'b10000;
    localparam [4:0] OP_SET_DDR_LO  = 5'b10001;
    localparam [4:0] OP_SET_SHAPE   = 5'b10100;
    localparam [4:0] OP_VLOAD       = 5'b11000;
    localparam [4:0] OP_VLOAD_PAIR  = 5'b11001;
    localparam [4:0] OP_VSTORE      = 5'b11010;
    localparam [4:0] OP_WAIT        = 5'b11101;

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
                     S_DRAIN = 3'd5;

    logic [2:0]       state;
    logic [CNT_W-1:0] pc;
    logic [31:0]      ir;

    assign pc_out     = pc;
    assign instr_addr = pc[PC_W-1:0];

    // ---------------- instruction fields ----------------
    wire [4:0]            opcode  = ir[31:27];
    wire [DESC_ID_W-1:0]  f_desc  = ir[26 -: DESC_ID_W];
    wire                  f_mode  = ir[22];

    wire is_set = (opcode == OP_SET_DDR_HI) || (opcode == OP_SET_DDR_LO) || (opcode == OP_SET_SHAPE);

    // SET_* opcodes 5'b10000, 5'b10001, 5'b10100 map to field 0, 1, 4 through opcode[2:0]
    assign cfg_desc   = f_desc;
    assign cfg_field  = opcode[2:0];
    assign cfg_value  = ir[15:0];
    assign cfg_rows   = ir[21:11];
    assign cfg_length = ir[10:0];
    assign wait_desc = f_desc;

    // VLOAD/VSTORE: desc at [26:23]; VLOAD_PAIR: descA at [26:23], descB at [22:19]
    assign issue_desc_a = f_desc;
    assign issue_desc_b = ir[22 -: DESC_ID_W];
    assign issue_pool   = ir[22:21];
    assign issue_kind   = (opcode == OP_VLOAD_PAIR) ? K_PAIR   :
                          (opcode == OP_VSTORE)     ? K_VSTORE : K_VLOAD;

    wire last_instr = (pc + 1'b1 == inst_count);

    // ---------------- combinational control ----------------
    logic       adv;          // instruction finished: move to the next one
    logic       fail;
    logic [2:0] fail_code;
    logic [2:0] next_state;

    always_comb begin
        cfg_we     = 1'b0;
        issue_req  = 1'b0;
        adv        = 1'b0;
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
                    if (is_set) begin
                        cfg_we = 1'b1;
                        adv    = 1'b1;
                    end else begin
                        case (opcode)
                            OP_VLOAD,
                            OP_VLOAD_PAIR,
                            OP_VSTORE: next_state = S_ISSUE;
                            OP_WAIT:   next_state = S_WAIT;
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

                S_WAIT: begin
                    if (f_mode ? (!wait_pending && !wait_busy) : wait_ready)
                        adv = 1'b1;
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
                    state <= next_state;                         // S_EXEC
                end

                default: begin
                    // S_EXEC / S_ISSUE / S_WAIT / S_DRAIN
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
                    end
                end
            endcase
        end
    end

endmodule
