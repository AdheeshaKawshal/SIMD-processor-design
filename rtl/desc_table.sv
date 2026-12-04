`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// desc_table: the 16 descriptors (vector / matrix registers) and their status bits.
//
// Fields, written by the SET_* instructions (and by a compute for its result descriptor):
//     ddr_base  DRAM address of the first element       SET_DDR_HI / SET_DDR_LO
//     lbase     BRAM word address of the data           SET_LBASE [15:0]
//     dpool     where a compute writes this result      SET_LBASE [17:16] (00 output buffer, 01 pool A, 10 pool B)
//     stride    DRAM row pitch in words, 0 = contiguous SET_STRIDE
//     rows, cols                                        SET_SHAPE
//     words     footprint = rows * ceil(cols / LANES)   written by the AGU's footprint unit / the DFU
//     pool      pool the data lives in                  written at issue / compute start
// Status bits:
//     valid     set by SET_SHAPE
//     pending   a load is in flight (set at issue, cleared when the buffer is filled)
//     ready     the data is in the BRAM (set at load done / compute done, cleared on re-config / new load)
//     busy      a store is in flight (set at issue, cleared at write done)
//     computing the DFU is producing this descriptor (set at compute start, cleared at done)
//     res       the data is a compute result in the output buffer (VSTORE reads it there)
//     sbusy     the footprint is still being computed
//
// The table only stores and answers; the decisions are made by the AGU (issue) and the DFU (compute).
// Write events that hit the same bit in the same cycle resolve in the order of the code below (the later wins).
//////////////////////////////////////////////////////////////////////////////////
module desc_table #(
    parameter ADDR_WIDTH     = 32,
    parameter DESC_ID_W      = 4,
    parameter MEM_ADDR_WIDTH = 10,
    parameter WORDS_W        = MEM_ADDR_WIDTH + 1
)(
    input  logic                        clk,
    input  logic                        rst_n,
    input  logic                        flags_clr,       // new program: clear pending / ready / busy / computing

    // ---------------- SET_* writes (from the decoder) ----------------
    input  logic                        cfg_we,
    input  logic [DESC_ID_W-1:0]        cfg_desc,
    input  logic [2:0]                  cfg_field,       // FIELD_*
    input  logic [15:0]                 cfg_value,
    input  logic [1:0]                  cfg_dpool,
    input  logic [10:0]                 cfg_rows,
    input  logic [10:0]                 cfg_cols,

    // ---------------- matmul result sizing (from the DFU) ----------------
    input  logic                        sz_go,
    input  logic [DESC_ID_W-1:0]        sz_dst,
    input  logic [10:0]                 sz_rows,
    input  logic [10:0]                 sz_cols,

    // ---------------- footprint result (from the AGU's footprint unit) ----------------
    input  logic                        fp_done,
    input  logic [DESC_ID_W-1:0]        fp_id,
    input  logic [WORDS_W-1:0]          fp_words,

    // ---------------- load / store issued (from the AGU) ----------------
    input  logic                        go_a,            // load into pool A
    input  logic [DESC_ID_W-1:0]        go_a_id,
    input  logic                        go_b,            // load into pool B
    input  logic [DESC_ID_W-1:0]        go_b_id,
    input  logic                        go_s,            // store
    input  logic [DESC_ID_W-1:0]        go_s_id,

    // ---------------- transfer finished (from the AGU) ----------------
    input  logic                        fin_a,           // last row of the load into pool A is in the buffer
    input  logic [DESC_ID_W-1:0]        fin_a_id,
    input  logic                        fin_b,
    input  logic [DESC_ID_W-1:0]        fin_b_id,
    input  logic                        fin_s,           // last row of the store is written
    input  logic [DESC_ID_W-1:0]        fin_s_id,

    // ---------------- compute accepted / finished (from the DFU) ----------------
    input  logic                        dfu_go,
    input  logic [DESC_ID_W-1:0]        dfu_go_dst,
    input  logic [10:0]                 dfu_go_rows,
    input  logic [10:0]                 dfu_go_cols,
    input  logic [WORDS_W-1:0]          dfu_go_words,
    input  logic                        dfu_done,
    input  logic [DESC_ID_W-1:0]        dfu_done_dst,

    // ---------------- read port: DFU srcA ----------------
    input  logic [DESC_ID_W-1:0]        look_a,
    output logic                        la_valid,
    output logic                        la_ready,
    output logic                        la_pending,
    output logic                        la_sbusy,
    output logic                        la_computing,
    output logic [1:0]                  la_pool,
    output logic [MEM_ADDR_WIDTH-1:0]   la_base,
    output logic [10:0]                 la_rows,
    output logic [10:0]                 la_cols,
    output logic [WORDS_W-1:0]          la_words,

    // ---------------- read port: DFU srcB ----------------
    input  logic [DESC_ID_W-1:0]        look_b,
    output logic                        lb_valid,
    output logic                        lb_ready,
    output logic                        lb_pending,
    output logic                        lb_sbusy,
    output logic                        lb_computing,
    output logic [1:0]                  lb_pool,
    output logic [MEM_ADDR_WIDTH-1:0]   lb_base,
    output logic [10:0]                 lb_rows,
    output logic [10:0]                 lb_cols,
    output logic [WORDS_W-1:0]          lb_words,

    // ---------------- read port: DFU dst ----------------
    input  logic [DESC_ID_W-1:0]        look_d,
    output logic                        ld_pending,
    output logic                        ld_busy,
    output logic                        ld_sbusy,
    output logic [15:0]                 ld_lbase,
    output logic [1:0]                  ld_dpool,
    output logic [WORDS_W-1:0]          ld_words,

    // ---------------- read port: issue, descriptor A (VLOAD / VSTORE / pool-A descriptor of a pair) ----------------
    input  logic [DESC_ID_W-1:0]        issue_desc_a,
    output logic                        ia_valid,
    output logic                        ia_ready,
    output logic                        ia_sbusy,
    output logic                        ia_computing,
    output logic                        ia_res,
    output logic [MEM_ADDR_WIDTH-1:0]   ia_base,
    output logic [10:0]                 ia_rows,
    output logic [10:0]                 ia_cols,
    output logic [WORDS_W-1:0]          ia_words,
    output logic [15:0]                 ia_stride,
    output logic [ADDR_WIDTH-1:0]       ia_ddr,

    // ---------------- read port: issue, descriptor B (pool-B descriptor of a pair) ----------------
    input  logic [DESC_ID_W-1:0]        issue_desc_b,
    output logic                        ib_valid,
    output logic                        ib_sbusy,
    output logic                        ib_computing,
    output logic [MEM_ADDR_WIDTH-1:0]   ib_base,
    output logic [10:0]                 ib_rows,
    output logic [10:0]                 ib_cols,
    output logic [WORDS_W-1:0]          ib_words,
    output logic [15:0]                 ib_stride,
    output logic [ADDR_WIDTH-1:0]       ib_ddr,

    // ---------------- read port: WAIT ----------------
    input  logic [DESC_ID_W-1:0]        wait_desc,
    output logic                        wait_ready,
    output logic                        wait_pending,
    output logic                        wait_busy
);

    // cfg_field encoding, equal to opcode[2:0] of the SET_* instructions (keep in sync with decoder.sv)
    localparam [2:0] FIELD_DDR_HI   = 3'd0;
    localparam [2:0] FIELD_DDR_LO   = 3'd1;
    localparam [2:0] FIELD_LBASE    = 3'd2;
    localparam [2:0] FIELD_STRIDE   = 3'd3;
    localparam [2:0] FIELD_SHAPE    = 3'd4;

    // pool encoding (keep in sync with AGU.sv and DFU.sv)
    localparam [1:0] POOL_A         = 2'b00;
    localparam [1:0] POOL_B         = 2'b01;
    localparam [1:0] POOL_RESULT    = 2'b10;

    localparam NUM_DESC = 1 << DESC_ID_W;

    logic [ADDR_WIDTH-1:0] desc_ddr_base [0:NUM_DESC-1];
    logic [15:0]           desc_lbase    [0:NUM_DESC-1];
    logic [15:0]           desc_stride   [0:NUM_DESC-1];
    logic [1:0]            desc_pool     [0:NUM_DESC-1];
    logic [1:0]            desc_dpool    [0:NUM_DESC-1];
    logic [10:0]           desc_rows     [0:NUM_DESC-1];
    logic [10:0]           desc_cols     [0:NUM_DESC-1];
    logic [WORDS_W-1:0]    desc_words    [0:NUM_DESC-1];

    logic [NUM_DESC-1:0]   desc_valid, desc_pending, desc_ready, desc_busy, desc_computing;
    logic [NUM_DESC-1:0]   desc_res, desc_sbusy;

    // ------------------------------------------------------------------
    // read ports
    // ------------------------------------------------------------------
    assign la_valid     = desc_valid[look_a];
    assign la_ready     = desc_ready[look_a];
    assign la_pending   = desc_pending[look_a];
    assign la_sbusy     = desc_sbusy[look_a];
    assign la_computing = desc_computing[look_a];
    assign la_pool      = desc_pool[look_a];
    assign la_base      = desc_lbase[look_a][MEM_ADDR_WIDTH-1:0];
    assign la_rows      = desc_rows[look_a];
    assign la_cols      = desc_cols[look_a];
    assign la_words     = desc_words[look_a];

    assign lb_valid     = desc_valid[look_b];
    assign lb_ready     = desc_ready[look_b];
    assign lb_pending   = desc_pending[look_b];
    assign lb_sbusy     = desc_sbusy[look_b];
    assign lb_computing = desc_computing[look_b];
    assign lb_pool      = desc_pool[look_b];
    assign lb_base      = desc_lbase[look_b][MEM_ADDR_WIDTH-1:0];
    assign lb_rows      = desc_rows[look_b];
    assign lb_cols      = desc_cols[look_b];
    assign lb_words     = desc_words[look_b];

    assign ld_pending   = desc_pending[look_d];
    assign ld_busy      = desc_busy[look_d];
    assign ld_sbusy     = desc_sbusy[look_d];
    assign ld_lbase     = desc_lbase[look_d];
    assign ld_dpool     = desc_dpool[look_d];
    assign ld_words     = desc_words[look_d];

    assign ia_valid     = desc_valid[issue_desc_a];
    assign ia_ready     = desc_ready[issue_desc_a];
    assign ia_sbusy     = desc_sbusy[issue_desc_a];
    assign ia_computing = desc_computing[issue_desc_a];
    assign ia_res       = desc_res[issue_desc_a];
    assign ia_base      = desc_lbase[issue_desc_a][MEM_ADDR_WIDTH-1:0];
    assign ia_rows      = desc_rows[issue_desc_a];
    assign ia_cols      = desc_cols[issue_desc_a];
    assign ia_words     = desc_words[issue_desc_a];
    assign ia_stride    = desc_stride[issue_desc_a];
    assign ia_ddr       = desc_ddr_base[issue_desc_a];

    assign ib_valid     = desc_valid[issue_desc_b];
    assign ib_sbusy     = desc_sbusy[issue_desc_b];
    assign ib_computing = desc_computing[issue_desc_b];
    assign ib_base      = desc_lbase[issue_desc_b][MEM_ADDR_WIDTH-1:0];
    assign ib_rows      = desc_rows[issue_desc_b];
    assign ib_cols      = desc_cols[issue_desc_b];
    assign ib_words     = desc_words[issue_desc_b];
    assign ib_stride    = desc_stride[issue_desc_b];
    assign ib_ddr       = desc_ddr_base[issue_desc_b];

    assign wait_ready   = desc_ready[wait_desc];
    assign wait_pending = desc_pending[wait_desc];
    assign wait_busy    = desc_busy[wait_desc] || desc_computing[wait_desc];

    // ------------------------------------------------------------------
    // writes
    // ------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            for (int d = 0; d < NUM_DESC; d = d + 1) begin
                desc_ddr_base[d] <= '0;
                desc_lbase[d]    <= '0;
                desc_stride[d]   <= '0;
                desc_pool[d]     <= POOL_A;
                desc_dpool[d]    <= 2'b00;
                desc_rows[d]     <= 11'd1;      // a plain vector has 1 row
                desc_cols[d]     <= '0;
                desc_words[d]    <= '0;
            end
            desc_valid     <= '0;
            desc_res       <= '0;
            desc_pending   <= '0;
            desc_ready     <= '0;
            desc_busy      <= '0;
            desc_computing <= '0;
            desc_sbusy     <= '0;
        end else begin
            // ---- SET_* writes ----
            if (cfg_we) begin
                case (cfg_field)
                    FIELD_DDR_HI:  desc_ddr_base[cfg_desc][ADDR_WIDTH-1:16] <= cfg_value;
                    FIELD_DDR_LO:  desc_ddr_base[cfg_desc][15:0]            <= cfg_value;
                    FIELD_LBASE: begin
                        desc_lbase[cfg_desc]  <= cfg_value;
                        desc_dpool[cfg_desc]  <= cfg_dpool;
                    end
                    FIELD_STRIDE:  desc_stride[cfg_desc]                    <= cfg_value;
                    FIELD_SHAPE: begin
                        desc_rows[cfg_desc]  <= cfg_rows;
                        desc_cols[cfg_desc]  <= cfg_cols;
                        desc_words[cfg_desc] <= '0;
                        desc_valid[cfg_desc] <= 1'b1;
                        desc_res[cfg_desc]   <= 1'b0;     // a new shape: it is no compute result any more
                        desc_sbusy[cfg_desc] <= 1'b1;
                    end
                    default: ;
                endcase
                desc_ready[cfg_desc] <= 1'b0;     // re-configured: old data no longer matches
            end

            // ---- matmul sizing: the result shape is set like a SET_SHAPE ----
            if (sz_go) begin
                desc_rows[sz_dst]  <= sz_rows;
                desc_cols[sz_dst]  <= sz_cols;
                desc_words[sz_dst] <= '0;
                desc_valid[sz_dst] <= 1'b1;
                desc_sbusy[sz_dst] <= 1'b1;
                desc_ready[sz_dst] <= 1'b0;
            end

            // ---- footprint known ----
            if (fp_done) begin
                desc_words[fp_id] <= fp_words;
                desc_sbusy[fp_id] <= 1'b0;
            end

            // ---- transfers finished (a tile is ready only when its last row is in the buffer) ----
            if (fin_a) begin
                desc_pending[fin_a_id] <= 1'b0;
                desc_ready[fin_a_id]   <= 1'b1;
            end
            if (fin_b) begin
                desc_pending[fin_b_id] <= 1'b0;
                desc_ready[fin_b_id]   <= 1'b1;
            end
            if (fin_s)
                desc_busy[fin_s_id]    <= 1'b0;

            // ---- load / store issued ----
            if (go_a) begin
                desc_pool[go_a_id]     <= POOL_A;
                desc_res[go_a_id]      <= 1'b0;
                desc_pending[go_a_id]  <= 1'b1;
                desc_ready[go_a_id]    <= 1'b0;
            end
            if (go_b) begin
                desc_pool[go_b_id]     <= POOL_B;
                desc_res[go_b_id]      <= 1'b0;
                desc_pending[go_b_id]  <= 1'b1;
                desc_ready[go_b_id]    <= 1'b0;
            end
            if (go_s)
                desc_busy[go_s_id]     <= 1'b1;

            // ---- compute (DFU): dst becomes a result descriptor (its base is its own SET_LBASE) ----
            if (dfu_go) begin
                // destination pool 00 (SET_LBASE [17:16]): the result is in the output buffer (VSTORE reads it
                // there); 01 / 10: it is written only into input buffer A / B, the descriptor then lives in that
                // pool and cannot be stored
                desc_res[dfu_go_dst]        <= (desc_dpool[dfu_go_dst] == 2'b00);
                desc_pool[dfu_go_dst]       <= (desc_dpool[dfu_go_dst] == 2'b01) ? POOL_A :
                                               (desc_dpool[dfu_go_dst] == 2'b10) ? POOL_B : POOL_RESULT;
                desc_rows[dfu_go_dst]       <= dfu_go_rows;
                desc_cols[dfu_go_dst]       <= dfu_go_cols;
                desc_words[dfu_go_dst]      <= dfu_go_words;
                desc_valid[dfu_go_dst]      <= 1'b1;
                desc_computing[dfu_go_dst]  <= 1'b1;
                desc_ready[dfu_go_dst]      <= 1'b0;
            end
            if (dfu_done) begin
                desc_computing[dfu_done_dst] <= 1'b0;
                desc_ready[dfu_done_dst]     <= 1'b1;
            end

            // ---- new program: forget any in-flight state from an aborted run ----
            if (flags_clr) begin
                desc_pending   <= '0;
                desc_ready     <= '0;
                desc_busy      <= '0;
                desc_computing <= '0;
            end
        end
    end

endmodule
