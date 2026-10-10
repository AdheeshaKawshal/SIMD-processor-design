`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Module Name: SIMD_wrapper
//
// AXI4-Lite SLAVE register file (software-facing) that holds source/
// destination address, length, control/status for two DMA channels
// (DRAM->SIMD read channel, SIMD->DRAM write channel), an opcode/operand
// pair for a scalar-vector ALU op, and drives:
//   - two AXI4-Lite MASTER ports that program the "register mode" DMA
//     controllers (e.g. Xilinx AXI DMA in Register Direct Mode)
//   - the memory_design block (input_buffer / output_buffer + their
//     AXI4-Stream ports, which connect to the MM2S/S2MM data side of
//     the same two DMA controllers)
//
// Pipeline, kicked off entirely by one RD_CONTROL.START write once
// RD_SRC_ADDR/RD_LENGTH/WR_DST_ADDR/WR_LENGTH are set:
//   1. rd_start_sw  -> read DMA cfg master begins MM2S transfer, and
//                      memory_design arms to accept that many words on
//                      its S_AXIS (into input_buffer).
//   2. in_xfer_done -> copy engine starts: out[i] = in[i]
//                      for i in [0, RD_LENGTH/8), copied into
//                      output_buffer.
//   3. compute_done -> memory_design arms to drain output_buffer on its
//                      M_AXIS, and the write DMA cfg master begins the
//                      S2MM transfer to WR_DST_ADDR.
//
// The two DMA cfg masters and the input_buffer/output_buffer sides of
// memory_design are each fully independent of one another: every
// channel/buffer runs its own self-contained FSM and only ever reacts
// to the single start/done pulse handed to it by the stage before it.
//
// Register map (word addressed, byte offsets, 32-bit regs):
//   0x00  RD_CONTROL      bit0 = START (self-clearing once accepted)
//   0x04  RD_SRC_ADDR     DRAM source address for the read (MM2S) DMA
//   0x08  RD_LENGTH       transfer length in bytes
//   0x0C  RD_STATUS       bit0=DONE, bit1=BUSY, bit2=ERROR (read-only)
//   0x10  WR_CONTROL      bit0 = START (self-clearing once accepted)
//   0x14  WR_DST_ADDR     DRAM destination address for the write (S2MM) DMA
//   0x18  WR_LENGTH       transfer length in bytes
//   0x1C  WR_STATUS       bit0=DONE, bit1=BUSY, bit2=ERROR (read-only)
//   0x20  COMPUTE_STATUS  bit0=DONE, bit1=BUSY (read-only)
//   0x24  RD_DMA_SR / 0x28 WR_DMA_SR / 0x2C DEBUG_STATUS (read-only, debug)
//   0x40..0x5C  RX_CAPTURE[0..7]  low 32 bits of the first 8 S_AXIS beats
//                                 (regs 16..23, read-only, cleared on START)
//////////////////////////////////////////////////////////////////////////////////

module SIMD_wrapper #(
    parameter C_S_AXI_ADDR_WIDTH = 7,   // enough for 32 word registers (128 bytes)
    parameter C_S_AXI_DATA_WIDTH = 32,
    parameter C_M_AXI_ADDR_WIDTH = 32,
    parameter C_M_AXI_DATA_WIDTH = 32,
    parameter MEM_ADDR_WIDTH     = 10,  // input_buffer/output_buffer depth = 2**MEM_ADDR_WIDTH words
    parameter MEM_DATA_WIDTH     = 64,
    parameter MEM_KEEP_WIDTH     = MEM_DATA_WIDTH/8
)(
    input  wire                              s_axi_aclk,
    input  wire                              s_axi_aresetn,

    // ---------------- AXI4-Lite SLAVE: config register file -----------------
    input  wire [C_S_AXI_ADDR_WIDTH-1:0]     s_axi_awaddr,
    input  wire [2:0]                        s_axi_awprot,
    input  wire                              s_axi_awvalid,
    output wire                              s_axi_awready,

    input  wire [C_S_AXI_DATA_WIDTH-1:0]     s_axi_wdata,
    input  wire [(C_S_AXI_DATA_WIDTH/8)-1:0] s_axi_wstrb,
    input  wire                              s_axi_wvalid,
    output wire                              s_axi_wready,

    output wire [1:0]                        s_axi_bresp,
    output wire                              s_axi_bvalid,
    input  wire                              s_axi_bready,

    input  wire [C_S_AXI_ADDR_WIDTH-1:0]     s_axi_araddr,
    input  wire [2:0]                        s_axi_arprot,
    input  wire                              s_axi_arvalid,
    output wire                              s_axi_arready,

    output wire [C_S_AXI_DATA_WIDTH-1:0]     s_axi_rdata,
    output wire [1:0]                        s_axi_rresp,
    output wire                              s_axi_rvalid,
    input  wire                              s_axi_rready,

    // ------------- AXI4-Lite MASTER: read (MM2S) DMA controller -------------
    output wire [C_M_AXI_ADDR_WIDTH-1:0]     m_axi_rd_awaddr,
    output wire                              m_axi_rd_awvalid,
    input  wire                              m_axi_rd_awready,

    output wire [C_M_AXI_DATA_WIDTH-1:0]     m_axi_rd_wdata,
    output wire [(C_M_AXI_DATA_WIDTH/8)-1:0] m_axi_rd_wstrb,
    output wire                              m_axi_rd_wvalid,
    input  wire                              m_axi_rd_wready,

    input  wire [1:0]                        m_axi_rd_bresp,
    input  wire                              m_axi_rd_bvalid,
    output wire                              m_axi_rd_bready,

    output wire [C_M_AXI_ADDR_WIDTH-1:0]     m_axi_rd_araddr,
    output wire                              m_axi_rd_arvalid,
    input  wire                              m_axi_rd_arready,

    input  wire [C_M_AXI_DATA_WIDTH-1:0]     m_axi_rd_rdata,
    input  wire [1:0]                        m_axi_rd_rresp,
    input  wire                              m_axi_rd_rvalid,
    output wire                              m_axi_rd_rready,

    // ---- AXI4-Stream SLAVE: data side of the read (MM2S) DMA -> input_buffer
    input  wire [MEM_DATA_WIDTH-1:0]         s_axis_rd_tdata,
    input  wire [MEM_KEEP_WIDTH-1:0]         s_axis_rd_tkeep,
    input  wire                              s_axis_rd_tvalid,
    output wire                              s_axis_rd_tready,
    input  wire                              s_axis_rd_tlast,

    // ------------- AXI4-Lite MASTER: write (S2MM) DMA controller ------------
    output wire [C_M_AXI_ADDR_WIDTH-1:0]     m_axi_wr_awaddr,
    output wire                              m_axi_wr_awvalid,
    input  wire                              m_axi_wr_awready,

    output wire [C_M_AXI_DATA_WIDTH-1:0]     m_axi_wr_wdata,
    output wire [(C_M_AXI_DATA_WIDTH/8)-1:0] m_axi_wr_wstrb,
    output wire                              m_axi_wr_wvalid,
    input  wire                              m_axi_wr_wready,

    input  wire [1:0]                        m_axi_wr_bresp,
    input  wire                              m_axi_wr_bvalid,
    output wire                              m_axi_wr_bready,

    output wire [C_M_AXI_ADDR_WIDTH-1:0]     m_axi_wr_araddr,
    output wire                              m_axi_wr_arvalid,
    input  wire                              m_axi_wr_arready,

    input  wire [C_M_AXI_DATA_WIDTH-1:0]     m_axi_wr_rdata,
    input  wire [1:0]                        m_axi_wr_rresp,
    input  wire                              m_axi_wr_rvalid,
    output wire                              m_axi_wr_rready,

    // ---- AXI4-Stream MASTER: data side of the write (S2MM) DMA <- output_buffer
    output wire [MEM_DATA_WIDTH-1:0]         m_axis_wr_tdata,
    output wire [MEM_KEEP_WIDTH-1:0]         m_axis_wr_tkeep,
    output wire                              m_axis_wr_tvalid,
    input  wire                              m_axis_wr_tready,
    output wire                              m_axis_wr_tlast
);

    localparam REG_RD_CONTROL     = 4'd0;
    localparam REG_RD_SRC_ADDR    = 4'd1;
    localparam REG_RD_LENGTH      = 4'd2;
    localparam REG_RD_STATUS      = 4'd3;
    localparam REG_WR_CONTROL     = 4'd4;
    localparam REG_WR_DST_ADDR    = 4'd5;
    localparam REG_WR_LENGTH      = 4'd6;
    localparam REG_WR_STATUS      = 4'd7;
    localparam REG_COMPUTE_STATUS = 4'd8;
    localparam REG_RD_DMA_SR      = 4'd9;   // 0x24 raw SR readback from the read DMA IP (debug)
    localparam REG_WR_DMA_SR      = 4'd10;  // 0x28 raw SR readback from the write DMA IP (debug)
    localparam REG_DEBUG_STATUS   = 4'd11;  // 0x2C internal handshake/FSM snapshot (debug)

    localparam REG_RX_BASE = 16;  // 0x40: regs 16..23 capture first 8 S_AXIS beats
    localparam RX_CAP_N    = 8;

    localparam REG_COUNT = 32;  // total number of registers in the file
    reg [C_S_AXI_DATA_WIDTH-1:0] regs [0:REG_COUNT-1];

    reg [3:0] cap_cnt;          // beats captured so far (0..RX_CAP_N)

    // ------------------------------------------------------------------
    // AXI4-Lite slave write channel
    // ------------------------------------------------------------------
    reg axi_awready, axi_wready, axi_bvalid;
    reg [1:0] axi_bresp;

    wire [4:0] waddr_idx = s_axi_awaddr[6:2];
    wire       wr_en     = axi_wready && s_axi_wvalid && axi_awready && s_axi_awvalid;

    assign s_axi_awready = axi_awready;
    assign s_axi_wready  = axi_wready;
    assign s_axi_bresp   = axi_bresp;
    assign s_axi_bvalid  = axi_bvalid;

    // pulses raised when software writes a 1 to a CONTROL.START bit
    reg rd_start_sw, wr_start_sw;

    // "done" pulses from the DMA config masters, used to update STATUS/clear BUSY
    wire rd_busy, rd_done, rd_error;
    wire wr_busy, wr_done, wr_error;
    wire [C_M_AXI_DATA_WIDTH-1:0] rd_status_reg, wr_status_reg;
    wire [2:0] rd_dbg_state, wr_dbg_state;

    // memory_design <-> compute engine handshake
    wire                        in_xfer_done;
    wire                        out_xfer_done;
    wire                        compute_busy, compute_done;

    // byte length -> word length (MEM_DATA_WIDTH/8 bytes per word)
    wire [MEM_ADDR_WIDTH-1:0] rd_word_len = regs[REG_RD_LENGTH][MEM_ADDR_WIDTH+2:3];
    wire [MEM_ADDR_WIDTH-1:0] wr_word_len = regs[REG_WR_LENGTH][MEM_ADDR_WIDTH+2:3];

    // stage the pipeline automatically: fill -> compute -> drain+write
    wire in_xfer_start  = rd_start_sw;
    wire compute_start  = in_xfer_done;
    wire out_xfer_start = compute_done;
    // kick the write DMA at the same time the output buffer starts draining
    wire wr_start_auto  = compute_done;

    integer i, j;
    always @(posedge s_axi_aclk) begin
        if (!s_axi_aresetn) begin
            cap_cnt     <= 4'd0;
            axi_awready <= 1'b0;
            axi_wready  <= 1'b0;
            axi_bvalid  <= 1'b0;
            axi_bresp   <= 2'b00;
            rd_start_sw <= 1'b0;
            wr_start_sw <= 1'b0;
            for (i = 0; i < REG_COUNT; i = i + 1)
                regs[i] <= '0;
        end else begin
            rd_start_sw <= 1'b0;
            wr_start_sw <= wr_start_auto;

            // single-beat write handshake
            if (!axi_awready && s_axi_awvalid && s_axi_wvalid) begin
                axi_awready <= 1'b1;
                axi_wready  <= 1'b1;
            end else begin
                axi_awready <= 1'b0;
                axi_wready  <= 1'b0;
            end

            if (wr_en) begin
                case (waddr_idx)
                    REG_RD_SRC_ADDR: regs[REG_RD_SRC_ADDR] <= s_axi_wdata;
                    REG_RD_LENGTH:   regs[REG_RD_LENGTH]   <= s_axi_wdata;
                    REG_WR_DST_ADDR: regs[REG_WR_DST_ADDR] <= s_axi_wdata;
                    REG_WR_LENGTH:   regs[REG_WR_LENGTH]   <= s_axi_wdata;
                    default: ; // CONTROL/STATUS regs are handled below (single driver each)
                endcase
            end

            // software requests a START by writing a 1 to bit0 of RD_CONTROL;
            // this alone drives the whole fill->compute->drain+write pipeline
            if (wr_en && waddr_idx == REG_RD_CONTROL && s_axi_wstrb[0] && s_axi_wdata[0])
                rd_start_sw <= 1'b1;

            // RD_CONTROL: START bit is set by software, self-cleared once the config master takes it
            if (rd_busy)
                regs[REG_RD_CONTROL][0] <= 1'b0;
            else if (wr_en && waddr_idx == REG_RD_CONTROL && s_axi_wstrb[0])
                regs[REG_RD_CONTROL][0] <= s_axi_wdata[0];

            // WR_CONTROL: kept writable for status-bit symmetry, but START is driven
            // automatically by wr_start_auto once the compute stage finishes
            if (wr_busy)
                regs[REG_WR_CONTROL][0] <= 1'b0;
            else if (wr_start_auto)
                regs[REG_WR_CONTROL][0] <= 1'b1;
            else if (wr_en && waddr_idx == REG_WR_CONTROL && s_axi_wstrb[0])
                regs[REG_WR_CONTROL][0] <= s_axi_wdata[0];

            // RD_STATUS: live BUSY/ERROR, sticky DONE (cleared when a new START is issued)
            if (wr_en && waddr_idx == REG_RD_CONTROL && s_axi_wstrb[0] && s_axi_wdata[0])
                regs[REG_RD_STATUS] <= {{(C_S_AXI_DATA_WIDTH-3){1'b0}}, rd_error, rd_busy, 1'b0};
            else
                regs[REG_RD_STATUS] <= {{(C_S_AXI_DATA_WIDTH-3){1'b0}}, rd_error, rd_busy, rd_done || regs[REG_RD_STATUS][0]};

            // WR_STATUS: same pattern, keyed off the auto-start pulse instead of a sw write
            if (wr_start_auto)
                regs[REG_WR_STATUS] <= {{(C_S_AXI_DATA_WIDTH-3){1'b0}}, wr_error, wr_busy, 1'b0};
            else
                regs[REG_WR_STATUS] <= {{(C_S_AXI_DATA_WIDTH-3){1'b0}}, wr_error, wr_busy, wr_done || regs[REG_WR_STATUS][0]};

            // COMPUTE_STATUS: sticky DONE, cleared when a new pipeline run starts
            if (rd_start_sw)
                regs[REG_COMPUTE_STATUS] <= {{(C_S_AXI_DATA_WIDTH-2){1'b0}}, compute_busy, 1'b0};
            else
                regs[REG_COMPUTE_STATUS] <= {{(C_S_AXI_DATA_WIDTH-2){1'b0}}, compute_busy, compute_done || regs[REG_COMPUTE_STATUS][0]};

            // RX capture: low 32 bits of the first 8 accepted S_AXIS beats
            // go to regs[16..23]; cleared on every new START
            if (rd_start_sw) begin
                cap_cnt <= 4'd0;
                for (j = 0; j < RX_CAP_N; j = j + 1)
                    regs[REG_RX_BASE + j] <= '0;
            end else if (s_axis_rd_tvalid && s_axis_rd_tready && cap_cnt < RX_CAP_N) begin
                regs[REG_RX_BASE + cap_cnt[2:0]] <= s_axis_rd_tdata[31:0];
                cap_cnt <= cap_cnt + 4'd1;
            end

            // write response
            if (wr_en && !axi_bvalid) begin
                axi_bvalid <= 1'b1;
                axi_bresp  <= 2'b00;
            end else if (s_axi_bready && axi_bvalid) begin
                axi_bvalid <= 1'b0;
            end
        end
    end

    // ------------------------------------------------------------------
    // Debug status snapshot (read-only, 0x2C): a software-visible stand-in
    // for an ILA, since every handshake point worth probing is bundled
    // into one register. bit layout:
    //   0  s_axis_rd_tready   4  rd_busy   8  wr_busy   12 in_xfer_done
    //   1  s_axis_rd_tvalid   5  rd_done   9  wr_done    13 out_xfer_done
    //   2  m_axis_wr_tvalid   6  rd_error 10  wr_error   14 compute_busy
    //   3  m_axis_wr_tready   7  (rsvd)   11  (rsvd)     15 compute_done
    //   [18:16] rd_dbg_state (axil_dma_cfg_master FSM, read DMA)
    //   [22:20] wr_dbg_state (axil_dma_cfg_master FSM, write DMA)
    // ------------------------------------------------------------------
    wire [C_S_AXI_DATA_WIDTH-1:0] debug_status = {
        10'b0,
        wr_dbg_state,                 // [22:20]
        rd_dbg_state,                 // [18:16]
        compute_done, compute_busy, out_xfer_done, in_xfer_done, // [15:12]
        1'b0, wr_error, wr_done, wr_busy,                        // [11:8]
        1'b0, rd_error, rd_done, rd_busy,                        // [7:4]
        m_axis_wr_tready, m_axis_wr_tvalid, s_axis_rd_tvalid, s_axis_rd_tready // [3:0]
    };

    // ------------------------------------------------------------------
    // AXI4-Lite slave read channel
    // ------------------------------------------------------------------
    reg axi_arready, axi_rvalid;
    reg [C_S_AXI_DATA_WIDTH-1:0] axi_rdata;

    assign s_axi_arready = axi_arready;
    assign s_axi_rvalid  = axi_rvalid;
    assign s_axi_rdata   = axi_rdata;
    assign s_axi_rresp   = 2'b00;

    reg [C_S_AXI_DATA_WIDTH-1:0] rdata_mux;
    always @(*) begin
        case (s_axi_araddr[6:2])
            REG_RD_DMA_SR:    rdata_mux = rd_status_reg;
            REG_WR_DMA_SR:    rdata_mux = wr_status_reg;
            REG_DEBUG_STATUS: rdata_mux = debug_status;
            default:          rdata_mux = regs[s_axi_araddr[6:2]];
        endcase
    end

    always @(posedge s_axi_aclk) begin
        if (!s_axi_aresetn) begin
            axi_arready <= 1'b0;
            axi_rvalid  <= 1'b0;
            axi_rdata   <= '0;
        end else begin
            if (!axi_arready && s_axi_arvalid) begin
                axi_arready <= 1'b1;
                axi_rdata   <= rdata_mux;
                axi_rvalid  <= 1'b1;
            end else begin
                axi_arready <= 1'b0;
                if (axi_rvalid && s_axi_rready)
                    axi_rvalid <= 1'b0;
            end
        end
    end

    // ------------------------------------------------------------------
    // memory_design: input_buffer (filled from S_AXIS) / output_buffer
    // (drained to M_AXIS), plus the compute-core side ports used below.
    // ------------------------------------------------------------------
    wire [MEM_ADDR_WIDTH-1:0] core_in_addr;
    wire [MEM_DATA_WIDTH-1:0] core_in_data;
    reg                       core_out_we;
    reg  [MEM_ADDR_WIDTH-1:0] core_out_addr;
    reg  [MEM_DATA_WIDTH-1:0] core_out_data;

    memory_design #(
        .ADDR_WIDTH (MEM_ADDR_WIDTH),
        .DATA_WIDTH (MEM_DATA_WIDTH)
    ) u_memory_design (
        .clk            (s_axi_aclk),
        .rst_n          (s_axi_aresetn),

        .s_axis_tdata   (s_axis_rd_tdata),
        .s_axis_tkeep   (s_axis_rd_tkeep),
        .s_axis_tvalid  (s_axis_rd_tvalid),
        .s_axis_tready  (s_axis_rd_tready),
        .s_axis_tlast   (s_axis_rd_tlast),

        .m_axis_tdata   (m_axis_wr_tdata),
        .m_axis_tkeep   (m_axis_wr_tkeep),
        .m_axis_tvalid  (m_axis_wr_tvalid),
        .m_axis_tready  (m_axis_wr_tready),
        .m_axis_tlast   (m_axis_wr_tlast),

        .in_xfer_len    (rd_word_len),
        .in_xfer_start  (in_xfer_start),
        .in_xfer_done   (in_xfer_done),

        .out_xfer_len   (wr_word_len),
        .out_xfer_start (out_xfer_start),
        .out_xfer_done  (out_xfer_done),

        .core_in_addr   (core_in_addr),
        .core_in_data   (core_in_data),

        .core_out_we    (core_out_we),
        .core_out_addr  (core_out_addr),
        .core_out_data  (core_out_data)
    );

    // ------------------------------------------------------------------
    // Copy engine: out[i] = in[i], for i in [0, rd_word_len)
    // Reads input_buffer via core_in_*, writes output_buffer via core_out_*.
    // ------------------------------------------------------------------
    reg                       c_busy;
    reg  [MEM_ADDR_WIDTH-1:0] c_len;
    reg  [MEM_ADDR_WIDTH-1:0] c_rd_addr;    // next address to issue
    reg  [MEM_ADDR_WIDTH-1:0] c_wr_addr;    // address whose data is valid this cycle
    reg                       c_rd_issued;  // core_in_data is valid for c_wr_addr this cycle

    assign core_in_addr = c_rd_addr;
    assign compute_busy = c_busy;

    reg compute_done_r;
    assign compute_done = compute_done_r;

    always @(posedge s_axi_aclk) begin
        if (!s_axi_aresetn) begin
            c_busy         <= 1'b0;
            c_len          <= '0;
            c_rd_addr      <= '0;
            c_wr_addr      <= '0;
            c_rd_issued    <= 1'b0;
            core_out_we    <= 1'b0;
            core_out_addr  <= '0;
            core_out_data  <= '0;
            compute_done_r <= 1'b0;
        end else begin
            compute_done_r <= 1'b0;
            core_out_we    <= 1'b0;

            if (!c_busy) begin
                if (compute_start) begin
                    if (rd_word_len == '0) begin
                        compute_done_r <= 1'b1; // nothing to compute
                    end else begin
                        c_busy      <= 1'b1;
                        c_len       <= rd_word_len;
                        c_rd_addr   <= '0;
                        c_rd_issued <= 1'b0;
                    end
                end
            end else begin
                // issue the next read address while any remain
                if (c_rd_addr != c_len) begin
                    c_wr_addr   <= c_rd_addr;
                    c_rd_issued <= 1'b1;
                    c_rd_addr   <= c_rd_addr + 1'b1;
                end else begin
                    c_rd_issued <= 1'b0;
                end

                // one cycle later core_in_data is valid for c_wr_addr: compute & write
                if (c_rd_issued) begin
                    core_out_we   <= 1'b1;
                    core_out_addr <= c_wr_addr;
                    core_out_data <= core_in_data;
                    if (c_wr_addr == c_len - 1'b1) begin
                        c_busy         <= 1'b0;
                        compute_done_r <= 1'b1;
                    end
                end
            end
        end
    end

    // ------------------------------------------------------------------
    // DMA config masters: drive the values from the register file out
    // over AXI4-Lite to the read/write DMA controllers' own registers.
    // ------------------------------------------------------------------
    axil_dma_cfg_master #(
        .C_M_AXI_ADDR_WIDTH (C_M_AXI_ADDR_WIDTH),
        .C_M_AXI_DATA_WIDTH (C_M_AXI_DATA_WIDTH),
        .CR_OFFSET          (32'h00),
        .SR_OFFSET          (32'h04),
        .ADDR_REG_OFFSET    (32'h18),
        .LEN_REG_OFFSET     (32'h28)
    ) u_rd_dma_cfg (
        .clk            (s_axi_aclk),
        .rst_n          (s_axi_aresetn),
        .start          (rd_start_sw),
        .dram_addr      (regs[REG_RD_SRC_ADDR]),
        .length         (regs[REG_RD_LENGTH]),
        .busy           (rd_busy),
        .done           (rd_done),
        .error          (rd_error),
        .status_reg     (rd_status_reg),
        .dbg_state      (rd_dbg_state),
        .m_axi_awaddr   (m_axi_rd_awaddr),
        .m_axi_awvalid  (m_axi_rd_awvalid),
        .m_axi_awready  (m_axi_rd_awready),
        .m_axi_wdata    (m_axi_rd_wdata),
        .m_axi_wstrb    (m_axi_rd_wstrb),
        .m_axi_wvalid   (m_axi_rd_wvalid),
        .m_axi_wready   (m_axi_rd_wready),
        .m_axi_bresp    (m_axi_rd_bresp),
        .m_axi_bvalid   (m_axi_rd_bvalid),
        .m_axi_bready   (m_axi_rd_bready),
        .m_axi_araddr   (m_axi_rd_araddr),
        .m_axi_arvalid  (m_axi_rd_arvalid),
        .m_axi_arready  (m_axi_rd_arready),
        .m_axi_rdata    (m_axi_rd_rdata),
        .m_axi_rresp    (m_axi_rd_rresp),
        .m_axi_rvalid   (m_axi_rd_rvalid),
        .m_axi_rready   (m_axi_rd_rready)
    );

    axil_dma_cfg_master #(
        .C_M_AXI_ADDR_WIDTH (C_M_AXI_ADDR_WIDTH),
        .C_M_AXI_DATA_WIDTH (C_M_AXI_DATA_WIDTH),
        .CR_OFFSET          (32'h30),
        .SR_OFFSET          (32'h34),
        .ADDR_REG_OFFSET    (32'h48),
        .LEN_REG_OFFSET     (32'h58)
    ) u_wr_dma_cfg (
        .clk            (s_axi_aclk),
        .rst_n          (s_axi_aresetn),
        .start          (wr_start_sw),
        .dram_addr      (regs[REG_WR_DST_ADDR]),
        .length         (regs[REG_WR_LENGTH]),
        .busy           (wr_busy),
        .done           (wr_done),
        .error          (wr_error),
        .status_reg     (wr_status_reg),
        .dbg_state      (wr_dbg_state),
        .m_axi_awaddr   (m_axi_wr_awaddr),
        .m_axi_awvalid  (m_axi_wr_awvalid),
        .m_axi_awready  (m_axi_wr_awready),
        .m_axi_wdata    (m_axi_wr_wdata),
        .m_axi_wstrb    (m_axi_wr_wstrb),
        .m_axi_wvalid   (m_axi_wr_wvalid),
        .m_axi_wready   (m_axi_wr_wready),
        .m_axi_bresp    (m_axi_wr_bresp),
        .m_axi_bvalid   (m_axi_wr_bvalid),
        .m_axi_bready   (m_axi_wr_bready),
        .m_axi_araddr   (m_axi_wr_araddr),
        .m_axi_arvalid  (m_axi_wr_arvalid),
        .m_axi_arready  (m_axi_wr_arready),
        .m_axi_rdata    (m_axi_wr_rdata),
        .m_axi_rresp    (m_axi_wr_rresp),
        .m_axi_rvalid   (m_axi_wr_rvalid),
        .m_axi_rready   (m_axi_wr_rready)
    );

endmodule
