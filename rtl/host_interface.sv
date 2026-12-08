`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// host_interface: everything the ARM (PS) sees of the processor.
//
//   - AXI4-Lite slave (write and read channel, single beat)
//   - control / status registers (block 0)
//   - instruction memory the PS loads before START (block 1)
//
// Address map: addr[15:11] picks a 2 KB block, addr[10:2] the 32-bit word inside it.
//   block 0, CSRs:
//     0x80  PROC_CTRL        bit0 = START, bit1 = GO, bit3 = CLR_ERR (all self-clearing, write 1)
//     0x84  PROC_STATUS      bit0 = IDLE, bit1 = BUSY, bit2 = DONE, bit3 = ERROR (read-only)
//     0x88  PROC_INST_COUNT  number of valid instructions (R/W, 0..INSTRUCTION_COUNT)
//     0x8C  PROC_PC          current program counter (read-only)
//     0x90  PROC_ERR_CODE    1 illegal opcode, 2 bad descriptor, 3 DMA error, 4 bad transfer size,
//                            5 INST_COUNT too large (read-only)
//     every other word reads 0, writes to it are ignored
//   block 1, instruction memory: word i = instruction i (R/W). Writes are whole-word only and are
//     ignored while the processor is busy (the program is frozen while it runs).
//
// The instruction memory is a block RAM (blk_mem_gen_3: simple dual port, 512 x 32, 1 cycle read latency, so
// INSTRUCTION_COUNT must be 512). Port A takes the AXI-Lite writes, port B is read:
//   - while a program runs (proc_busy) port B belongs to the decoder: instr_data is valid one cycle after instr_addr;
//   - otherwise port B serves the AXI-Lite read-back of the instruction window (one extra cycle before rvalid).
// A read-back of the instruction window while a program runs returns 0.
//////////////////////////////////////////////////////////////////////////////////
module host_interface #(
    parameter C_S_AXI_ADDR_WIDTH = 16,
    parameter C_S_AXI_DATA_WIDTH = 32,
    parameter INSTRUCTION_COUNT  = 512,                      // instruction slots: the BRAM is 512 deep (the window is 2 KB)
    parameter CNT_W              = 10                        // width of inst_count / pc (0..512)
)(
    input  wire                              clk,
    input  wire                              rst_n,

    // ---------------- AXI4-Lite SLAVE ----------------
    input  wire [C_S_AXI_ADDR_WIDTH-1:0]     s_axi_awaddr,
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
    input  wire                              s_axi_arvalid,
    output wire                              s_axi_arready,

    output wire [C_S_AXI_DATA_WIDTH-1:0]     s_axi_rdata,
    output wire [1:0]                        s_axi_rresp,
    output wire                              s_axi_rvalid,
    input  wire                              s_axi_rready,

    // ---------------- to / from the decoder ----------------
    output wire                              proc_start,     // pulses from a PROC_CTRL write
    output wire                              proc_go,
    output wire                              proc_clr_err,
    output wire [CNT_W-1:0]                  inst_count,     // program length

    input  wire                              proc_busy,
    input  wire                              proc_done,
    input  wire                              proc_error,
    input  wire [2:0]                        proc_err_code,
    input  wire [CNT_W-1:0]                  proc_pc,

    input  wire [$clog2(INSTRUCTION_COUNT)-1:0] instr_addr,  // instruction fetch
    output wire [C_S_AXI_DATA_WIDTH-1:0]     instr_data
);

    // ------------------------------------------------------------------
    // address map
    // ------------------------------------------------------------------
    localparam BLOCK_SEL_LSB = 11;                           // 2 KB blocks
    localparam BLOCK_CSR     = 1'd0;
    localparam BLOCK_INSTR   = 1'd1;
    localparam WORD_IDX_W    = BLOCK_SEL_LSB - 2;            // 9: word index within a block
    localparam INSTR_IDX_W   = $clog2(INSTRUCTION_COUNT);

    localparam [WORD_IDX_W-1:0] CSR_PROC_CTRL       = 'd32;  // 0x80
    localparam [WORD_IDX_W-1:0] CSR_PROC_STATUS     = 'd33;  // 0x84
    localparam [WORD_IDX_W-1:0] CSR_PROC_INST_COUNT = 'd34;  // 0x88
    localparam [WORD_IDX_W-1:0] CSR_PROC_PC         = 'd35;  // 0x8C
    localparam [WORD_IDX_W-1:0] CSR_PROC_ERR_CODE   = 'd36;  // 0x90

    // ------------------------------------------------------------------
    // write channel
    // ------------------------------------------------------------------
    reg       axi_awready, axi_wready, axi_bvalid;
    reg [1:0] axi_bresp;

    wire                                        wr_en       = axi_wready && s_axi_wvalid && axi_awready && s_axi_awvalid;
    wire [WORD_IDX_W-1:0]                       waddr_idx   = s_axi_awaddr[BLOCK_SEL_LSB-1:2];
    wire [C_S_AXI_ADDR_WIDTH-BLOCK_SEL_LSB-1:0] waddr_block = s_axi_awaddr[C_S_AXI_ADDR_WIDTH-1:BLOCK_SEL_LSB];

    wire csr_wr_en   = wr_en && (waddr_block == BLOCK_CSR);
    wire instr_wr_en = wr_en && (waddr_block == BLOCK_INSTR)
                             && (waddr_idx < INSTRUCTION_COUNT)
                             && (&s_axi_wstrb)               // whole-word writes only
                             && !proc_busy;                  // program is frozen while it runs

    assign s_axi_awready = axi_awready;
    assign s_axi_wready  = axi_wready;
    assign s_axi_bresp   = axi_bresp;
    assign s_axi_bvalid  = axi_bvalid;

    // processor control pulses from the PROC_CTRL write
    wire ctrl_wr = csr_wr_en && (waddr_idx == CSR_PROC_CTRL) && s_axi_wstrb[0];
    assign proc_start   = ctrl_wr && s_axi_wdata[0];
    assign proc_go      = ctrl_wr && s_axi_wdata[1];
    assign proc_clr_err = ctrl_wr && s_axi_wdata[3];

    reg [CNT_W-1:0] inst_count_reg;
    assign inst_count = inst_count_reg;

    always @(posedge clk) begin
        if (!rst_n) begin
            axi_awready    <= 1'b0;
            axi_wready     <= 1'b0;
            axi_bvalid     <= 1'b0;
            axi_bresp      <= 2'b00;
            inst_count_reg <= '0;
        end else begin
            // single-beat write handshake
            if (!axi_awready && s_axi_awvalid && s_axi_wvalid) begin
                axi_awready <= 1'b1;
                axi_wready  <= 1'b1;
            end else begin
                axi_awready <= 1'b0;
                axi_wready  <= 1'b0;
            end

            if (csr_wr_en && waddr_idx == CSR_PROC_INST_COUNT)
                inst_count_reg <= s_axi_wdata[CNT_W-1:0];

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
    // instruction memory: no reset (software loads it before START), one word per slot
    // ------------------------------------------------------------------
    // read address decode (used by the BRAM port B mux below and by the read channel)
    wire [WORD_IDX_W-1:0]                       raddr_idx   = s_axi_araddr[BLOCK_SEL_LSB-1:2];
    wire [C_S_AXI_ADDR_WIDTH-BLOCK_SEL_LSB-1:0] raddr_block = s_axi_araddr[C_S_AXI_ADDR_WIDTH-1:BLOCK_SEL_LSB];

    // the BRAM IP is 512 deep
    initial if (INSTRUCTION_COUNT != 512) $error("host_interface: INSTRUCTION_COUNT must be 512 (blk_mem_gen_3 depth)");

    wire [INSTR_IDX_W-1:0] instr_raddr = proc_busy ? instr_addr : raddr_idx[INSTR_IDX_W-1:0];   // port B address

    blk_mem_gen_3 u_instr_mem (
        .clka  (clk),
        .ena   (1'b1),
        .wea   (instr_wr_en),
        .addra (waddr_idx[INSTR_IDX_W-1:0]),
        .dina  (s_axi_wdata),
        .clkb  (clk),
        .enb   (1'b1),
        .addrb (instr_raddr),
        .doutb (instr_data)
    );

    // ------------------------------------------------------------------
    // read channel
    // ------------------------------------------------------------------
    reg                          axi_arready, axi_rvalid;
    reg [C_S_AXI_DATA_WIDTH-1:0] axi_rdata;

    assign s_axi_arready = axi_arready;
    assign s_axi_rvalid  = axi_rvalid;
    assign s_axi_rdata   = axi_rdata;
    assign s_axi_rresp   = 2'b00;

    reg [C_S_AXI_DATA_WIDTH-1:0] rdata_mux;
    always @(*) begin
        rdata_mux = '0;                                      // reserved words and unmapped blocks read as 0
        if (raddr_block == BLOCK_CSR) begin
            case (raddr_idx)
                CSR_PROC_STATUS     : rdata_mux = {{(C_S_AXI_DATA_WIDTH-4){1'b0}}, proc_error, proc_done, proc_busy, !proc_busy};
                CSR_PROC_INST_COUNT : rdata_mux = inst_count_reg;
                CSR_PROC_PC         : rdata_mux = proc_pc;
                CSR_PROC_ERR_CODE   : rdata_mux = proc_err_code;
                default             : ;
            endcase
        end
    end

    // instruction window: the BRAM data arrives one cycle after the address
    wire rd_is_instr = (raddr_block == BLOCK_INSTR) && (raddr_idx < INSTRUCTION_COUNT);
    reg  rd_instr_pend;                                      // an instruction-window read waits for the BRAM

    always @(posedge clk) begin
        if (!rst_n) begin
            axi_arready   <= 1'b0;
            axi_rvalid    <= 1'b0;
            axi_rdata     <= '0;
            rd_instr_pend <= 1'b0;
        end else begin
            if (!axi_arready && s_axi_arvalid) begin
                axi_arready <= 1'b1;
                if (rd_is_instr) begin
                    rd_instr_pend <= 1'b1;                   // rvalid follows when doutb is valid
                end else begin
                    axi_rdata  <= rdata_mux;
                    axi_rvalid <= 1'b1;
                end
            end else begin
                axi_arready <= 1'b0;
                if (rd_instr_pend) begin
                    rd_instr_pend <= 1'b0;
                    axi_rdata     <= proc_busy ? '0 : instr_data;   // the decoder owns port B while a program runs
                    axi_rvalid    <= 1'b1;
                end else if (axi_rvalid && s_axi_rready) begin
                    axi_rvalid <= 1'b0;
                end
            end
        end
    end

endmodule
