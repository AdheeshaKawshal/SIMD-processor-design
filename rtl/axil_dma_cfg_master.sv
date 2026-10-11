`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Module Name: axil_dma_cfg_master
//
// AXI4-Lite MASTER that programs one "register-mode" DMA controller
// (e.g. Xilinx AXI DMA in Register Direct Mode, one channel).
//
// On a rising edge of `start` it writes CR (run/enable), then the
// address register (SA for MM2S / DA for S2MM), then the LENGTH
// register (which kicks off the transfer on this class of IP), and
// finally polls the status register until DONE or ERROR.
//////////////////////////////////////////////////////////////////////////////////

module axil_dma_cfg_master #(
    parameter C_M_AXI_ADDR_WIDTH = 32,
    parameter C_M_AXI_DATA_WIDTH = 32,
    parameter [C_M_AXI_ADDR_WIDTH-1:0] CR_OFFSET      = 32'h00,
    parameter [C_M_AXI_ADDR_WIDTH-1:0] SR_OFFSET      = 32'h04,
    parameter [C_M_AXI_ADDR_WIDTH-1:0] ADDR_REG_OFFSET = 32'h18,
    parameter [C_M_AXI_ADDR_WIDTH-1:0] LEN_REG_OFFSET  = 32'h28,
    parameter [C_M_AXI_DATA_WIDTH-1:0] CR_RUN_VALUE    = 32'h00000001,
    parameter [C_M_AXI_DATA_WIDTH-1:0] SR_DONE_MASK    = 32'h00000002,
    parameter [C_M_AXI_DATA_WIDTH-1:0] SR_ERR_MASK     = 32'h00000770
)(
    input  logic                           clk,
    input  logic                           rst_n,

    // control/status from the local register file
    input  logic                           start,      // pulse: begin programming the DMA
    input  logic [C_M_AXI_ADDR_WIDTH-1:0]   dram_addr,  // SRC (read DMA) or DST (write DMA) address
    input  logic [C_M_AXI_DATA_WIDTH-1:0]   length,
    output logic                           busy,
    output logic                           done,       // 1-cycle pulse
    output logic                           error,
    output logic  [C_M_AXI_DATA_WIDTH-1:0]   status_reg, // last SR value read back
    output logic [2:0]                      dbg_state,  // FSM state, for software debug dumps

    // AXI4-Lite master port to the DMA controller's own AXI-Lite slave
    output logic  [C_M_AXI_ADDR_WIDTH-1:0]   m_axi_awaddr,
    output logic                           m_axi_awvalid,
    input  logic                           m_axi_awready,

    output logic  [C_M_AXI_DATA_WIDTH-1:0]   m_axi_wdata,
    output logic  [(C_M_AXI_DATA_WIDTH/8)-1:0] m_axi_wstrb,
    output logic                           m_axi_wvalid,
    input  logic                           m_axi_wready,

    input  logic [1:0]                      m_axi_bresp,
    input  logic                           m_axi_bvalid,
    output logic                           m_axi_bready,

    output logic  [C_M_AXI_ADDR_WIDTH-1:0]   m_axi_araddr,
    output logic                           m_axi_arvalid,
    input  logic                           m_axi_arready,

    input  logic [C_M_AXI_DATA_WIDTH-1:0]   m_axi_rdata,
    input  logic [1:0]                      m_axi_rresp,
    input  logic                           m_axi_rvalid,
    output logic                           m_axi_rready
);

    // dbg_state encoding: 0=IDLE 1=WRITE_AW 2=WRITE_W 3=WRITE_B
    //                     4=READ_AR 5=READ_R(polling SR) 6=DONE 7=ERROR
    localparam [2:0] S_IDLE     = 3'd0,
                      S_WRITE_AW = 3'd1,
                      S_WRITE_W  = 3'd2,
                      S_WRITE_B  = 3'd3,
                      S_READ_AR  = 3'd4,
                      S_READ_R   = 3'd5,
                      S_DONE     = 3'd6,
                      S_ERROR    = 3'd7;

    logic [2:0] state;
    logic [1:0] field_idx; // 0=CR, 1=ADDR, 2=LEN

    assign dbg_state = state;

    logic [C_M_AXI_ADDR_WIDTH-1:0] wr_addr_c;
    logic [C_M_AXI_DATA_WIDTH-1:0] wr_data_c;

    always_comb begin
        case (field_idx)
            2'd0: begin wr_addr_c = CR_OFFSET;       wr_data_c = CR_RUN_VALUE; end
            2'd1: begin wr_addr_c = ADDR_REG_OFFSET; wr_data_c = dram_addr;    end
            default: begin wr_addr_c = LEN_REG_OFFSET; wr_data_c = length;     end
        endcase
    end

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            state         <= S_IDLE;
            field_idx     <= 2'd0;
            busy          <= 1'b0;
            done          <= 1'b0;
            error         <= 1'b0;
            status_reg    <= '0;
            m_axi_awaddr  <= '0;
            m_axi_awvalid <= 1'b0;
            m_axi_wdata   <= '0;
            m_axi_wstrb   <= '1;
            m_axi_wvalid  <= 1'b0;
            m_axi_bready  <= 1'b0;
            m_axi_araddr  <= '0;
            m_axi_arvalid <= 1'b0;
            m_axi_rready  <= 1'b0;
        end else begin
            done <= 1'b0;

            case (state)
                S_IDLE: begin
                    error <= 1'b0;
                    if (start) begin
                        busy          <= 1'b1;
                        field_idx     <= 2'd0;
                        // first write is always CR; wr_addr_c / wr_data_c still follow the
                        // previous transfer's field_idx here, so use the CR values directly
                        m_axi_awaddr  <= CR_OFFSET;
                        m_axi_awvalid <= 1'b1;
                        m_axi_wdata   <= CR_RUN_VALUE;
                        m_axi_wvalid  <= 1'b1;
                        state         <= S_WRITE_AW;
                    end
                end

                S_WRITE_AW: begin
                    if (m_axi_awready) m_axi_awvalid <= 1'b0;
                    if (m_axi_wready)  m_axi_wvalid  <= 1'b0;
                    if ((m_axi_awready || !m_axi_awvalid) &&
                        (m_axi_wready  || !m_axi_wvalid)) begin
                        m_axi_bready <= 1'b1;
                        state        <= S_WRITE_B;
                    end
                end

                S_WRITE_B: begin
                    if (m_axi_bvalid) begin
                        m_axi_bready <= 1'b0;
                        if (m_axi_bresp != 2'b00) begin
                            busy  <= 1'b0;
                            error <= 1'b1;
                            state <= S_ERROR;
                        end else if (field_idx == 2'd2) begin
                            m_axi_araddr  <= SR_OFFSET;
                            m_axi_arvalid <= 1'b1;
                            state         <= S_READ_AR;
                        end else begin
                            field_idx     <= field_idx + 2'd1;
                            m_axi_awaddr  <= (field_idx == 2'd0) ? ADDR_REG_OFFSET : LEN_REG_OFFSET;
                            m_axi_wdata   <= (field_idx == 2'd0) ? dram_addr       : length;
                            m_axi_awvalid <= 1'b1;
                            m_axi_wvalid  <= 1'b1;
                            state         <= S_WRITE_AW;
                        end
                    end
                end

                S_READ_AR: begin
                    if (m_axi_arready) begin
                        m_axi_arvalid <= 1'b0;
                        m_axi_rready  <= 1'b1;
                        state         <= S_READ_R;
                    end
                end

                S_READ_R: begin
                    if (m_axi_rvalid) begin
                        m_axi_rready <= 1'b0;
                        status_reg   <= m_axi_rdata;
                        if (m_axi_rresp != 2'b00) begin
                            busy  <= 1'b0;
                            error <= 1'b1;
                            state <= S_ERROR;
                        end else if (m_axi_rdata & SR_ERR_MASK) begin
                            busy  <= 1'b0;
                            error <= 1'b1;
                            state <= S_ERROR;
                        end else if (m_axi_rdata & SR_DONE_MASK) begin
                            busy  <= 1'b0;
                            done  <= 1'b1;
                            state <= S_DONE;
                        end else begin
                            m_axi_araddr  <= SR_OFFSET;
                            m_axi_arvalid <= 1'b1;
                            state         <= S_READ_AR;
                        end
                    end
                end

                S_DONE: begin
                    state <= S_IDLE;
                end

                S_ERROR: begin
                    state <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
