`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Module Name: SIMD_top
//
// Plain-Verilog top-level wrapper around SIMD_wrapper, meant to be packaged
// as a Vivado IP (Tools -> Create and Package New IP) and dropped into a
// Block Design / IP Integrator canvas. It exposes three AXI4-Lite bus
// interfaces and two AXI4-Stream bus interfaces, auto-detectable by the IP
// packager from the port name prefixes/suffixes:
//
//   S_AXI      (slave)  -> connect to an AXI Interconnect / Zynq PS M_AXI_GP,
//                          software programs the DMA registers through here
//   M_AXI_RD   (master) -> connect to the read (MM2S) DMA controller's
//                          AXI4-Lite config/status slave port
//   M_AXI_WR   (master) -> connect to the write (S2MM) DMA controller's
//                          AXI4-Lite config/status slave port
//   S_AXIS_RD  (slave)  -> connect to the read (MM2S) DMA's AXI4-Stream
//                          master (data) port; fills memory_design's
//                          input_buffer
//   M_AXIS_WR  (master) -> connect to the write (S2MM) DMA's AXI4-Stream
//                          slave (data) port; drained from memory_design's
//                          output_buffer
//
// After packaging, in "Merge changes from File Group" / interface inference,
// confirm Vivado has grouped each set of *_awaddr/*_awvalid/... ports into
// one AXI4LITE interface (S_AXI slave, M_AXI_RD/M_AXI_WR masters) and each
// set of *_tdata/*_tvalid/... ports into an AXI4STREAM interface (S_AXIS_RD
// slave, M_AXIS_WR master). s_axi_aclk/s_axi_aresetn can be associated with
// all five interfaces.
//////////////////////////////////////////////////////////////////////////////////
(* X_INTERFACE_PARAMETER = "FREQ_HZ 50000000" *)
module SIMD_top #(
    parameter C_S_AXI_ADDR_WIDTH = 7,
    parameter C_S_AXI_DATA_WIDTH = 32,
    parameter C_M_AXI_ADDR_WIDTH = 32,
    parameter C_M_AXI_DATA_WIDTH = 32,
    parameter MEM_ADDR_WIDTH     = 10,
    parameter MEM_DATA_WIDTH     = 64,
    parameter MEM_KEEP_WIDTH     = MEM_DATA_WIDTH/8
)(
    input  wire                              s_axi_aclk,
    input  wire                              s_axi_aresetn,

    // ---------------- S_AXI : AXI4-Lite SLAVE (config register file) --------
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

    // ---------------- S_AXIS_RD : AXI4-Stream SLAVE <- read (MM2S) DMA ------
    input  wire                              s_axis_rd_aclk,
    input  wire [MEM_DATA_WIDTH-1:0]         s_axis_rd_tdata,
    input  wire [MEM_KEEP_WIDTH-1:0]         s_axis_rd_tkeep,
    input  wire                              s_axis_rd_tvalid,
    output wire                              s_axis_rd_tready,
    input  wire                              s_axis_rd_tlast,

    // ---------------- M_AXI_RD : AXI4-Lite MASTER -> read (MM2S) DMA --------
    input  wire                              m_axi_rd_aclk,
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

    // ---------------- M_AXI_WR : AXI4-Lite MASTER -> write (S2MM) DMA -------
    input  wire                              m_axi_wr_aclk,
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

    // ---------------- M_AXIS_WR : AXI4-Stream MASTER -> write (S2MM) DMA ----
    input  wire                              m_axis_wr_aclk,
    output wire [MEM_DATA_WIDTH-1:0]         m_axis_wr_tdata,
    output wire [MEM_KEEP_WIDTH-1:0]         m_axis_wr_tkeep,
    output wire                              m_axis_wr_tvalid,
    input  wire                              m_axis_wr_tready,
    output wire                              m_axis_wr_tlast
);

    SIMD_wrapper #(
        .C_S_AXI_ADDR_WIDTH (C_S_AXI_ADDR_WIDTH),
        .C_S_AXI_DATA_WIDTH (C_S_AXI_DATA_WIDTH),
        .C_M_AXI_ADDR_WIDTH (C_M_AXI_ADDR_WIDTH),
        .C_M_AXI_DATA_WIDTH (C_M_AXI_DATA_WIDTH),
        .MEM_ADDR_WIDTH     (MEM_ADDR_WIDTH),
        .MEM_DATA_WIDTH     (MEM_DATA_WIDTH),
        .MEM_KEEP_WIDTH     (MEM_KEEP_WIDTH)
    ) u_simd_wrapper (
        .s_axi_aclk     (s_axi_aclk),
        .s_axi_aresetn  (s_axi_aresetn),

        .s_axi_awaddr   (s_axi_awaddr),
        .s_axi_awprot   (s_axi_awprot),
        .s_axi_awvalid  (s_axi_awvalid),
        .s_axi_awready  (s_axi_awready),
        .s_axi_wdata    (s_axi_wdata),
        .s_axi_wstrb    (s_axi_wstrb),
        .s_axi_wvalid   (s_axi_wvalid),
        .s_axi_wready   (s_axi_wready),
        .s_axi_bresp    (s_axi_bresp),
        .s_axi_bvalid   (s_axi_bvalid),
        .s_axi_bready   (s_axi_bready),
        .s_axi_araddr   (s_axi_araddr),
        .s_axi_arprot   (s_axi_arprot),
        .s_axi_arvalid  (s_axi_arvalid),
        .s_axi_arready  (s_axi_arready),
        .s_axi_rdata    (s_axi_rdata),
        .s_axi_rresp    (s_axi_rresp),
        .s_axi_rvalid   (s_axi_rvalid),
        .s_axi_rready   (s_axi_rready),

        .s_axis_rd_tdata  (s_axis_rd_tdata),
        .s_axis_rd_tkeep  (s_axis_rd_tkeep),
        .s_axis_rd_tvalid (s_axis_rd_tvalid),
        .s_axis_rd_tready (s_axis_rd_tready),
        .s_axis_rd_tlast  (s_axis_rd_tlast),

        .m_axi_rd_awaddr  (m_axi_rd_awaddr),
        .m_axi_rd_awvalid (m_axi_rd_awvalid),
        .m_axi_rd_awready (m_axi_rd_awready),
        .m_axi_rd_wdata   (m_axi_rd_wdata),
        .m_axi_rd_wstrb   (m_axi_rd_wstrb),
        .m_axi_rd_wvalid  (m_axi_rd_wvalid),
        .m_axi_rd_wready  (m_axi_rd_wready),
        .m_axi_rd_bresp   (m_axi_rd_bresp),
        .m_axi_rd_bvalid  (m_axi_rd_bvalid),
        .m_axi_rd_bready  (m_axi_rd_bready),
        .m_axi_rd_araddr  (m_axi_rd_araddr),
        .m_axi_rd_arvalid (m_axi_rd_arvalid),
        .m_axi_rd_arready (m_axi_rd_arready),
        .m_axi_rd_rdata   (m_axi_rd_rdata),
        .m_axi_rd_rresp   (m_axi_rd_rresp),
        .m_axi_rd_rvalid  (m_axi_rd_rvalid),
        .m_axi_rd_rready  (m_axi_rd_rready),

        .m_axi_wr_awaddr  (m_axi_wr_awaddr),
        .m_axi_wr_awvalid (m_axi_wr_awvalid),
        .m_axi_wr_awready (m_axi_wr_awready),
        .m_axi_wr_wdata   (m_axi_wr_wdata),
        .m_axi_wr_wstrb   (m_axi_wr_wstrb),
        .m_axi_wr_wvalid  (m_axi_wr_wvalid),
        .m_axi_wr_wready  (m_axi_wr_wready),
        .m_axi_wr_bresp   (m_axi_wr_bresp),
        .m_axi_wr_bvalid  (m_axi_wr_bvalid),
        .m_axi_wr_bready  (m_axi_wr_bready),
        .m_axi_wr_araddr  (m_axi_wr_araddr),
        .m_axi_wr_arvalid (m_axi_wr_arvalid),
        .m_axi_wr_arready (m_axi_wr_arready),
        .m_axi_wr_rdata   (m_axi_wr_rdata),
        .m_axi_wr_rresp   (m_axi_wr_rresp),
        .m_axi_wr_rvalid  (m_axi_wr_rvalid),
        .m_axi_wr_rready  (m_axi_wr_rready),

        .m_axis_wr_tdata  (m_axis_wr_tdata),
        .m_axis_wr_tkeep  (m_axis_wr_tkeep),
        .m_axis_wr_tvalid (m_axis_wr_tvalid),
        .m_axis_wr_tready (m_axis_wr_tready),
        .m_axis_wr_tlast  (m_axis_wr_tlast)
    );

endmodule
