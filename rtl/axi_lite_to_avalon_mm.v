//----------------------------------------------------------------------------------------
//                   --     Copyright ChaseYang Technology. Co. Ltd     --
//                   --             All rights reserved.                --
//----------------------------------------------------------------------------------------
// --  Module       : axi_lite_to_avalon_mm
// --  Top Module   : axi_lite_to_avalon_mm
// --  Project      : axi_lite_to_avalon_mm
// --  Author       : Chase Yang
//----------------------------------------------------------------------------------------
// --  Description  :
// --    AXI-Lite Slave to Avalon-MM Master bus bridge.
// --    Dual asynchronous clock domains (clk_axi / clk_mm), DMUX-toggle
// --    handshake synchronizers for cross-domain transfer.
// --
// --    Features:
// --      - 32-bit data, 32-bit address
// --      - Single outstanding transaction (no pipelining)
// --      - Write-priority arbitration
// --      - Synchronous reset (active high)
// --      - Registered Avalon-MM address output
// --      - Avalon-MM read data captured when o_mm_read=1 && ~waitrequest
// --
// --    AXI-Lite FSM  (3-segment, 7 states)
// --    Write-MM FSM  (2-segment, 2 states)
// --    Read-MM  FSM  (2-segment, 2 states)
//----------------------------------------------------------------------------------------
// --  History      :
// --  Ver             By                      Date
// --  V1.000          Chase Yang              2026-05-31 14:00:00
// --  Description  :   Initial version.
// --  Last Modified: 2026-05-31 14:00:00
//----------------------------------------------------------------------------------------

//synopsys translate_off
`timescale 1 ns / 1 ps
//synopsys translate_on

module axi_lite_to_avalon_mm (
    //--------------------------------------------------------------------
    // AXI-Lite Slave interface (clk_axi domain)
    //--------------------------------------------------------------------
    input                       clk_axi             ,
    input                       rst_axi             ,

    // AXI write address channel
    input   [31:0]              i_axi_awaddr        ,
    input                       i_axi_awvalid       ,
    output reg                  o_axi_awready       ,

    // AXI write data channel
    input   [31:0]              i_axi_wdata         ,
    input   [3:0]               i_axi_wstrb         ,
    input                       i_axi_wvalid        ,
    output reg                  o_axi_wready        ,

    // AXI write response channel
    output reg [1:0]            o_axi_bresp         ,
    output reg                  o_axi_bvalid        ,
    input                       i_axi_bready        ,

    // AXI read address channel
    input   [31:0]              i_axi_araddr        ,
    input                       i_axi_arvalid       ,
    output reg                  o_axi_arready       ,

    // AXI read data channel
    output reg [31:0]           o_axi_rdata         ,
    output reg [1:0]            o_axi_rresp         ,
    output reg                  o_axi_rvalid        ,
    input                       i_axi_rready        ,

    //--------------------------------------------------------------------
    // Avalon-MM Master interface (clk_mm domain)
    //--------------------------------------------------------------------
    input                       clk_mm              ,
    input                       rst_mm              ,

    output reg [31:0]           o_mm_address        ,
    output reg                  o_mm_write          ,
    output reg                  o_mm_read           ,
    output reg [31:0]           o_mm_writedata      ,
    output reg [3:0]            o_mm_byteenable     ,
    input                       i_mm_waitrequest    ,
    input   [31:0]              i_mm_readdata
);

    //----------------------------------------------------------------------------------------
    // Parameters
    //----------------------------------------------------------------------------------------
    // AXI-Lite FSM states (3-bit binary)
    localparam [2:0]
        AXI_IDLE       = 3'd0,
        AXI_WR_WAIT_W  = 3'd1,
        AXI_WR_WAIT_AW = 3'd2,
        AXI_WR_PENDING = 3'd3,
        AXI_WR_RESP    = 3'd4,
        AXI_RD_PENDING = 3'd5,
        AXI_RD_RESP    = 3'd6;

    // Write-MM FSM states
    localparam
        WRMM_IDLE      = 1'd0,
        WRMM_ACTIVE    = 1'd1;

    // Read-MM FSM states
    localparam
        RDMM_IDLE      = 1'd0,
        RDMM_ACTIVE    = 1'd1;

    //----------------------------------------------------------------------------------------
    // Reg & Wire
    //----------------------------------------------------------------------------------------
    // ---- clk_axi domain ----
    reg  [2:0]                  axi_state           ;
    reg  [2:0]                  axi_state_next      ;
    reg  [31:0]                 wr_addr_reg         ;
    reg  [31:0]                 wr_data_reg         ;
    reg  [3:0]                  wr_strb_reg         ;
    reg  [31:0]                 rd_addr_reg         ;
    reg                         wr_req_toggle       ;
    reg                         rd_req_toggle       ;

    // Acknowledge synchronizer chain (clk_mm -> clk_axi)
    reg                         wr_ack_sync1        ;
    reg                         wr_ack_sync2        ;
    reg                         wr_ack_meta         ;
    wire                        wr_ack_edge         ;
    reg                         rd_ack_sync1        ;
    reg                         rd_ack_sync2        ;
    reg                         rd_ack_meta         ;
    wire                        rd_ack_edge         ;

    // AXI output next-state derived signals (combinational)
    wire                        awready_next        ;
    wire                        wready_next         ;
    wire                        arready_next        ;
    wire                        bvalid_next         ;
    wire                        rvalid_next         ;

    // ---- clk_mm domain ----
    // Request synchronizer chain (clk_axi -> clk_mm)
    reg                         wr_req_sync1        ;
    reg                         wr_req_sync2        ;
    reg                         wr_req_meta         ;
    wire                        wr_req_edge         ;
    reg                         rd_req_sync1        ;
    reg                         rd_req_sync2        ;
    reg                         rd_req_meta         ;
    wire                        rd_req_edge         ;

    // Write-MM FSM
    reg                         wrmm_state          ;
    reg                         wrmm_state_next     ;
    reg                         wr_ack_toggle       ;

    // Read-MM FSM
    reg                         rdmm_state          ;
    reg                         rdmm_state_next     ;
    reg  [31:0]                 rd_data_captured    ;
    reg                         rd_ack_toggle       ;

    //----------------------------------------------------------------------------------------
    // Synchronizer edge detection
    //----------------------------------------------------------------------------------------
    assign wr_ack_edge = (wr_ack_sync2 != wr_ack_meta);
    assign rd_ack_edge = (rd_ack_sync2 != rd_ack_meta);
    assign wr_req_edge = (wr_req_sync2 != wr_req_meta);
    assign rd_req_edge = (rd_req_sync2 != rd_req_meta);

    //========================================================================
    // AXI-Lite FSM (clk_axi domain, 3-segment, 7 states)
    //========================================================================

    // ---- AXI output next-state decodes ----
    assign awready_next = (axi_state_next == AXI_IDLE) ||
                          (axi_state_next == AXI_WR_WAIT_AW);
    assign wready_next  = (axi_state_next == AXI_IDLE) ||
                          (axi_state_next == AXI_WR_WAIT_W);
    assign arready_next = (axi_state_next == AXI_IDLE);
    assign bvalid_next  = (axi_state_next == AXI_WR_RESP);
    assign rvalid_next  = (axi_state_next == AXI_RD_RESP);

    // ---- Segment 1: next-state combinational logic ----
    always @(*)
    begin
        case(axi_state)
            AXI_IDLE:
            begin
                if(i_axi_awvalid && o_axi_awready)
                begin
                    if(i_axi_wvalid && o_axi_wready)
                        axi_state_next = AXI_WR_PENDING;
                    else
                        axi_state_next = AXI_WR_WAIT_W;
                end
                else if(i_axi_wvalid && o_axi_wready)
                    axi_state_next = AXI_WR_WAIT_AW;
                else if(i_axi_arvalid && o_axi_arready)
                    axi_state_next = AXI_RD_PENDING;
            end
            AXI_WR_WAIT_W:
                if(i_axi_wvalid && o_axi_wready)
                    axi_state_next = AXI_WR_PENDING;
            AXI_WR_WAIT_AW:
                if(i_axi_awvalid && o_axi_awready)
                    axi_state_next = AXI_WR_PENDING;
            AXI_WR_PENDING:
                if(wr_ack_edge)
                    axi_state_next = AXI_WR_RESP;
            AXI_WR_RESP:
                if(o_axi_bvalid && i_axi_bready)
                    axi_state_next = AXI_IDLE;
            AXI_RD_PENDING:
                if(rd_ack_edge)
                    axi_state_next = AXI_RD_RESP;
            AXI_RD_RESP:
                if(o_axi_rvalid && i_axi_rready)
                    axi_state_next = AXI_IDLE;
            default:
                axi_state_next = AXI_IDLE;
        endcase
    end

    // ---- Segment 2: state register ----
    always @(posedge clk_axi)
    begin
        if(rst_axi)
        begin
            axi_state <= AXI_IDLE;
        end
        else
        begin
            axi_state <= axi_state_next;
        end
    end

    // ---- Segment 3: registered outputs (handshake + data) ----
    always @(posedge clk_axi)
    begin
        if(rst_axi)
        begin
            o_axi_awready <= 1'b0;
            o_axi_wready  <= 1'b0;
            o_axi_arready <= 1'b0;
            o_axi_bvalid  <= 1'b0;
            o_axi_rvalid  <= 1'b0;
            o_axi_bresp   <= 2'b00;
            o_axi_rresp   <= 2'b00;
            o_axi_rdata   <= 32'h0;
        end
        else
        begin
            o_axi_awready <= awready_next;
            o_axi_wready  <= wready_next;
            o_axi_arready <= arready_next;
            o_axi_bvalid  <= bvalid_next;
            o_axi_rvalid  <= rvalid_next;
            o_axi_bresp   <= 2'b00;
            o_axi_rresp   <= 2'b00;
            o_axi_rdata   <= rd_data_captured;
        end
    end

    // ---- Write address capture ----
    always @(posedge clk_axi)
    begin
        if(rst_axi)
        begin
            wr_addr_reg <= 32'h0;
        end
        else if((axi_state == AXI_IDLE || axi_state == AXI_WR_WAIT_AW) && i_axi_awvalid && o_axi_awready)
        begin
            wr_addr_reg <= i_axi_awaddr;
        end
    end

    // ---- Write data capture ----
    always @(posedge clk_axi)
    begin
        if(rst_axi)
        begin
            wr_data_reg <= 32'h0;
            wr_strb_reg <= 4'h0;
        end
        else if((axi_state == AXI_IDLE || axi_state == AXI_WR_WAIT_W) && i_axi_wvalid && o_axi_wready)
        begin
            wr_data_reg <= i_axi_wdata;
            wr_strb_reg <= i_axi_wstrb;
        end
    end

    // ---- Read address capture ----
    always @(posedge clk_axi)
    begin
        if(rst_axi)
        begin
            rd_addr_reg <= 32'h0;
        end
        else if(axi_state == AXI_IDLE && i_axi_arvalid && o_axi_arready)
        begin
            rd_addr_reg <= i_axi_araddr;
        end
    end

    // ---- Write request toggle ----
    always @(posedge clk_axi)
    begin
        if(rst_axi)
        begin
            wr_req_toggle <= 1'b0;
        end
        else if(axi_state != AXI_WR_PENDING && axi_state_next == AXI_WR_PENDING)
        begin
            wr_req_toggle <= ~wr_req_toggle;
        end
    end

    // ---- Read request toggle ----
    always @(posedge clk_axi)
    begin
        if(rst_axi)
        begin
            rd_req_toggle <= 1'b0;
        end
        else if(axi_state != AXI_RD_PENDING && axi_state_next == AXI_RD_PENDING)
        begin
            rd_req_toggle <= ~rd_req_toggle;
        end
    end

    // ---- clk_axi domain: write acknowledge synchronizer (clk_mm -> clk_axi) ----
    always @(posedge clk_axi)
    begin
        if(rst_axi)
        begin
            wr_ack_sync1 <= 1'b0;
            wr_ack_sync2 <= 1'b0;
            wr_ack_meta  <= 1'b0;
        end
        else
        begin
            wr_ack_sync1 <= wr_ack_toggle;
            wr_ack_sync2 <= wr_ack_sync1;
            wr_ack_meta  <= wr_ack_sync2;
        end
    end

    // ---- clk_axi domain: read acknowledge synchronizer (clk_mm -> clk_axi) ----
    always @(posedge clk_axi)
    begin
        if(rst_axi)
        begin
            rd_ack_sync1 <= 1'b0;
            rd_ack_sync2 <= 1'b0;
            rd_ack_meta  <= 1'b0;
        end
        else
        begin
            rd_ack_sync1 <= rd_ack_toggle;
            rd_ack_sync2 <= rd_ack_sync1;
            rd_ack_meta  <= rd_ack_sync2;
        end
    end

    //========================================================================
    // Write-MM FSM (clk_mm domain, 2-segment, 2 states)
    //========================================================================

    // ---- Next-state combinational logic ----
    always @(*)
    begin
        case(wrmm_state)
            WRMM_IDLE  : if(wr_req_edge)        wrmm_state_next = WRMM_ACTIVE;
            WRMM_ACTIVE: if(!i_mm_waitrequest)  wrmm_state_next = WRMM_IDLE;
            default    :                        wrmm_state_next = WRMM_IDLE;
        endcase
    end

    // ---- State register ----
    always @(posedge clk_mm)
    begin
        if(rst_mm)
        begin
            wrmm_state <= WRMM_IDLE;
        end
        else
        begin
            wrmm_state <= wrmm_state_next;
        end
    end

    // ---- Output logic ----
    always @(posedge clk_mm)
    begin
        if(rst_mm)
        begin
            o_mm_write      <= 1'b0;
            o_mm_writedata  <= 32'h0;
            o_mm_byteenable <= 4'h0;
            wr_ack_toggle   <= 1'b0;
        end
        else
        begin
            case(wrmm_state)
                WRMM_IDLE:
                begin
                    if(wr_req_edge)
                    begin
                        o_mm_writedata  <= wr_data_reg;
                        o_mm_byteenable <= wr_strb_reg;
                        o_mm_write      <= 1'b1;
                    end
                    else
                    begin
                        o_mm_write      <= 1'b0;
                    end
                end
                WRMM_ACTIVE:
                begin
                    if(!i_mm_waitrequest)
                    begin
                        o_mm_write    <= 1'b0;
                        wr_ack_toggle <= ~wr_ack_toggle;
                    end
                end
                default: o_mm_write <= 1'b0;
            endcase
        end
    end

    // ---- clk_mm domain: write request synchronizer (clk_axi -> clk_mm) ----
    always @(posedge clk_mm)
    begin
        if(rst_mm)
        begin
            wr_req_sync1 <= 1'b0;
            wr_req_sync2 <= 1'b0;
            wr_req_meta  <= 1'b0;
        end
        else
        begin
            wr_req_sync1 <= wr_req_toggle;
            wr_req_sync2 <= wr_req_sync1;
            wr_req_meta  <= wr_req_sync2;
        end
    end

    //========================================================================
    // Read-MM FSM (clk_mm domain, 2-segment, 2 states)
    //========================================================================

    // ---- Next-state combinational logic ----
    always @(*)
    begin
        case(rdmm_state)
            RDMM_IDLE  : if(rd_req_edge)        rdmm_state_next = RDMM_ACTIVE;
            RDMM_ACTIVE: if(!i_mm_waitrequest)  rdmm_state_next = RDMM_IDLE;
            default    :                        rdmm_state_next = RDMM_IDLE;
        endcase
    end

    // ---- State register ----
    always @(posedge clk_mm)
    begin
        if(rst_mm)
        begin
            rdmm_state <= RDMM_IDLE;
        end
        else
        begin
            rdmm_state <= rdmm_state_next;
        end
    end

    // ---- Output logic ----
    always @(posedge clk_mm)
    begin
        if(rst_mm)
        begin
            o_mm_read        <= 1'b0;
            rd_data_captured <= 32'h0;
            rd_ack_toggle    <= 1'b0;
        end
        else
        begin
            case(rdmm_state)
                RDMM_IDLE:
                begin
                    o_mm_read <= (rd_req_edge) ? 1'b1 : 1'b0;
                end
                RDMM_ACTIVE:
                begin
                    if(!i_mm_waitrequest)
                    begin
                        o_mm_read        <= 1'b0;
                        rd_data_captured <= i_mm_readdata;
                        rd_ack_toggle    <= ~rd_ack_toggle;
                    end
                end
                default: o_mm_read <= 1'b0;
            endcase
        end
    end

    // ---- clk_mm domain: read request synchronizer (clk_axi -> clk_mm) ----
    always @(posedge clk_mm)
    begin
        if(rst_mm)
        begin
            rd_req_sync1 <= 1'b0;
            rd_req_sync2 <= 1'b0;
            rd_req_meta  <= 1'b0;
        end
        else
        begin
            rd_req_sync1 <= rd_req_toggle;
            rd_req_sync2 <= rd_req_sync1;
            rd_req_meta  <= rd_req_sync2;
        end
    end

    //========================================================================
    // Avalon-MM address output (clk_mm domain)
    //========================================================================
    // Write priority: if both write and read requests fire simultaneously,
    // the write address is selected.
    always @(posedge clk_mm)
    begin
        if(rst_mm)
        begin
            o_mm_address <= 32'h0;
        end
        else if(wrmm_state == WRMM_IDLE && wr_req_edge)
        begin
            o_mm_address <= wr_addr_reg;
        end
        else if(rdmm_state == RDMM_IDLE && rd_req_edge)
        begin
            o_mm_address <= rd_addr_reg;
        end
    end

    //----------------------------------------------------------------------------------------
    // Instance
    //----------------------------------------------------------------------------------------
    // (No sub-module instances)

endmodule

/*
//----------------------------------------------------------------------------------------
// Instance Template
//----------------------------------------------------------------------------------------
axi_lite_to_avalon_mm
u_axi_lite_to_avalon_mm
(
    .clk_axi            (clk_axi            ),
    .rst_axi            (rst_axi            ),
    .i_axi_awaddr       (i_axi_awaddr       ),
    .i_axi_awvalid      (i_axi_awvalid      ),
    .o_axi_awready      (o_axi_awready      ),
    .i_axi_wdata        (i_axi_wdata        ),
    .i_axi_wstrb        (i_axi_wstrb        ),
    .i_axi_wvalid       (i_axi_wvalid       ),
    .o_axi_wready       (o_axi_wready       ),
    .o_axi_bresp        (o_axi_bresp        ),
    .o_axi_bvalid       (o_axi_bvalid       ),
    .i_axi_bready       (i_axi_bready       ),
    .i_axi_araddr       (i_axi_araddr       ),
    .i_axi_arvalid      (i_axi_arvalid      ),
    .o_axi_arready      (o_axi_arready      ),
    .o_axi_rdata        (o_axi_rdata        ),
    .o_axi_rresp        (o_axi_rresp        ),
    .o_axi_rvalid       (o_axi_rvalid       ),
    .i_axi_rready       (i_axi_rready       ),
    .clk_mm             (clk_mm             ),
    .rst_mm             (rst_mm             ),
    .o_mm_address       (o_mm_address       ),
    .o_mm_write         (o_mm_write         ),
    .o_mm_read          (o_mm_read          ),
    .o_mm_writedata     (o_mm_writedata     ),
    .o_mm_byteenable    (o_mm_byteenable    ),
    .i_mm_waitrequest   (i_mm_waitrequest   ),
    .i_mm_readdata      (i_mm_readdata      )
);
*/
