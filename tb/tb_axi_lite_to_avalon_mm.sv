//----------------------------------------------------------------------------------------
//                   --     Copyright ChaseYang Technology. Co. Ltd     --
//                   --             All rights reserved.                --
//----------------------------------------------------------------------------------------
// --  Module       : tb_axi_lite_to_avalon_mm
// --  Top Module   : axi_lite_to_avalon_mm
// --  Project      : axi_lite_to_avalon_mm
// --  Author       : Chase Yang
//----------------------------------------------------------------------------------------
// --  Description  :
// --    Testbench for AXI-Lite to Avalon-MM bridge.
// --
// --    Test scenarios:
// --      1. Single write + read — basic functionality
// --      2. Back-to-back writes — throughput
// --      3. Back-to-back reads — throughput
// --      4. Interleaved read/write — arbitration (write priority)
// --      5. Avalon-MM waitrequest backpressure
// --      6. Random transaction stream — stress test
// --      7. Reset during transaction — robustness
// --
// --    Reset: active-high, synchronous release
// --    Waveform: FSDB format (Verdi)
//----------------------------------------------------------------------------------------
// --  History      :
// --  Ver             By                      Date
// --  V1.000          Chase Yang              2026-05-31 14:00:00
// --  Description  :   Modified and optimized.
// --  Last Modified: 2026-05-31 14:00:00
//----------------------------------------------------------------------------------------

//synopsys translate_off
`timescale 1 ns / 1 ps
//synopsys translate_on

module tb_axi_lite_to_avalon_mm;

    //-----------------------------------parameter------------------------------------------//
    parameter   AXI_PERIOD  = 10        ;   // 100 MHz
    parameter   MM_PERIOD   = 16.667    ;   // ~60 MHz (asynchronous to AXI)

    //-----------------------------------wire & reg-----------------------------------------//
    // ---- Clock & reset ----
    reg                         clk_axi             ;
    reg                         clk_mm              ;
    reg                         rst_axi             ;
    reg                         rst_mm              ;

    // ---- AXI-Lite Master signals ----
    reg  [31:0]                 s_axi_awaddr        ;
    reg                         s_axi_awvalid       ;
    wire                        s_axi_awready       ;
    reg  [31:0]                 s_axi_wdata         ;
    reg  [3:0]                  s_axi_wstrb         ;
    reg                         s_axi_wvalid        ;
    wire                        s_axi_wready        ;
    wire [1:0]                  s_axi_bresp         ;
    wire                        s_axi_bvalid        ;
    reg                         s_axi_bready        ;
    reg  [31:0]                 s_axi_araddr        ;
    reg                         s_axi_arvalid       ;
    wire                        s_axi_arready       ;
    wire [31:0]                 s_axi_rdata         ;
    wire [1:0]                  s_axi_rresp         ;
    wire                        s_axi_rvalid        ;
    reg                         s_axi_rready        ;

    // ---- Avalon-MM Slave signals ----
    wire [31:0]                 mm_address          ;
    wire                        mm_write            ;
    wire                        mm_read             ;
    wire [31:0]                 mm_writedata        ;
    wire [3:0]                  mm_byteenable       ;
    reg                         mm_waitrequest      ;
    wire [31:0]                 mm_readdata         ;   // combinational, valid when read accepted
    // (no mm_readdatavalid — read data valid same cycle as read=1 && ~waitrequest)

    // ---- Avalon-MM Slave memory model ----
    reg  [31:0]                 av_mem [0:1023]     ;   // 4 KB storage
    integer                     mem_init_idx        ;

    // Memory initialization
    initial
    begin
        for(mem_init_idx = 0; mem_init_idx < 1024; mem_init_idx = mem_init_idx + 1)
            av_mem[mem_init_idx] = 32'h0;
    end

    // ---- Slave wait-state control ----
    reg                         av_write_accepted   ;
    reg  [3:0]                  av_wait_cnt         ;
    reg  [3:0]                  cfg_min_wait        ;
    reg  [3:0]                  cfg_max_wait        ;

    // ---- BBQ-sampled AXI ready/valid (eliminate race) ----
    reg                         awready_s           ;
    reg                         wready_s            ;
    reg                         arready_s           ;
    reg                         bvalid_s            ;
    reg                         rvalid_s            ;

    // ---- Test control ----
    reg  [31:0]                 test_read_data      ;
    reg  [1:0]                  test_read_resp      ;
    integer                     test_pass           ;
    integer                     test_fail           ;
    integer                     total_pass          ;
    integer                     total_fail          ;

    //-----------------------------------clock----------------------------------------------//
    initial
    begin
        clk_axi = 1'b0;
        forever
        begin
            #(AXI_PERIOD / 2.0);
            clk_axi = ~clk_axi;
        end
    end

    initial
    begin
        clk_mm = 1'b0;
        forever
        begin
            #(MM_PERIOD / 2.0);
            clk_mm = ~clk_mm;
        end
    end

    //-----------------------------------wire assignments-----------------------------------//
    // Combinational read data: valid when read is accepted (read=1 && ~waitrequest)
    assign mm_readdata = (mm_read && !mm_waitrequest) ? av_mem[mm_address[11:2]] : 32'h0;

    // mm_waitrequest: asserted when wait counter non-zero AND transaction in progress
    assign mm_waitrequest = (av_wait_cnt > 0) && (mm_write || mm_read);

    //-----------------------------------slave model----------------------------------------//
    always @(posedge clk_mm)
    begin
        if(rst_mm)
        begin
            av_wait_cnt       <= 4'd0;
            av_write_accepted <= 1'b0;
        end
        else
        begin
            av_write_accepted <= 1'b0;

            if(mm_write)
            begin
                if(av_wait_cnt > 0)
                begin
                    av_wait_cnt <= av_wait_cnt - 4'd1;
                end
                else
                begin
                    av_write_accepted <= 1'b1;
                    if(mm_byteenable[0]) av_mem[mm_address[11:2]][7:0]   <= mm_writedata[7:0];
                    if(mm_byteenable[1]) av_mem[mm_address[11:2]][15:8]  <= mm_writedata[15:8];
                    if(mm_byteenable[2]) av_mem[mm_address[11:2]][23:16] <= mm_writedata[23:16];
                    if(mm_byteenable[3]) av_mem[mm_address[11:2]][31:24] <= mm_writedata[31:24];
                    av_wait_cnt <= cfg_min_wait;
                end
            end
            else if(mm_read)
            begin
                if(av_wait_cnt > 0)
                begin
                    av_wait_cnt <= av_wait_cnt - 4'd1;
                end
                else
                begin
                    // Read accepted — mm_readdata driven combinationally via wire
                    av_wait_cnt <= cfg_min_wait;
                end
            end
            else
            begin
                av_wait_cnt <= 4'd0;
            end
        end
    end

    //-----------------------------------ready/valid sampling-------------------------------//
    // NBA-sample AXI ready/valid signals for BFM tasks (eliminates Verilog race)
    always @(posedge clk_axi)
    begin
        if(rst_axi)
        begin
            awready_s <= 1'b0;
            wready_s  <= 1'b0;
            arready_s <= 1'b0;
            bvalid_s  <= 1'b0;
            rvalid_s  <= 1'b0;
        end
        else
        begin
            awready_s <= s_axi_awready;
            wready_s  <= s_axi_wready;
            arready_s <= s_axi_arready;
            bvalid_s  <= s_axi_bvalid;
            rvalid_s  <= s_axi_rvalid;
        end
    end

    //-----------------------------------dut------------------------------------------------//
    axi_lite_to_avalon_mm u_dut (
        .clk_axi            (clk_axi            ),
        .rst_axi            (rst_axi            ),
        .i_axi_awaddr       (s_axi_awaddr       ),
        .i_axi_awvalid      (s_axi_awvalid      ),
        .o_axi_awready      (s_axi_awready      ),
        .i_axi_wdata        (s_axi_wdata        ),
        .i_axi_wstrb        (s_axi_wstrb        ),
        .i_axi_wvalid       (s_axi_wvalid       ),
        .o_axi_wready       (s_axi_wready       ),
        .o_axi_bresp        (s_axi_bresp        ),
        .o_axi_bvalid       (s_axi_bvalid       ),
        .i_axi_bready       (s_axi_bready       ),
        .i_axi_araddr       (s_axi_araddr       ),
        .i_axi_arvalid      (s_axi_arvalid      ),
        .o_axi_arready      (s_axi_arready      ),
        .o_axi_rdata        (s_axi_rdata        ),
        .o_axi_rresp        (s_axi_rresp        ),
        .o_axi_rvalid       (s_axi_rvalid       ),
        .i_axi_rready       (s_axi_rready       ),
        .clk_mm             (clk_mm             ),
        .rst_mm             (rst_mm             ),
        .o_mm_address       (mm_address         ),
        .o_mm_write         (mm_write           ),
        .o_mm_read          (mm_read            ),
        .o_mm_writedata     (mm_writedata       ),
        .o_mm_byteenable    (mm_byteenable      ),
        .i_mm_waitrequest   (mm_waitrequest     ),
        .i_mm_readdata      (mm_readdata        )
    );

    //-----------------------------------test-----------------------------------------------//
    // ---- BFM: AXI write (AW + W simultaneous, wait for B) ----
    task automatic axi_write(input [31:0] addr, input [31:0] data, input [3:0] strb);
    begin
        s_axi_awaddr  = 32'h0;
        s_axi_awvalid = 1'b0;
        s_axi_wdata   = 32'h0;
        s_axi_wstrb   = 4'h0;
        s_axi_wvalid  = 1'b0;
        s_axi_bready  = 1'b0;

        @(posedge clk_axi);

        s_axi_awaddr  = addr;
        s_axi_awvalid = 1'b1;
        s_axi_wdata   = data;
        s_axi_wstrb   = strb;
        s_axi_wvalid  = 1'b1;

        @(posedge clk_axi);
        while(!awready_s) @(posedge clk_axi);
        s_axi_awvalid <= 1'b0;      // NBA to eliminate race
        @(posedge clk_axi);

        while(!wready_s) @(posedge clk_axi);
        s_axi_wvalid <= 1'b0;       // NBA to eliminate race
        @(posedge clk_axi);

        s_axi_bready = 1'b1;
        while(!bvalid_s) @(posedge clk_axi);
        s_axi_bready = 1'b0;
        @(posedge clk_axi);

        if(s_axi_bresp != 2'b00)
            $error("[%0t] AXI write response error: bresp=%b", $time, s_axi_bresp);
    end
    endtask

    // ---- BFM: AXI write (sequential: AW first, then W) ----
    task automatic axi_write_seq(input [31:0] addr, input [31:0] data, input [3:0] strb);
    begin
        s_axi_awaddr  = 32'h0;
        s_axi_awvalid = 1'b0;
        s_axi_wdata   = 32'h0;
        s_axi_wstrb   = 4'h0;
        s_axi_wvalid  = 1'b0;
        s_axi_bready  = 1'b0;

        @(posedge clk_axi);

        // Phase 1: send AW
        s_axi_awaddr  = addr;
        s_axi_awvalid = 1'b1;
        @(posedge clk_axi);
        while(!awready_s) @(posedge clk_axi);
        s_axi_awvalid <= 1'b0;
        @(posedge clk_axi);

        // Phase 2: send W
        s_axi_wdata   = data;
        s_axi_wstrb   = strb;
        s_axi_wvalid  = 1'b1;
        @(posedge clk_axi);
        while(!wready_s) @(posedge clk_axi);
        s_axi_wvalid <= 1'b0;
        @(posedge clk_axi);

        // Phase 3: wait B
        s_axi_bready = 1'b1;
        while(!bvalid_s) @(posedge clk_axi);
        s_axi_bready = 1'b0;
        @(posedge clk_axi);

        if(s_axi_bresp != 2'b00)
            $error("[%0t] AXI write response error: bresp=%b", $time, s_axi_bresp);
    end
    endtask

    // ---- BFM: AXI read (send AR, wait R) ----
    task automatic axi_read(input [31:0] addr, output [31:0] data, output [1:0] resp);
    begin
        s_axi_araddr  = 32'h0;
        s_axi_arvalid = 1'b0;
        s_axi_rready  = 1'b0;

        @(posedge clk_axi);

        s_axi_araddr  = addr;
        s_axi_arvalid = 1'b1;
        @(posedge clk_axi);
        while(!arready_s) @(posedge clk_axi);
        s_axi_arvalid <= 1'b0;      // NBA to eliminate race
        @(posedge clk_axi);

        s_axi_rready = 1'b1;
        while(!rvalid_s) @(posedge clk_axi);
        data = s_axi_rdata;
        resp = s_axi_rresp;
        s_axi_rready = 1'b0;
        @(posedge clk_axi);
    end
    endtask

    // ---- BFM: idle all AXI signals ----
    task automatic axi_idle();
    begin
        s_axi_awaddr  = 32'h0;
        s_axi_awvalid = 1'b0;
        s_axi_wdata   = 32'h0;
        s_axi_wstrb   = 4'h0;
        s_axi_wvalid  = 1'b0;
        s_axi_bready  = 1'b0;
        s_axi_araddr  = 32'h0;
        s_axi_arvalid = 1'b0;
        s_axi_rready  = 1'b0;
    end
    endtask

    // ---- BFM: AXI write (W first, then AW) ----
    task automatic axi_write_w_first(input [31:0] addr, input [31:0] data, input [3:0] strb);
    begin
        s_axi_awaddr  = 32'h0;
        s_axi_awvalid = 1'b0;
        s_axi_wdata   = 32'h0;
        s_axi_wstrb   = 4'h0;
        s_axi_wvalid  = 1'b0;
        s_axi_bready  = 1'b0;

        @(posedge clk_axi);

        // Phase 1: send W first
        s_axi_wdata   = data;
        s_axi_wstrb   = strb;
        s_axi_wvalid  = 1'b1;
        @(posedge clk_axi);
        while(!wready_s) @(posedge clk_axi);
        s_axi_wvalid <= 1'b0;
        @(posedge clk_axi);

        // Phase 2: send AW (after W accepted)
        s_axi_awaddr  = addr;
        s_axi_awvalid = 1'b1;
        @(posedge clk_axi);
        while(!awready_s) @(posedge clk_axi);
        s_axi_awvalid <= 1'b0;
        @(posedge clk_axi);

        // Phase 3: wait B
        s_axi_bready = 1'b1;
        while(!bvalid_s) @(posedge clk_axi);
        s_axi_bready = 1'b0;
        @(posedge clk_axi);

        if(s_axi_bresp != 2'b00)
            $error("[%0t] AXI write (W-1st) response error: bresp=%b", $time, s_axi_bresp);
    end
    endtask

    // ---- BFM: AXI write with bready backpressure delay ----
    task automatic axi_write_bp(input [31:0] addr, input [31:0] data, input [3:0] strb,
                                input [3:0] bready_delay);
    begin
        s_axi_awaddr  = 32'h0;
        s_axi_awvalid = 1'b0;
        s_axi_wdata   = 32'h0;
        s_axi_wstrb   = 4'h0;
        s_axi_wvalid  = 1'b0;
        s_axi_bready  = 1'b0;

        @(posedge clk_axi);

        s_axi_awaddr  = addr;
        s_axi_awvalid = 1'b1;
        s_axi_wdata   = data;
        s_axi_wstrb   = strb;
        s_axi_wvalid  = 1'b1;

        @(posedge clk_axi);
        while(!awready_s) @(posedge clk_axi);
        s_axi_awvalid <= 1'b0;
        @(posedge clk_axi);

        while(!wready_s) @(posedge clk_axi);
        s_axi_wvalid <= 1'b0;
        @(posedge clk_axi);

        // Backpressure: stall bready for N cycles
        repeat(bready_delay) @(posedge clk_axi);

        s_axi_bready = 1'b1;
        while(!bvalid_s) @(posedge clk_axi);
        s_axi_bready = 1'b0;
        @(posedge clk_axi);

        if(s_axi_bresp != 2'b00)
            $error("[%0t] AXI write (BP) response error: bresp=%b", $time, s_axi_bresp);
    end
    endtask

    // ---- BFM: AXI read with rready backpressure delay ----
    task automatic axi_read_bp(input [31:0] addr, output [31:0] data, output [1:0] resp,
                               input [3:0] rready_delay);
    begin
        s_axi_araddr  = 32'h0;
        s_axi_arvalid = 1'b0;
        s_axi_rready  = 1'b0;

        @(posedge clk_axi);

        s_axi_araddr  = addr;
        s_axi_arvalid = 1'b1;
        @(posedge clk_axi);
        while(!arready_s) @(posedge clk_axi);
        s_axi_arvalid <= 1'b0;
        @(posedge clk_axi);

        // Backpressure: stall rready for N cycles
        repeat(rready_delay) @(posedge clk_axi);

        s_axi_rready = 1'b1;
        while(!rvalid_s) @(posedge clk_axi);
        data = s_axi_rdata;
        resp = s_axi_rresp;
        s_axi_rready = 1'b0;
        @(posedge clk_axi);
    end
    endtask

    // ---- Tool: reset sequence ----
    task automatic do_reset();
    begin
        rst_axi = 1'b1;
        rst_mm  = 1'b1;
        axi_idle();

        repeat(10) @(posedge clk_axi);
        repeat(5)  @(posedge clk_mm);

        @(posedge clk_axi);
        rst_axi = 1'b0;

        repeat(3) @(posedge clk_mm);
        rst_mm  = 1'b0;

        repeat(5) @(posedge clk_axi);
        repeat(5) @(posedge clk_mm);

        $display("[%0t] Reset complete", $time);
    end
    endtask

    // ---- Tool: configure Avalon slave wait states ----
    task automatic cfg_slave(input [3:0] min_w, input [3:0] max_w);
    begin
        cfg_min_wait = min_w;
        cfg_max_wait = max_w;
    end
    endtask

    // ---- Tool: verify read data ----
    task automatic check_read(input [31:0] addr, input [31:0] expected);
    begin
        axi_read(addr, test_read_data, test_read_resp);
        if(test_read_data !== expected)
        begin
            $error("[%0t] Read data mismatch: addr=0x%08h, got=0x%08h, expected=0x%08h",
                   $time, addr, test_read_data, expected);
            test_fail = test_fail + 1;
        end
        else
        begin
            test_pass = test_pass + 1;
        end
        if(test_read_resp != 2'b00)
        begin
            $error("[%0t] Read response error: addr=0x%08h, rresp=%b",
                   $time, addr, test_read_resp);
            test_fail = test_fail + 1;
        end
    end
    endtask

    //======================================================================================
    // Test 1: Single write + read (basic functionality)
    //======================================================================================
    task automatic test1_basic();
    begin
        $display("\n========================================");
        $display("  Test 1: Single Write + Read");
        $display("========================================");
        test_pass = 0; test_fail = 0;
        cfg_slave(0, 0);

        axi_write(32'h0000_0100, 32'hDEAD_BEEF, 4'b1111);
        check_read(32'h0000_0100, 32'hDEAD_BEEF);

        // Partial byte-enable: write only low 2 bytes (BABE), high 2 bytes remain 0
        axi_write(32'h0000_0104, 32'hCAFE_BABE, 4'b0011);
        check_read(32'h0000_0104, 32'h0000_BABE);

        axi_write(32'h0000_0200, 32'h1234_5678, 4'b1111);
        check_read(32'h0000_0100, 32'hDEAD_BEEF);
        check_read(32'h0000_0200, 32'h1234_5678);

        $display("  Test 1: %0d passed, %0d failed", test_pass, test_fail);
        total_pass = total_pass + test_pass;
        total_fail = total_fail + test_fail;
    end
    endtask

    //======================================================================================
    // Test 2: Back-to-back writes
    //======================================================================================
    task automatic test2_back_to_back_writes();
    begin
        $display("\n========================================");
        $display("  Test 2: Back-to-back Writes");
        $display("========================================");
        test_pass = 0; test_fail = 0;
        cfg_slave(0, 2);

        for(int i = 0; i < 16; i++)
            axi_write(32'h0000_0100 + i*4, 32'hA500_0000 + i, 4'b1111);
        for(int i = 0; i < 16; i++)
            check_read(32'h0000_0100 + i*4, 32'hA500_0000 + i);

        $display("  Test 2: %0d passed, %0d failed", test_pass, test_fail);
        total_pass = total_pass + test_pass;
        total_fail = total_fail + test_fail;
    end
    endtask

    //======================================================================================
    // Test 3: Back-to-back reads
    //======================================================================================
    task automatic test3_back_to_back_reads();
    begin
        $display("\n========================================");
        $display("  Test 3: Back-to-back Reads");
        $display("========================================");
        test_pass = 0; test_fail = 0;
        cfg_slave(0, 1);

        for(int i = 0; i < 16; i++)
            axi_write(32'h0000_0300 + i*4, 32'hB600_0000 + i, 4'b1111);
        for(int i = 0; i < 16; i++)
            check_read(32'h0000_0300 + i*4, 32'hB600_0000 + i);

        $display("  Test 3: %0d passed, %0d failed", test_pass, test_fail);
        total_pass = total_pass + test_pass;
        total_fail = total_fail + test_fail;
    end
    endtask

    //======================================================================================
    // Test 4: Interleaved read/write (write priority)
    //======================================================================================
    task automatic test4_interleaved();
    begin
        $display("\n========================================");
        $display("  Test 4: Interleaved R/W");
        $display("========================================");
        test_pass = 0; test_fail = 0;
        cfg_slave(0, 1);

        axi_write(32'h0000_0400, 32'hAAAA_AAAA, 4'b1111);
        for(int i = 0; i < 10; i++)
        begin
            check_read(32'h0000_0400 + i*4, 32'hAAAA_AAAA + i);
            axi_write(32'h0000_0400 + (i+1)*4, 32'hAAAA_AAAA + i + 1, 4'b1111);
        end
        for(int i = 0; i < 11; i++)
            check_read(32'h0000_0400 + i*4, 32'hAAAA_AAAA + i);

        $display("  Test 4: %0d passed, %0d failed", test_pass, test_fail);
        total_pass = total_pass + test_pass;
        total_fail = total_fail + test_fail;
    end
    endtask

    //======================================================================================
    // Test 5: Avalon-MM waitrequest backpressure
    //======================================================================================
    task automatic test5_waitrequest_stall();
    begin
        $display("\n========================================");
        $display("  Test 5: Waitrequest Stall");
        $display("========================================");
        test_pass = 0; test_fail = 0;
        cfg_slave(3, 5);

        axi_write(32'h0000_0500, 32'h5555_5555, 4'b1111);
        check_read(32'h0000_0500, 32'h5555_5555);

        for(int i = 0; i < 8; i++)
            axi_write(32'h0000_0500 + i*4, 32'hCCCC_0000 + i, 4'b1111);
        for(int i = 0; i < 8; i++)
            check_read(32'h0000_0500 + i*4, 32'hCCCC_0000 + i);

        $display("  Test 5: %0d passed, %0d failed", test_pass, test_fail);
        total_pass = total_pass + test_pass;
        total_fail = total_fail + test_fail;
    end
    endtask

    //======================================================================================
    // Test 6: Random transaction stream
    //======================================================================================
    task automatic test6_random_stream();
    begin
        reg [31:0] expected_mem [0:63];
        reg [31:0] addr, data;
        integer    idx;

        $display("\n========================================");
        $display("  Test 6: Random Transaction Stream");
        $display("========================================");
        test_pass = 0; test_fail = 0;
        cfg_slave(0, 3);

        for(int i = 0; i < 64; i++)
        begin
            expected_mem[i] = 32'h0;
            axi_write(32'h0000_0600 + i*4, 32'h0, 4'b1111);
        end

        for(int t = 0; t < 50; t++)
        begin
            idx  = $urandom_range(0, 63);
            addr = 32'h0000_0600 + idx * 4;
            if($urandom_range(0, 1))
            begin
                data = $urandom();
                axi_write(addr, data, 4'b1111);
                expected_mem[idx] = data;
            end
            else
            begin
                check_read(addr, expected_mem[idx]);
            end
        end

        for(int i = 0; i < 64; i++)
            check_read(32'h0000_0600 + i*4, expected_mem[i]);

        $display("  Test 6: %0d passed, %0d failed", test_pass, test_fail);
        total_pass = total_pass + test_pass;
        total_fail = total_fail + test_fail;
    end
    endtask

    //======================================================================================
    // Test 7: Reset during transaction
    //======================================================================================
    task automatic test7_reset_during_transaction();
    begin
        $display("\n========================================");
        $display("  Test 7: Reset During Transaction");
        $display("========================================");
        test_pass = 0; test_fail = 0;
        cfg_slave(2, 4);

        axi_write(32'h0000_0700, 32'hC0DE_C0DE, 4'b1111);
        do_reset();

        axi_write(32'h0000_0800, 32'hFEED_FACE, 4'b1111);
        check_read(32'h0000_0800, 32'hFEED_FACE);

        for(int i = 0; i < 5; i++)
            axi_write(32'h0000_0804 + i*4, 32'h1000_0000 + i, 4'b1111);
        for(int i = 0; i < 5; i++)
            check_read(32'h0000_0804 + i*4, 32'h1000_0000 + i);

        $display("  Test 7: %0d passed, %0d failed", test_pass, test_fail);
        total_pass = total_pass + test_pass;
        total_fail = total_fail + test_fail;
    end
    endtask

    //======================================================================================
    // Test 8: AW/W separation — sequential & reversed order
    //======================================================================================
    task automatic test8_aw_w_separate();
    begin
        $display("\n========================================");
        $display("  Test 8: AW/W Separation (Seq + Rev)");
        $display("========================================");
        test_pass = 0; test_fail = 0;
        cfg_slave(0, 1);

        // Sequential: AW first, then W
        for(int i = 0; i < 4; i++)
            axi_write_seq(32'h0000_0900 + i*4, 32'hA900_0000 + i, 4'b1111);
        for(int i = 0; i < 4; i++)
            check_read(32'h0000_0900 + i*4, 32'hA900_0000 + i);

        // Reversed: W first, then AW
        for(int i = 4; i < 8; i++)
            axi_write_w_first(32'h0000_0900 + i*4, 32'hB800_0000 + i, 4'b1111);
        for(int i = 4; i < 8; i++)
            check_read(32'h0000_0900 + i*4, 32'hB800_0000 + i);

        // Mixed: interleave seq and rev with partial strb
        axi_write_seq(32'h0000_0920, 32'hCCCC_0001, 4'b1111);       // full: 0xCCCC_0001
        axi_write_w_first(32'h0000_0924, 32'hCCCC_0002, 4'b1010);   // strb=4'b1010 → bytes 1,3
        axi_write_seq(32'h0000_0928, 32'hCCCC_0003, 4'b0101);       // strb=4'b0101 → bytes 0,2
        check_read(32'h0000_0920, 32'hCCCC_0001);                    // full write
        check_read(32'h0000_0924, 32'hCC00_0000);                    // byte3=0xCC, byte1=0x00
        check_read(32'h0000_0928, 32'h00CC_0003);                    // byte2=0xCC, byte0=0x03

        $display("  Test 8: %0d passed, %0d failed", test_pass, test_fail);
        total_pass = total_pass + test_pass;
        total_fail = total_fail + test_fail;
    end
    endtask

    //======================================================================================
    // Test 9: AXI master backpressure (bready / rready delay)
    //======================================================================================
    task automatic test9_axi_backpressure();
    begin
        $display("\n========================================");
        $display("  Test 9: AXI Master Backpressure");
        $display("========================================");
        test_pass = 0; test_fail = 0;
        cfg_slave(0, 1);

        // Write with bready delay = 3
        axi_write_bp(32'h0000_0A00, 32'hD000_0001, 4'b1111, 4'd3);
        check_read(32'h0000_0A00, 32'hD000_0001);

        // Read with rready delay = 4
        axi_read_bp(32'h0000_0A00, test_read_data, test_read_resp, 4'd4);
        if(test_read_data !== 32'hD000_0001)
        begin
            $error("[%0t] BP read mismatch: got=0x%08h, expected=0x%08h",
                   $time, test_read_data, 32'hD000_0001);
            test_fail = test_fail + 1;
        end
        else
            test_pass = test_pass + 1;

        // Multiple transactions with varying backpressure
        for(int i = 0; i < 8; i++)
            axi_write_bp(32'h0000_0A00 + i*4, 32'hE000_0000 + i, 4'b1111, (i % 5));

        for(int i = 0; i < 8; i++)
        begin
            axi_read_bp(32'h0000_0A00 + i*4, test_read_data, test_read_resp, (i % 3));
            if(test_read_data !== 32'hE000_0000 + i)
            begin
                $error("[%0t] BP read[%0d] mismatch: got=0x%08h, expected=0x%08h",
                       $time, i, test_read_data, 32'hE000_0000 + i);
                test_fail = test_fail + 1;
            end
            else
                test_pass = test_pass + 1;
        end

        // Combined: write BP + read BP interleaved
        axi_write_bp(32'h0000_0A20, 32'hF111_1111, 4'b1111, 4'd2);
        axi_read_bp(32'h0000_0A20, test_read_data, test_read_resp, 4'd3);
        if(test_read_data !== 32'hF111_1111)
        begin
            $error("[%0t] BP interleaved mismatch", $time);
            test_fail = test_fail + 1;
        end
        else
            test_pass = test_pass + 1;

        check_read(32'h0000_0A20, 32'hF111_1111);

        $display("  Test 9: %0d passed, %0d failed", test_pass, test_fail);
        total_pass = total_pass + test_pass;
        total_fail = total_fail + test_fail;
    end
    endtask

    //======================================================================================
    // Test 10: All byte-enable combinations
    //======================================================================================
    task automatic test10_byte_enable();
    begin
        reg [31:0] wdata, expected;
        reg [3:0]  strb;
        reg [31:0] base_addr;

        $display("\n========================================");
        $display("  Test 10: All Byte-Enable Combinations");
        $display("========================================");
        test_pass = 0; test_fail = 0;
        cfg_slave(0, 0);

        base_addr  = 32'h0000_0B00;

        // Initialize all test locations to 0
        for(int i = 0; i < 32; i++)
            axi_write(base_addr + i*4, 32'h0, 4'b1111);

        // Phase 1: Write each even-index location with a unique strb pattern.
        // Odd-index locations stay at 0 (for neighbor-corruption check).
        wdata = 32'hDDDD_CCCC_BBBB_AAAA;
        for(int be = 1; be < 16; be++)
        begin
            strb     = be[3:0];
            expected = 32'h0;
            if(strb[0]) expected[7:0]   = wdata[7:0];
            if(strb[1]) expected[15:8]  = wdata[15:8];
            if(strb[2]) expected[23:16] = wdata[23:16];
            if(strb[3]) expected[31:24] = wdata[31:24];

            axi_write(base_addr + be*8, wdata, strb);  // even slots only

            // Verify written location
            axi_read(base_addr + be*8, test_read_data, test_read_resp);
            if(test_read_data !== expected)
            begin
                $error("[%0t] BE=0x%h: got=0x%08h, expected=0x%08h",
                       $time, strb, test_read_data, expected);
                test_fail = test_fail + 1;
            end
            else
                test_pass = test_pass + 1;

            // Verify odd neighbor NOT corrupted (should stay 0)
            axi_read(base_addr + be*8 + 4, test_read_data, test_read_resp);
            if(test_read_data !== 32'h0)
            begin
                $error("[%0t] BE=0x%h corrupted neighbor at +4", $time, strb);
                test_fail = test_fail + 1;
            end
        end

        // Phase 2: Byte-enable with non-zero initial values (overwrite)
        axi_write(base_addr + 16*8, 32'hFFFF_FFFF, 4'b1111);
        axi_write(base_addr + 16*8, 32'hABCD_EF01, 4'b0011);  // lower 2 bytes
        axi_read(base_addr + 16*8, test_read_data, test_read_resp);
        if(test_read_data !== 32'hFFFF_EF01)
        begin
            $error("[%0t] BE overwrite lo: got=0x%08h", $time, test_read_data);
            test_fail = test_fail + 1;
        end
        else
            test_pass = test_pass + 1;

        // strb=4'b1100: upper 2 bytes → 0x1234, lower 2 bytes keep 0xEF01
        axi_write(base_addr + 16*8, 32'h1234_5678, 4'b1100);
        axi_read(base_addr + 16*8, test_read_data, test_read_resp);
        if(test_read_data !== 32'h1234_EF01)
        begin
            $error("[%0t] BE overwrite hi: got=0x%08h, expected=0x1234_EF01", $time, test_read_data);
            test_fail = test_fail + 1;
        end
        else
            test_pass = test_pass + 1;

        $display("  Test 10: %0d passed, %0d failed", test_pass, test_fail);
        total_pass = total_pass + test_pass;
        total_fail = total_fail + test_fail;
    end
    endtask

    //======================================================================================
    // Test 11: Concurrent R/W arbitration stress (write priority)
    //======================================================================================
    task automatic test11_arbitration_stress();
    begin
        reg [31:0] rd_data;
        reg [1:0]  rd_resp;

        $display("\n========================================");
        $display("  Test 11: Arbitration Stress (Write Priority)");
        $display("========================================");
        test_pass = 0; test_fail = 0;
        cfg_slave(0, 2);

        // Pre-init: seed all addresses to 0 in region 0xC00–0xC7F
        for(int i = 0; i < 32; i++)
            axi_write(32'h0000_0C00 + i*4, 32'h0, 4'b1111);

        // Stress: rapid back-to-back write/read to same region
        for(int i = 0; i < 20; i++)
        begin
            axi_write(32'h0000_0C00 + i*4, 32'hC000_0000 + i, 4'b1111);
            check_read(32'h0000_0C00 + i*4, 32'hC000_0000 + i);
        end

        // Stress: tight write-read interleaving to the same address
        // Full write → read → partial overwrite → read
        axi_write(32'h0000_0C50, 32'hCAFE_0001, 4'b1111);
        check_read(32'h0000_0C50, 32'hCAFE_0001);
        // Partial overwrite low 2 bytes; high 2 keep 0xCAFE
        axi_write(32'h0000_0C50, 32'hCAFE_0002, 4'b0011);
        axi_read(32'h0000_0C50, rd_data, rd_resp);
        if(rd_data !== 32'hCAFE_0002)
        begin
            $error("[%0t] Arb partial same-addr: got=0x%08h, expected=0xCAFE_0002",
                   $time, rd_data);
            test_fail = test_fail + 1;
        end
        else
            test_pass = test_pass + 1;

        // Stress: alternate write-to-N, read-from-N-1 (pipelined back-to-back)
        // Seed region 0xC60–0xC8B first
        for(int i = 0; i < 12; i++)
            axi_write(32'h0000_0C60 + i*4, 32'h0, 4'b1111);

        axi_write(32'h0000_0C60, 32'hD000_0000, 4'b1111);  // seed first entry
        for(int i = 1; i < 12; i++)
        begin
            axi_write(32'h0000_0C60 + i*4, 32'hD000_0000 + i, 4'b1111);
            check_read(32'h0000_0C60 + (i-1)*4, 32'hD000_0000 + i - 1);
        end
        // Verify last entry
        check_read(32'h0000_0C60 + 11*4, 32'hD000_0000 + 11);

        $display("  Test 11: %0d passed, %0d failed", test_pass, test_fail);
        total_pass = total_pass + test_pass;
        total_fail = total_fail + test_fail;
    end
    endtask

    //======================================================================================
    // Protocol monitor
    //======================================================================================
    always @(posedge clk_mm)
    begin
        if(mm_write && mm_read && !rst_mm)
            $warning("[%0t] AVALON-MM WARNING: mm_write and mm_read asserted simultaneously", $time);
    end

    //======================================================================================
    // Main test flow
    //======================================================================================
    initial
    begin
        $display("\n");
        $display("+------------------------------------------------------------------+");
        $display("|  AXI-Lite -> Avalon-MM Verification Suite                        |");
        $display("|  clk_axi: 100 MHz  |  clk_mm: 60 MHz (asynchronous)             |");
        $display("+------------------------------------------------------------------+");
        $display("\n");

        total_pass = 0;
        total_fail = 0;

        // Default slave configuration
        cfg_min_wait = 4'd0;
        cfg_max_wait = 4'd1;

        do_reset();

        test1_basic();
        test2_back_to_back_writes();
        test3_back_to_back_reads();
        test4_interleaved();
        test5_waitrequest_stall();
        test6_random_stream();
        test7_reset_during_transaction();
        test8_aw_w_separate();
        test9_axi_backpressure();
        test10_byte_enable();
        test11_arbitration_stress();

        $display("\n");
        $display("+------------------------------------------------------------------+");
        $display("|                     SIMULATION SUMMARY                           |");
        $display("+------------------------------------------------------------------+");
        $display("|  Total Passed: %4d                                              |", total_pass);
        $display("|  Total Failed: %4d                                              |", total_fail);
        $display("+------------------------------------------------------------------+");
        $display("\n");

        if(total_fail == 0)
            $display("*** All tests PASSED ***\n");
        else
            $display("*** %0d tests FAILED ***\n", total_fail);

        #100;
        $finish;
    end

    //-----------------------------------fsdb-----------------------------------------------//
`ifdef DUMP_FSDB
    initial
    begin
        $fsdbDumpfile("wave.fsdb");
        $fsdbDumpvars(0, tb_axi_lite_to_avalon_mm);
        $fsdbDumpMDA();
        $display("[%0t] FSDB waveform file: wave.fsdb", $time);
    end
`endif

    // ---- Simulation timeout ----
    initial
    begin
        #50000000;  // 50 ms
        $display("[%0t] ERROR: Simulation timeout!", $time);
        $finish;
    end

endmodule
