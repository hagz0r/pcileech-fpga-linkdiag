`timescale 1ns / 1ps
//
// Testbench for pcileech_pcie_diag + pcileech_pcie_diag_lanes.
// Writes diag_dump.txt in the LeechCore "-vv" hex dump format so that
// tools/decode_diag.py can be checked against a known scenario:
//   PERST# rises at 100us, falls at 600us, rises again at 700us
//   LTSSM: Detect -> Polling -> Configuration -> L0 (370us) -> Recovery -> L0 -> reset
//   lane0: receiver detected, clean comma stream 150..400us (GOOD windows)
//   lane1: nothing at all
//   lane2: receiver detected, commas + an 8b10b error every 50 cycles (not GOOD)
//   lane3: noise (error every cycle, comma every 3 cycles)
//
module tb_diag;
    reg clk_sys = 0, clk_pcie = 0, refclk = 0;
    always #5     clk_sys  = ~clk_sys;      // 100 MHz
    always #4     clk_pcie = ~clk_pcie;     // 125 MHz
    always #5.003 refclk   = ~refclk;       // ~100 MHz, asynchronous
    reg [63:0] refcnt = 0;
    always @ ( posedge refclk ) refcnt <= refcnt + 1;

    reg         rst = 1;
    reg         perst_n = 0;
    reg [5:0]   ltssm = 0;
    reg         phy_up = 0, lnk_up = 0, usr_rst = 1;
    reg [11:0]  rxstatus = 0;
    reg [3:0]   commadet = 0;
    reg [31:0]  nit = 0, dsp = 0;
    reg [3:0]   pmard = 0, cpll = 0;
    reg         qpll = 0;
    reg [4:0]   rst_fsm = 5'h1;
    reg         rst_idle = 0, qrst_idle = 1, rate_idle = 1;
    reg [4:0]   rate_fsm0 = 0;

    wire [31:0]   lf, pe;
    wire [2:0]    fe;
    wire [255:0]  ls;
    wire          clrp;
    wire [2239:0] diag;

    pcileech_pcie_diag_lanes i_lanes(
        .clk_pcie(clk_pcie), .clr(clrp),
        .rxstatus(rxstatus), .rxcommadet(commadet), .rxnotintable(nit), .rxdisperr(dsp),
        .rxpmaresetdone(pmard), .cpll_lock(cpll), .qpll_lock(qpll),
        .rst_fsm(rst_fsm), .rst_idle(rst_idle), .qrst_idle(qrst_idle), .rate_idle(rate_idle), .rate_fsm0(rate_fsm0),
        .lane_flags_live(lf), .phy_extra_live(pe), .first_evt_live(fe), .lane_stats(ls));

    pcileech_pcie_diag i_diag(
        .clk_sys(clk_sys), .rst(rst), .diag_clear(1'b0),
        .pcie_perst_n(perst_n), .refclk_mon(refcnt[9]),
        .clk_pcie(clk_pcie), .pl_ltssm_state(ltssm), .pl_phy_lnk_up(phy_up),
        .user_lnk_up(lnk_up), .user_reset(usr_rst),
        .pl_initial_link_width(3'd3), .pl_sel_lnk_rate(1'b0), .pl_sel_lnk_width(2'd2),
        .pl_lane_reversal_mode(2'd0), .pl_link_partner_gen2_supported(1'b1), .pl_received_hot_rst(1'b0),
        .lane_flags_live(lf), .phy_extra_live(pe), .first_evt_live(fe), .lane_stats_live(ls),
        .clr_pcie_out(clrp), .diag(diag));

    // ---- per-lane RX stimulus (clk_pcie domain)
    reg  stream_on = 0;
    integer cyc = 0;
    always @ ( posedge clk_pcie ) begin
        cyc <= cyc + 1;
        commadet <= 4'b0000;
        nit      <= 32'h0;
        dsp      <= 32'h0;
        if ( stream_on ) begin
            // lane 0: clean, comma every 8 cycles
            commadet[0] <= (cyc % 8 == 0);
            // lane 2: comma every 8 cycles, 8b10b error every 50 cycles
            commadet[2] <= (cyc % 8 == 4);
            nit[16]     <= (cyc % 50 == 7);
            // lane 3: noise
            commadet[3] <= (cyc % 3 == 0);
            nit[24]     <= 1'b1;
            dsp[25]     <= (cyc % 2 == 0);
        end
    end

    task automatic at_time(input longint t_ns);
        while ( $time < t_ns ) @( posedge clk_sys );
    endtask

    task automatic goto_state(input [5:0] s);
        begin
            @( posedge clk_pcie ) ltssm <= s;
        end
    endtask

    task automatic rxdet_pulse(input [3:0] lanes);
        begin
            @( posedge clk_pcie );
            rxstatus <= { lanes[3] ? 3'b011 : 3'b000, lanes[2] ? 3'b011 : 3'b000, lanes[1] ? 3'b011 : 3'b000, lanes[0] ? 3'b011 : 3'b000 };
            @( posedge clk_pcie );
            rxstatus <= 12'h0;
        end
    endtask

    // ---- dump CORE-RO in LeechCore Util_PrintHexAscii-like format
    task automatic dump(input string fname);
        integer f;
        reg [2559:0] ro;
        begin
            ro = 0;
            ro[15:0]    = 16'hab89;
            ro[63:32]   = 32'd320;
            ro[71:64]   = 8'd4;
            ro[79:72]   = 8'd15;
            ro[87:80]   = 8'd3;
            ro[272]     = 1'b1;
            ro[273]     = perst_n;
            ro[319:288] = 32'hd1a90001;
            ro[2559:320] = diag;
            f = $fopen(fname, "w");
            $fdisplay(f, "");
            $fdisplay(f, "----- FPGA DEVICE CONFIG REGISTERS: CORE-READ-ONLY     SIZE: 320 BYTES -----");
            for ( int i = 0; i < 320; i += 16 ) begin
                $fwrite(f, "%04x    ", i);
                for ( int j = 0; j < 16; j++ ) begin
                    $fwrite(f, "%02x ", ro[(i+j)*8 +: 8]);
                    if ( j == 7 ) $fwrite(f, " ");
                end
                $fwrite(f, "  ................\n");
            end
            $fdisplay(f, "");
            $fdisplay(f, "----- FPGA DEVICE CONFIG REGISTERS: CORE-READ-WRITE    SIZE: 240 BYTES -----");
            $fclose(f);
        end
    endtask

    initial begin
        #640    rst = 0;
        // GT reset FSM: PLL lock, then reset done
        #4360   rst_fsm = 5'h5;
        #5000   qpll = 1; cpll = 4'hf;
        #20000  rst_fsm = 5'h0; rst_idle = 1; pmard = 4'hf;
        // PERST# deassert at 100us
        at_time(100_000);  perst_n = 1;
        at_time(120_000);  goto_state(6'h01);
        at_time(125_000);  goto_state(6'h02);
        at_time(126_000);  rxdet_pulse(4'b0101);
        at_time(127_000);  goto_state(6'h04);
        at_time(150_000);  stream_on = 1;
        at_time(300_000);  goto_state(6'h05);
        at_time(310_000);  goto_state(6'h0b);
        at_time(320_000);  goto_state(6'h0c);
        at_time(330_000);  goto_state(6'h0d);
        at_time(340_000);  goto_state(6'h0f);
        at_time(350_000);  goto_state(6'h11);
        at_time(360_000);  goto_state(6'h15);
        at_time(370_000);  goto_state(6'h16); phy_up = 1;
        at_time(380_000);  lnk_up = 1; usr_rst = 0;
        at_time(400_000);  stream_on = 0;
        at_time(500_000);  goto_state(6'h1c);
        at_time(510_000);  goto_state(6'h16);
        // PERST# assert at 600us, deassert again at 700us
        at_time(600_000);  perst_n = 0; goto_state(6'h00); phy_up = 0; lnk_up = 0; usr_rst = 1;
        at_time(700_000);  perst_n = 1;
        at_time(720_000);  goto_state(6'h01);
        at_time(725_000);  goto_state(6'h02);
        at_time(726_000);  rxdet_pulse(4'b0001);
        at_time(727_000);  goto_state(6'h03);
        at_time(740_000);  goto_state(6'h00);
        at_time(1_000_000);
        dump("diag_dump.txt");
        $display("TB: lane_flags sticky = %08x  phy_extra = %08x", i_diag.lane_flags, i_diag.phy_extra);
        $display("TB: DONE at %0t", $time);
        $finish;
    end
endmodule
