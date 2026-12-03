//
// PCILeech FPGA - PCIe link-training diagnostics (CaptainDMA 35T, x4 build).
//
// Records what happens on the PCIe link even when the link never comes up and
// exposes it in the CORE read-only register bank (bytes 0x28..0x13F), which is
// readable over USB/FT601 without any PCIe link. LeechCore prints the whole
// bank with "-vv" ("FPGA DEVICE CONFIG REGISTERS: CORE-READ-ONLY").
//
// Time unit "t10" everywhere = 1024 system clock cycles = 10.24 us since the
// FPGA was configured.
//
// Byte layout (absolute offsets in CORE-RO, little endian):
//   0x28 u16  magic 0xD1A9
//   0x2A u16  flags_now (see below)
//   0x2C u32  t10 now
//   0x30 u16  PERST# deassert (rise) count     0x32 u16 PERST# assert (fall) count
//   0x34 u32  t10 first PERST# rise            0x38 u32 t10 last PERST# rise
//   0x3C u32  t10 last PERST# fall
//   0x40 u32  t10 REFCLK first seen            0x44 u32 t10 REFCLK last seen
//   0x48 u16  REFCLK edges in last 655us win   0x4A u16 REFCLK lost count
//   0x4C u32  t10 user_clk first seen          0x50 u32 t10 user_clk last seen
//   0x54 u16  user_clk edges in last window    0x56 u16 user_clk lost count
//   0x58 u32  t10 of last snapshot from the PCIe clock domain
//   --- snapshot from the PCIe (user_clk) domain, 0x5C..0x11F ---
//   0x5C u8   LTSSM now          0x5D u8  LTSSM numeric max   0x5E u16 link info @ first phy link up
//   0x60 u64  LTSSM states-visited bitmap (bit n = state n seen)
//   0x68 u16  #transitions  0x6A #Polling.Active entries  0x6C #Polling.Compliance entries  0x6E #Cfg entries
//   0x70 u16  #L0 entries   0x72 #Recovery entries        0x74 #Detect.ActiveSecond entries 0x76 #Hot reset entries
//   0x78 u32  t10 first Polling.Active   0x7C u32 t10 first Configuration   0x80 u32 t10 first phy link up
//   0x84 u32  user_clk cycle counter
//   0x88 u32  per-lane sticky flags      0x8C u32 PHY extra (current values)
//   0x90 u8   #entries in first-trace    0x91 u8 next write index of last-trace ring
//   0x92 u16  sticky flags (bit0 phy_lnk_up seen, bit1 user_lnk_up seen, bit2 user_reset released, bit3 hot reset seen)
//   0x94 u32  t10 first receiver detected (any lane)   0x98 u32 t10 first GOOD 8b10b window (any lane)
//   0x9C u32  t10 first window with >=64 commas (any lane)
//   0xA0 24 x u32  first 24 LTSSM transitions: [31:26] state, [25:0] t10
//   0x100 8 x u32  last 8 LTSSM transitions (ring)
//   0x120..0x13F per-lane statistics (see pcileech_pcie_diag_lanes)
//
// flags_now bits: 0 PERST# high (deasserted), 1 REFCLK alive, 2 user_clk alive,
//   3 REFCLK ever seen, 4 user_clk ever seen, 5 snapshot ever received,
//   6 pl_phy_lnk_up now, 7 user_lnk_up now, 8 user_reset now
//

`timescale 1ns / 1ps

module pcileech_pcie_diag #(
    parameter DIAG_BITS      = 2240,    // CORE-RO bytes 0x28..0x13F
    parameter LANE_FLAG_BITS = 32,
    parameter PHY_EXTRA_BITS = 32
) (
    input                       clk_sys,
    input                       rst,
    input                       diag_clear,         // clk_sys domain, level

    input                       pcie_perst_n,       // async
    input                       refclk_mon,         // async slow toggle derived from REFCLK

    input                       clk_pcie,
    input   [5:0]               pl_ltssm_state,
    input                       pl_phy_lnk_up,
    input                       user_lnk_up,
    input                       user_reset,
    input   [2:0]               pl_initial_link_width,
    input                       pl_sel_lnk_rate,
    input   [1:0]               pl_sel_lnk_width,
    input   [1:0]               pl_lane_reversal_mode,
    input                       pl_link_partner_gen2_supported,
    input                       pl_received_hot_rst,
    input   [LANE_FLAG_BITS-1:0] lane_flags_live,   // clk_pcie domain, OR-ed into sticky flags
    input   [PHY_EXTRA_BITS-1:0] phy_extra_live,    // clk_pcie domain, current values
    input   [2:0]               first_evt_live,     // clk_pcie domain, t10 of first occurrence recorded
    input   [255:0]             lane_stats_live,    // clk_pcie domain, copied to 0x120..0x13F

    output                      clr_pcie_out,       // diag_clear synchronized to clk_pcie
    output  [DIAG_BITS-1:0]     diag
);

    // ------------------------------------------------------------------------
    // SYSTEM CLOCK DOMAIN: time base, PERST#, clock monitors
    // ------------------------------------------------------------------------

    reg     [47:0]  tick = 0;
    always @ ( posedge clk_sys )
        tick <= tick + 1;
    wire    [31:0]  t10 = tick[41:10];
    wire            win_end = (tick[15:0] == 16'hffff);   // 655.36 us window

    (* ASYNC_REG = "TRUE" *) reg [2:0] perst_s = 3'b000;
    reg             perst_d = 1'b0;
    reg     [15:0]  perst_rise_cnt = 0;
    reg     [15:0]  perst_fall_cnt = 0;
    reg     [31:0]  perst_first_rise_t = 0;
    reg     [31:0]  perst_last_rise_t = 0;
    reg     [31:0]  perst_last_fall_t = 0;
    wire            perst_n_q = perst_s[2];

    always @ ( posedge clk_sys ) begin
        perst_s <= {perst_s[1:0], pcie_perst_n};
        perst_d <= perst_n_q;
        if ( rst || diag_clear ) begin
            perst_rise_cnt      <= 0;
            perst_fall_cnt      <= 0;
            perst_first_rise_t  <= 0;
            perst_last_rise_t   <= 0;
            perst_last_fall_t   <= 0;
        end
        else begin
            if ( perst_n_q && !perst_d ) begin
                if ( perst_rise_cnt != 16'hffff ) perst_rise_cnt <= perst_rise_cnt + 1;
                if ( perst_rise_cnt == 0 ) perst_first_rise_t <= t10;
                perst_last_rise_t <= t10;
            end
            if ( !perst_n_q && perst_d ) begin
                if ( perst_fall_cnt != 16'hffff ) perst_fall_cnt <= perst_fall_cnt + 1;
                perst_last_fall_t <= t10;
            end
        end
    end

    // user_clk heartbeat toggle (generated in the PCIe domain, monitored here)
    reg     [31:0]  cnt_pcie = 0;
    always @ ( posedge clk_pcie )
        cnt_pcie <= cnt_pcie + 1;

    wire            refclk_alive, refclk_seen, userclk_alive, userclk_seen;
    wire    [31:0]  refclk_first_t, refclk_last_t, userclk_first_t, userclk_last_t;
    wire    [15:0]  refclk_win, refclk_lost, userclk_win, userclk_lost;

    pcileech_pcie_diag_clkmon i_mon_refclk (
        .clk_sys    ( clk_sys           ),
        .clr        ( rst || diag_clear ),
        .t10        ( t10               ),
        .win_end    ( win_end           ),
        .mon_tgl    ( refclk_mon        ),
        .first_t    ( refclk_first_t    ),
        .last_t     ( refclk_last_t     ),
        .win_edges  ( refclk_win        ),
        .lost_cnt   ( refclk_lost       ),
        .alive      ( refclk_alive      ),
        .seen       ( refclk_seen       )
    );

    pcileech_pcie_diag_clkmon i_mon_userclk (
        .clk_sys    ( clk_sys           ),
        .clr        ( rst || diag_clear ),
        .t10        ( t10               ),
        .win_end    ( win_end           ),
        .mon_tgl    ( cnt_pcie[9]       ),
        .first_t    ( userclk_first_t   ),
        .last_t     ( userclk_last_t    ),
        .win_edges  ( userclk_win       ),
        .lost_cnt   ( userclk_lost      ),
        .alive      ( userclk_alive     ),
        .seen       ( userclk_seen      )
    );

    // level signals from the PCIe core, synchronized for "now" flags
    (* ASYNC_REG = "TRUE" *) reg [1:0] s_phy_up = 0;
    (* ASYNC_REG = "TRUE" *) reg [1:0] s_lnk_up = 0;
    (* ASYNC_REG = "TRUE" *) reg [1:0] s_usr_rst = 0;
    always @ ( posedge clk_sys ) begin
        s_phy_up  <= {s_phy_up[0],  pl_phy_lnk_up};
        s_lnk_up  <= {s_lnk_up[0],  user_lnk_up};
        s_usr_rst <= {s_usr_rst[0], user_reset};
    end

    // ------------------------------------------------------------------------
    // PCIe CLOCK DOMAIN: LTSSM recorder
    // ------------------------------------------------------------------------

    // time base into the PCIe domain via gray code (changes every 10.24 us)
    reg     [31:0]  t10_gray_sys = 0;
    always @ ( posedge clk_sys )
        t10_gray_sys <= t10 ^ (t10 >> 1);
    (* ASYNC_REG = "TRUE" *) reg [31:0] t10_gray_p1 = 0;
    (* ASYNC_REG = "TRUE" *) reg [31:0] t10_gray_p2 = 0;
    reg     [31:0]  t10_p = 0;
    function automatic [31:0] gray2bin(input [31:0] g);
        integer i;
        begin
            gray2bin[31] = g[31];
            for ( i = 30; i >= 0; i = i - 1 )
                gray2bin[i] = gray2bin[i+1] ^ g[i];
        end
    endfunction
    always @ ( posedge clk_pcie ) begin
        t10_gray_p1 <= t10_gray_sys;
        t10_gray_p2 <= t10_gray_p1;
        t10_p       <= gray2bin(t10_gray_p2);
    end

    (* ASYNC_REG = "TRUE" *) reg [1:0] clr_p = 2'b00;
    always @ ( posedge clk_pcie )
        clr_p <= {clr_p[0], diag_clear};
    wire            clr_pcie = clr_p[1];
    assign          clr_pcie_out = clr_pcie;

    localparam NF = 24;
    localparam NL = 8;

    reg     [5:0]   ltssm_q         = 6'h00;
    reg     [5:0]   ltssm_prev      = 6'h3f;    // invalid -> first real state is recorded
    reg     [5:0]   ltssm_max       = 6'h00;
    reg     [63:0]  ltssm_seen      = 64'h0;
    reg     [15:0]  n_trans         = 0;
    reg     [15:0]  n_polling       = 0;
    reg     [15:0]  n_compl         = 0;
    reg     [15:0]  n_cfg           = 0;
    reg     [15:0]  n_l0            = 0;
    reg     [15:0]  n_rec           = 0;
    reg     [15:0]  n_actsec        = 0;
    reg     [15:0]  n_hotrst        = 0;
    reg     [31:0]  t_first_polling = 0;
    reg     [31:0]  t_first_cfg     = 0;
    reg     [31:0]  t_first_phy_up  = 0;
    reg     [15:0]  link_info       = 0;
    reg             phy_up_seen     = 0;
    reg             lnk_up_seen     = 0;
    reg             rst_rel_seen    = 0;
    reg             hot_seen        = 0;
    reg     [LANE_FLAG_BITS-1:0] lane_flags = 0;
    reg     [PHY_EXTRA_BITS-1:0] phy_extra  = 0;
    reg     [31:0]  t_first_evt [0:2];
    reg     [2:0]   evt_seen        = 0;
    reg     [31:0]  trace_first [0:NF-1];
    reg     [31:0]  trace_last  [0:NL-1];
    reg     [7:0]   n_first         = 0;
    reg     [2:0]   last_idx        = 0;

    // (loop variables are declared locally in each for statement)
    initial begin
        for ( int i = 0; i < NF; i++ ) trace_first[i] = 32'h0;
        for ( int i = 0; i < NL; i++ ) trace_last[i]  = 32'h0;
        for ( int i = 0; i < 3; i++ )  t_first_evt[i] = 32'h0;
    end

    wire    [5:0]   st          = ltssm_q;
    wire            st_change   = (st != ltssm_prev);
    wire    [31:0]  trace_entry = {st, t10_p[25:0]};
    wire            st_compl    = (st >= 6'h06) && (st <= 6'h0a);
    wire            prev_compl  = (ltssm_prev >= 6'h06) && (ltssm_prev <= 6'h0a);

    function automatic [15:0] sat_inc(input [15:0] v);
        sat_inc = (v == 16'hffff) ? v : (v + 1);
    endfunction

    always @ ( posedge clk_pcie ) begin
        ltssm_q <= pl_ltssm_state;
        if ( clr_pcie ) begin
            ltssm_prev      <= 6'h3f;
            ltssm_max       <= 6'h00;
            ltssm_seen      <= 64'h0;
            n_trans         <= 0;
            n_polling       <= 0;
            n_compl         <= 0;
            n_cfg           <= 0;
            n_l0            <= 0;
            n_rec           <= 0;
            n_actsec        <= 0;
            n_hotrst        <= 0;
            t_first_polling <= 0;
            t_first_cfg     <= 0;
            t_first_phy_up  <= 0;
            link_info       <= 0;
            phy_up_seen     <= 0;
            lnk_up_seen     <= 0;
            rst_rel_seen    <= 0;
            hot_seen        <= 0;
            lane_flags      <= 0;
            n_first         <= 0;
            last_idx        <= 0;
            evt_seen        <= 0;
            for ( int i = 0; i < NF; i++ ) trace_first[i] <= 32'h0;
            for ( int i = 0; i < NL; i++ ) trace_last[i]  <= 32'h0;
            for ( int i = 0; i < 3; i++ )  t_first_evt[i] <= 32'h0;
        end
        else begin
            ltssm_prev      <= st;
            ltssm_seen[st]  <= 1'b1;
            if ( st > ltssm_max ) ltssm_max <= st;
            if ( st_change ) begin
                n_trans <= sat_inc(n_trans);
                if ( st == 6'h04 ) begin
                    n_polling <= sat_inc(n_polling);
                    if ( n_polling == 0 ) t_first_polling <= t10_p;
                end
                if ( st_compl && !prev_compl )  n_compl  <= sat_inc(n_compl);
                if ( st == 6'h0b ) begin
                    n_cfg <= sat_inc(n_cfg);
                    if ( n_cfg == 0 ) t_first_cfg <= t10_p;
                end
                if ( st == 6'h16 )              n_l0     <= sat_inc(n_l0);
                if ( st == 6'h1c )              n_rec    <= sat_inc(n_rec);
                if ( st == 6'h03 )              n_actsec <= sat_inc(n_actsec);
                if ( st == 6'h21 )              n_hotrst <= sat_inc(n_hotrst);
                if ( n_first < NF ) begin
                    trace_first[n_first[4:0]] <= trace_entry;
                    n_first <= n_first + 1;
                end
                trace_last[last_idx] <= trace_entry;
                last_idx <= last_idx + 1;
            end
            if ( pl_phy_lnk_up && !phy_up_seen ) begin
                phy_up_seen     <= 1'b1;
                t_first_phy_up  <= t10_p;
                link_info       <= {6'h0, pl_link_partner_gen2_supported, pl_lane_reversal_mode, pl_sel_lnk_width, pl_sel_lnk_rate, 1'b0, pl_initial_link_width};
            end
            if ( user_lnk_up )          lnk_up_seen  <= 1'b1;
            if ( !user_reset )          rst_rel_seen <= 1'b1;
            if ( pl_received_hot_rst )  hot_seen     <= 1'b1;
            lane_flags <= lane_flags | lane_flags_live;
            for ( int i = 0; i < 3; i++ ) begin
                if ( first_evt_live[i] && !evt_seen[i] ) begin
                    evt_seen[i]    <= 1'b1;
                    t_first_evt[i] <= t10_p;
                end
            end
        end
        phy_extra <= phy_extra_live;
    end

    // ------------------------------------------------------------------------
    // SNAPSHOT: PCIe domain -> system domain (copied every 4096 user_clk cycles)
    // ------------------------------------------------------------------------

    localparam SNAP_BITS = (16'h140 - 16'h5c) * 8;     // 1824

    wire    [NF*32-1:0] trace_first_flat;
    wire    [NL*32-1:0] trace_last_flat;
    genvar g;
    generate
        for ( g = 0; g < NF; g = g + 1 ) begin : gen_tf
            assign trace_first_flat[32*g +: 32] = trace_first[g];
        end
        for ( g = 0; g < NL; g = g + 1 ) begin : gen_tl
            assign trace_last_flat[32*g +: 32] = trace_last[g];
        end
    endgenerate

    wire    [15:0]  flags_p = {12'h0, hot_seen, rst_rel_seen, lnk_up_seen, phy_up_seen};

    wire [SNAP_BITS-1:0] live_vec = {
        lane_stats_live,                    // 0x120 .. 0x13F
        trace_last_flat,                    // 0x100
        trace_first_flat,                   // 0x0A0
        t_first_evt[2],                     // 0x09C first window with >=64 commas (any lane)
        t_first_evt[1],                     // 0x098 first GOOD window (any lane)
        t_first_evt[0],                     // 0x094 first receiver detected (any lane)
        flags_p,                            // 0x092
        5'h0, last_idx,                     // 0x091
        n_first,                            // 0x090
        phy_extra,                          // 0x08C
        lane_flags,                         // 0x088
        cnt_pcie,                           // 0x084
        t_first_phy_up,                     // 0x080
        t_first_cfg,                        // 0x07C
        t_first_polling,                    // 0x078
        n_hotrst, n_actsec, n_rec, n_l0,    // 0x076 .. 0x070
        n_cfg, n_compl, n_polling, n_trans, // 0x06E .. 0x068
        ltssm_seen,                         // 0x060
        link_info,                          // 0x05E
        2'b00, ltssm_max,                   // 0x05D
        2'b00, st                           // 0x05C
    };

    reg     [SNAP_BITS-1:0] snap_p = 0;
    reg             snap_tgl = 1'b0;
    reg     [11:0]  snap_div = 0;
    always @ ( posedge clk_pcie ) begin
        snap_div <= snap_div + 1;
        if ( snap_div == 12'h000 ) begin
            snap_p   <= live_vec;
            snap_tgl <= ~snap_tgl;
        end
    end

    (* ASYNC_REG = "TRUE" *) reg [2:0] snap_tgl_s = 3'b000;
    reg     [2:0]   snap_wait = 0;
    reg     [SNAP_BITS-1:0] snap_sys = 0;
    reg     [31:0]  snap_t = 0;
    reg             snap_seen = 1'b0;
    always @ ( posedge clk_sys ) begin
        snap_tgl_s <= {snap_tgl_s[1:0], snap_tgl};
        if ( snap_tgl_s[2] != snap_tgl_s[1] )
            snap_wait <= 3'd4;
        else if ( snap_wait != 0 )
            snap_wait <= snap_wait - 1;
        if ( snap_wait == 3'd1 ) begin
            snap_sys  <= snap_p;
            snap_t    <= t10;
            snap_seen <= 1'b1;
        end
    end

    // ------------------------------------------------------------------------
    // OUTPUT LAYOUT (system clock domain)
    // ------------------------------------------------------------------------

    wire    [15:0]  flags_now = {
        7'h0,
        s_usr_rst[1],       // 8
        s_lnk_up[1],        // 7
        s_phy_up[1],        // 6
        snap_seen,          // 5
        userclk_seen,       // 4
        refclk_seen,        // 3
        userclk_alive,      // 2
        refclk_alive,       // 1
        perst_n_q           // 0
    };

    wire [(16'h5c - 16'h28)*8-1:0] sys_vec = {
        snap_t,                             // 0x58
        userclk_lost, userclk_win,          // 0x56, 0x54
        userclk_last_t,                     // 0x50
        userclk_first_t,                    // 0x4C
        refclk_lost, refclk_win,            // 0x4A, 0x48
        refclk_last_t,                      // 0x44
        refclk_first_t,                     // 0x40
        perst_last_fall_t,                  // 0x3C
        perst_last_rise_t,                  // 0x38
        perst_first_rise_t,                 // 0x34
        perst_fall_cnt, perst_rise_cnt,     // 0x32, 0x30
        t10,                                // 0x2C
        flags_now,                          // 0x2A
        16'hd1a9                            // 0x28
    };

    // sys_vec (0x28..0x5B) + snapshot (0x5C..0x13F) fill DIAG_BITS exactly
    assign diag = { snap_sys, sys_vec };

endmodule



// ----------------------------------------------------------------------------
// Per-lane PHY observation from the pcie_7x "transceiver control and status"
// ports (en_transceiver_status_ports = true). LANES must be 4.
//
// Inputs from the PIPE wrapper:
//   fast group (rxstatus/rxcommadet/rxnotintable/rxdisperr): RXUSRCLK = PCLK,
//     same MMCM as user_clk -> registered directly, timed by Vivado
//   slow group (pll locks, rxpmaresetdone, reset/rate FSM): 2FF synchronizer,
//     first stage false-pathed in the XDC
// Note: RX electrical idle / RXVALID are NOT exported by the core (only in its
// PCIE_DEBUG_MODE), so "host is really transmitting" is judged from 8b10b
// statistics: per 4096 user_clk window (32.8 us) count comma detects and
// decode/disparity error cycles. A clean TS1/TS2 stream gives ~500 commas and
// 0 errors per window; an idle/noisy input gives errors in most cycles.
//
// lane_flags_live byte n (pcileech_pcie_diag makes them sticky -> CORE-RO 0x88):
//   bit0 RXDET   rxstatus==011  : our TX on lane n detected the host's receiver termination
//   bit1 GOOD    window with >=64 commas and <=4 error cycles (real 8b10b stream from the host)
//   bit2 COMMA   any comma detected (also happens on noise)
//   bit3 SKP     rxstatus==001/010 : elastic buffer added/removed SKP (real SKP OS received)
//   bit4 DECERR  rxstatus==100 or rxnotintable
//   bit5 DISPERR rxstatus==111 or rxdisperr
//   bit6 EBUF    rxstatus==101/110 (elastic buffer overflow/underflow)
//   bit7 PMARD   rxpmaresetdone seen high
// phy_extra_live (current, CORE-RO 0x8C): [4:0] GTP reset FSM, [5] rst_idle, [6] qrst_idle,
//   [7] rate_idle, [11:8] rxpmaresetdone, [15:12] cpll_lock, [16] qpll_lock, [21:17] rate FSM lane 0
// first_evt_live (t10 of first occurrence, CORE-RO 0x94/0x98/0x9C):
//   [0] RXDET on any lane, [1] GOOD window on any lane, [2] window with >=64 commas on any lane
// lane_stats (CORE-RO 0x120..0x13F):
//   0x120 u8[4]  max commas per window, divided by 4 (saturates at 1023 commas)
//   0x124 u8[4]  min error cycles in a window that had >=64 commas (0xFF = no such window)
//   0x128 u16[4] number of GOOD windows
//   0x130 u16[4] number of receiver-detected events (rising edges of rxstatus==011)
//   0x138 u16[4] number of windows with >=64 commas
// ----------------------------------------------------------------------------
module pcileech_pcie_diag_lanes #(
    parameter LANES = 4
) (
    input                       clk_pcie,
    input                       clr,                // clk_pcie domain
    // fast group (PCLK)
    input   [LANES*3-1:0]       rxstatus,
    input   [LANES-1:0]         rxcommadet,
    input   [LANES*8-1:0]       rxnotintable,
    input   [LANES*8-1:0]       rxdisperr,
    // slow group (async)
    input   [LANES-1:0]         rxpmaresetdone,
    input   [LANES-1:0]         cpll_lock,
    input                       qpll_lock,
    input   [4:0]               rst_fsm,
    input                       rst_idle,
    input                       qrst_idle,
    input                       rate_idle,
    input   [4:0]               rate_fsm0,
    output  reg [31:0]          lane_flags_live = 0,
    output  reg [31:0]          phy_extra_live  = 0,
    output  reg [2:0]           first_evt_live  = 0,
    output  [255:0]             lane_stats
);
    // ---- fast group: one register stage in user_clk (timed path from PCLK)
    reg [LANES*3-1:0]   f_st  = 0;
    reg [LANES-1:0]     f_cd  = 0;
    reg [LANES*8-1:0]   f_nit = 0;
    reg [LANES*8-1:0]   f_dsp = 0;
    always @ ( posedge clk_pcie ) begin
        f_st  <= rxstatus;
        f_cd  <= rxcommadet;
        f_nit <= rxnotintable;
        f_dsp <= rxdisperr;
    end

    // ---- slow group: 2FF synchronizer
    localparam SW = LANES*2 + 1 + 5 + 3 + 5;
    wire [SW-1:0] sl_raw = { rxpmaresetdone, cpll_lock, qpll_lock, rst_fsm, rst_idle, qrst_idle, rate_idle, rate_fsm0 };
    (* ASYNC_REG = "TRUE" *) reg [SW-1:0] sl_s1 = 0;
    (* ASYNC_REG = "TRUE" *) reg [SW-1:0] sl_s2 = 0;
    always @ ( posedge clk_pcie ) begin
        sl_s1 <= sl_raw;
        sl_s2 <= sl_s1;
    end
    wire [LANES-1:0]    q_pmard, q_cpll;
    wire                q_qpll, q_rst_idle, q_qrst_idle, q_rate_idle;
    wire [4:0]          q_rst_fsm, q_rate_fsm0;
    assign { q_pmard, q_cpll, q_qpll, q_rst_fsm, q_rst_idle, q_qrst_idle, q_rate_idle, q_rate_fsm0 } = sl_s2;

    // ---- per-lane decode (combinational on the registered fast group)
    reg [LANES-1:0] l_rxdet, l_comma, l_skp, l_decerr, l_disperr, l_ebuf, l_err;
    always_comb begin
        for ( int n = 0; n < LANES; n++ ) begin
            l_rxdet[n]   = (f_st[3*n +: 3] == 3'b011);
            l_comma[n]   = f_cd[n];
            l_skp[n]     = (f_st[3*n +: 3] == 3'b001) || (f_st[3*n +: 3] == 3'b010);
            l_decerr[n]  = (f_st[3*n +: 3] == 3'b100) || (|f_nit[8*n +: 8]);
            l_disperr[n] = (f_st[3*n +: 3] == 3'b111) || (|f_dsp[8*n +: 8]);
            l_ebuf[n]    = (f_st[3*n +: 3] == 3'b101) || (f_st[3*n +: 3] == 3'b110);
            l_err[n]     = l_decerr[n] || l_disperr[n];
        end
    end

    // ---- per-lane window statistics
    function automatic [15:0] sat16(input [15:0] v);
        sat16 = (v == 16'hffff) ? v : (v + 1);
    endfunction

    reg [11:0]      win     = 0;
    wire            win_end = (win == 12'hfff);
    reg [9:0]       c_cnt   [0:LANES-1];
    reg [9:0]       e_cnt   [0:LANES-1];
    reg [7:0]       max_c   [0:LANES-1];
    reg [7:0]       min_e   [0:LANES-1];
    reg [15:0]      n_good  [0:LANES-1];
    reg [15:0]      n_rxdet [0:LANES-1];
    reg [15:0]      n_cw    [0:LANES-1];
    reg [LANES-1:0] rxdet_d = 0;
    reg [LANES-1:0] good_p  = 0;
    reg [LANES-1:0] cw_p    = 0;

    initial begin
        for ( int n = 0; n < LANES; n++ ) begin
            c_cnt[n] = 0; e_cnt[n] = 0; max_c[n] = 0; min_e[n] = 8'hff;
            n_good[n] = 0; n_rxdet[n] = 0; n_cw[n] = 0;
        end
    end

    always @ ( posedge clk_pcie ) begin
        win     <= win + 1;
        rxdet_d <= l_rxdet;
        good_p  <= 0;
        cw_p    <= 0;
        for ( int n = 0; n < LANES; n++ ) begin
            if ( clr ) begin
                c_cnt[n] <= 0; e_cnt[n] <= 0; max_c[n] <= 0; min_e[n] <= 8'hff;
                n_good[n] <= 0; n_rxdet[n] <= 0; n_cw[n] <= 0;
            end
            else begin
                if ( l_rxdet[n] && !rxdet_d[n] )
                    n_rxdet[n] <= sat16(n_rxdet[n]);
                if ( win_end ) begin
                    if ( c_cnt[n][9:2] > max_c[n] )
                        max_c[n] <= c_cnt[n][9:2];
                    if ( c_cnt[n] >= 10'd64 ) begin
                        n_cw[n] <= sat16(n_cw[n]);
                        cw_p[n] <= 1'b1;
                        if ( ((e_cnt[n] > 10'd255) ? 8'hff : e_cnt[n][7:0]) < min_e[n] )
                            min_e[n] <= (e_cnt[n] > 10'd255) ? 8'hff : e_cnt[n][7:0];
                        if ( e_cnt[n] <= 10'd4 ) begin
                            n_good[n] <= sat16(n_good[n]);
                            good_p[n] <= 1'b1;
                        end
                    end
                    c_cnt[n] <= 0;
                    e_cnt[n] <= 0;
                end
                else begin
                    if ( l_comma[n] && (c_cnt[n] != 10'h3ff) ) c_cnt[n] <= c_cnt[n] + 1;
                    if ( l_err[n]   && (e_cnt[n] != 10'h3ff) ) e_cnt[n] <= e_cnt[n] + 1;
                end
            end
        end
    end

    // ---- live outputs (registered)
    reg [31:0] lf;
    always_comb begin
        lf = 32'h0;
        for ( int n = 0; n < LANES; n++ )
            lf[8*n +: 8] = { q_pmard[n], l_ebuf[n], l_disperr[n], l_decerr[n], l_skp[n], l_comma[n], good_p[n], l_rxdet[n] };
    end

    always @ ( posedge clk_pcie ) begin
        lane_flags_live <= lf;
        first_evt_live  <= { |cw_p, |good_p, |l_rxdet };
        phy_extra_live  <= { 10'h0, q_rate_fsm0, q_qpll, q_cpll, q_pmard, q_rate_idle, q_qrst_idle, q_rst_idle, q_rst_fsm };
    end

    assign lane_stats = {
        n_cw[3],    n_cw[2],    n_cw[1],    n_cw[0],        // 0x138
        n_rxdet[3], n_rxdet[2], n_rxdet[1], n_rxdet[0],     // 0x130
        n_good[3],  n_good[2],  n_good[1],  n_good[0],      // 0x128
        min_e[3],   min_e[2],   min_e[1],   min_e[0],       // 0x124
        max_c[3],   max_c[2],   max_c[1],   max_c[0]        // 0x120
    };
endmodule



// ----------------------------------------------------------------------------
// Clock activity monitor: counts edges of an asynchronous slow toggle signal.
// ----------------------------------------------------------------------------
module pcileech_pcie_diag_clkmon (
    input               clk_sys,
    input               clr,
    input       [31:0]  t10,
    input               win_end,
    input               mon_tgl,
    output reg  [31:0]  first_t     = 0,
    output reg  [31:0]  last_t      = 0,
    output reg  [15:0]  win_edges   = 0,
    output reg  [15:0]  lost_cnt    = 0,
    output reg          alive       = 1'b0,
    output reg          seen        = 1'b0
);
    (* ASYNC_REG = "TRUE" *) reg [2:0] s = 3'b000;
    reg     [15:0]  cnt = 0;
    wire            edge_det = s[2] ^ s[1];

    always @ ( posedge clk_sys ) begin
        s <= {s[1:0], mon_tgl};
        if ( clr ) begin
            first_t     <= 0;
            last_t      <= 0;
            win_edges   <= 0;
            lost_cnt    <= 0;
            alive       <= 1'b0;
            seen        <= 1'b0;
            cnt         <= 0;
        end
        else begin
            if ( edge_det ) begin
                if ( !seen ) first_t <= t10;
                seen    <= 1'b1;
                last_t  <= t10;
            end
            if ( win_end ) begin
                win_edges   <= cnt + edge_det;
                cnt         <= 0;
                alive       <= ((cnt + edge_det) != 0);
                if ( alive && ((cnt + edge_det) == 0) && (lost_cnt != 16'hffff) )
                    lost_cnt <= lost_cnt + 1;
            end
            else if ( edge_det && (cnt != 16'hffff) )
                cnt <= cnt + 1;
        end
    end
endmodule
