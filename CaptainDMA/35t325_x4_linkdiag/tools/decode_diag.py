"""Decode the PCIe link-training diagnostics from a LeechCore "-vv" register dump.

Usage: python decode_diag.py dump.txt      (or pipe the pcileech output on stdin)

Looks for the block "FPGA DEVICE CONFIG REGISTERS: CORE-READ-ONLY" and decodes
the layout written by pcileech_pcie_diag.sv (CORE-RO bytes 0x28..0x13F).
"""
import re
import struct
import sys

LTSSM = {
    0x00: "Detect.Quiet", 0x01: "Detect.Quiet.Gen2", 0x02: "Detect.Active",
    0x03: "Detect.ActiveSecond", 0x04: "Polling.Active", 0x05: "Polling.Config",
    0x06: "Polling.Comp.Pre.Send.Eios", 0x07: "Polling.Comp.Pre.Timeout",
    0x08: "Polling.Comp.Send.Pattern", 0x09: "Polling.Comp.Post.Send.Eior",
    0x0A: "Polling.Comp.Post.Timeout", 0x0B: "Cfg.Lwidth.St0", 0x0C: "Cfg.Lwidth.St1",
    0x0D: "Cfg.Lwidth.Ac0", 0x0E: "Cfg.Lwidth.Ac1", 0x0F: "Cfg.Lnum.Wait",
    0x10: "Cfg.Lnum.Acpt", 0x11: "Cfg.Complete.1", 0x12: "Cfg.Complete.2",
    0x13: "Cfg.Complete.4", 0x14: "Cfg.Complete.8", 0x15: "Cfg.Idle", 0x16: "L0",
    0x17: "L1.Entry0", 0x18: "L1.Entry1", 0x19: "L1.Entry2/L23Rdy", 0x1A: "L1.Idle",
    0x1B: "L1.Exit", 0x1C: "Rec.RcvLock", 0x1D: "Rec.RcvCfg", 0x1E: "Rec.Speed.0",
    0x1F: "Rec.Speed.1", 0x20: "Rec.Idle", 0x21: "Hot.Rst", 0x22: "Disabled.Entry0",
    0x23: "Disabled.Entry1", 0x24: "Disabled.Entry2", 0x25: "Disabled.Idle",
    0x2D: "To.Disabled", 0x2E: "To.Loopback.Entry0", 0x2F: "To.Loopback.Entry1",
    0x30: "To.Loopback.Entry2", 0x31: "Lpbk.Entry0", 0x32: "Lpbk.Entry1",
    0x33: "Lpbk.Active0", 0x34: "Lpbk.Exit0", 0x35: "Lpbk.Exit1",
}
T10_US = 10.24

GTP_RST_FSM = {
    0x0: "IDLE (reset done)", 0x1: "CFG_WAIT", 0x2: "PLLRESET", 0x3: "DRP_X16_START", 0x4: "DRP_X16_DONE",
    0x5: "PLLLOCK (waiting for GT PLL lock)", 0x6: "GTRESET", 0x7: "RXPMARESETDONE_1", 0x8: "RXPMARESETDONE_2",
    0x9: "DRP_X20_START", 0xA: "DRP_X20_DONE", 0xB: "MMCM_LOCK (waiting for MMCM lock)", 0xC: "RESETDONE",
    0xD: "TXSYNC_START", 0xE: "TXSYNC_DONE",
}
LANE_BITS = ["RXDET", "GOOD", "COMMA", "SKP", "DECERR", "DISPERR", "EBUF", "PMARD"]


def st_name(s):
    return LTSSM.get(s, "state_0x%02X" % s)


def t(v, valid=None):
    """t10 timestamp -> ms; 0 means 'never' unless valid says otherwise"""
    if valid is None:
        valid = v != 0
    return "%10.3f ms" % (v * T10_US / 1000.0) if valid else "         --"


def parse_core_ro(text):
    lines = text.splitlines()
    data = {}
    active = False
    for line in lines:
        if "CORE-READ-ONLY" in line:
            active = True
            data = {}
            continue
        if active and line.startswith("-----"):
            break
        if not active:
            continue
        m = re.match(r"^\s*([0-9a-fA-F]{4,8})\s+((?:[0-9a-fA-F]{2}\s+){1,16})", line + " ")
        if not m:
            continue
        off = int(m.group(1), 16)
        for i, b in enumerate(m.group(2).split()):
            data[off + i] = int(b, 16)
    if not data:
        raise SystemExit("CORE-READ-ONLY block not found (run pcileech with -vv)")
    size = max(data) + 1
    return bytes(data.get(i, 0) for i in range(size))


def main():
    text = open(sys.argv[1], encoding="utf-8", errors="replace").read() if len(sys.argv) > 1 else sys.stdin.read()
    b = parse_core_ro(text)
    u8 = lambda o: b[o]
    u16 = lambda o: struct.unpack_from("<H", b, o)[0]
    u32 = lambda o: struct.unpack_from("<I", b, o)[0]
    u64 = lambda o: struct.unpack_from("<Q", b, o)[0]

    print("CORE-RO size: 0x%X bytes, version %d.%d, device id %d, custom 0x%08X" % (
        u32(0x04), u8(0x08), u8(0x09), u8(0x0A), u32(0x24)))
    print("PRSNT/PERST byte (0x22): 0x%02X" % u8(0x22))
    if len(b) < 0x140 or u16(0x28) != 0xD1A9:
        raise SystemExit("No diagnostics block (magic 0xD1A9 at 0x28 missing) - stock bitstream?")

    fl = u16(0x2A)
    names = ["PERST#_high", "REFCLK_alive", "user_clk_alive", "REFCLK_ever", "user_clk_ever",
             "snapshot_ok", "phy_lnk_up_now", "user_lnk_up_now", "user_reset_now"]
    print("\n== NOW (t = %s since FPGA start)" % t(u32(0x2C)).strip())
    print("flags:", ", ".join("%s=%d" % (n, (fl >> i) & 1) for i, n in enumerate(names)))

    print("\n== PERST#")
    print("deasserted (rise) %d times, asserted (fall) %d times" % (u16(0x30), u16(0x32)))
    print("first rise %s | last rise %s | last fall %s" % (t(u32(0x34)), t(u32(0x38)), t(u32(0x3C))))

    print("\n== CLOCKS (edges per 655 us window: REFCLK ~128, user_clk ~150..300 when running)")
    print("REFCLK  : first %s last %s window %5d lost %d" % (t(u32(0x40), (fl >> 3) & 1), t(u32(0x44), (fl >> 3) & 1), u16(0x48), u16(0x4A)))
    print("user_clk: first %s last %s window %5d lost %d" % (t(u32(0x4C), (fl >> 4) & 1), t(u32(0x50), (fl >> 4) & 1), u16(0x54), u16(0x56)))
    print("last snapshot from PCIe domain: %s" % t(u32(0x58)))

    print("\n== LTSSM (PCIe core state machine)")
    print("now: %s   numeric max: %s" % (st_name(u8(0x5C)), st_name(u8(0x5D))))
    seen = u64(0x60)
    print("visited:", ", ".join("%02X %s" % (s, st_name(s)) for s in range(64) if (seen >> s) & 1) or "(none)")
    print("transitions %d | Polling.Active entries %d | Compliance entries %d | Configuration entries %d" % (
        u16(0x68), u16(0x6A), u16(0x6C), u16(0x6E)))
    print("L0 entries %d | Recovery entries %d | Detect.ActiveSecond entries %d | Hot reset %d" % (
        u16(0x70), u16(0x72), u16(0x74), u16(0x76)))
    print("first Polling %s | first Configuration %s | first phy link up %s" % (
        t(u32(0x78)), t(u32(0x7C)), t(u32(0x80))))
    li = u16(0x5E)
    if li:
        print("link at first phy up: initial width code %d, rate %s, width code %d, reversal %d, partner gen2 %d" % (
            li & 7, "5.0" if (li >> 4) & 1 else "2.5", (li >> 5) & 3, (li >> 7) & 3, (li >> 9) & 1))
    sf = u16(0x92)
    print("sticky: phy_lnk_up_seen=%d user_lnk_up_seen=%d user_reset_released=%d hot_reset_seen=%d" % (
        sf & 1, (sf >> 1) & 1, (sf >> 2) & 1, (sf >> 3) & 1))
    print("user_clk counter 0x%08X | lane flags 0x%08X | phy extra 0x%08X" % (u32(0x84), u32(0x88), u32(0x8C)))

    pe = u32(0x8C)
    print("\n== TRANSCEIVERS (GTP, current values at last snapshot)")
    print("reset FSM: 0x%X %s | rst_idle=%d rate_idle=%d | rate FSM lane0 = %d" % (
        pe & 0x1F, GTP_RST_FSM.get(pe & 0x1F, "?"), (pe >> 5) & 1, (pe >> 7) & 1, (pe >> 17) & 0x1F))
    print("rxpmaresetdone lanes[3..0]=%s | shared PLL (GTPE2_COMMON) lock=%d" % (
        format((pe >> 8) & 0xF, "04b"), (pe >> 16) & 1))
    print("(GTP has no QPLL reset FSM and no per-channel CPLL: qrst_idle=%d and cpll_lock[3..0]=%s are normally 0)" % (
        (pe >> 6) & 1, format((pe >> 12) & 0xF, "04b")))

    lf = u32(0x88)
    print("\n== PER-LANE (sticky since FPGA start; lane n = PCIe core lane n = GTP channel n = pcie_rx/tx[n] in the XDC)")
    print("  RXDET  = our TX saw the host receiver termination (receiver detect result 011)")
    print("  GOOD   = 32.8us window with >=64 commas and <=4 8b10b errors -> real data from host")
    print("  COMMA/DECERR/DISPERR also appear on an idle or noisy input; judge by GOOD and the stats")
    print("  lane | flags                                   | max commas/win | min err/win | GOOD win | comma win | rxdet events")
    for n in range(4):
        fb = (lf >> (8 * n)) & 0xFF
        names = " ".join(LANE_BITS[i] for i in range(8) if (fb >> i) & 1) or "-"
        mc = u8(0x120 + n) * 4
        me = u8(0x124 + n)
        print("   %d   | %-39s | %14s | %11s | %8d | %9d | %d" % (
            n, names, ("~%d" % mc) if mc < 1020 else ">=1020", ("%d" % me) if me != 0xFF else "n/a/>=255",
            u16(0x128 + 2 * n), u16(0x138 + 2 * n), u16(0x130 + 2 * n)))
    print("first receiver detect %s | first GOOD window %s | first window with >=64 commas %s" % (
        t(u32(0x94)), t(u32(0x98)), t(u32(0x9C))))

    nf = u8(0x90)
    print("\n== FIRST %d TRANSITIONS" % nf)
    for i in range(min(nf, 24)):
        e = u32(0xA0 + 4 * i)
        print("  %s  %02X %s" % (t(e & 0x3FFFFFF, True), e >> 26, st_name(e >> 26)))
    idx = u8(0x91) & 7
    print("== LAST 8 TRANSITIONS (oldest first)")
    for j in range(8):
        e = u32(0x100 + 4 * ((idx + j) & 7))
        if e:
            print("  %s  %02X %s" % (t(e & 0x3FFFFFF), e >> 26, st_name(e >> 26)))

    # ---------------------------------------------------------------- hints
    print("\n== HINTS (automatic, check against the raw data above)")
    h = []
    perst_hi, refclk_ever, uclk_ever = fl & 1, (fl >> 3) & 1, (fl >> 4) & 1
    rises = u16(0x30)
    if not refclk_ever:
        h.append("REFCLK never seen: the host never drove the 100 MHz reference clock to the card "
                 "(slot clock gated, e.g. CLKREQ# pin 52 not asserted).")
    elif not uclk_ever:
        h.append("REFCLK present but the PCIe core clock never ran: PCIe MMCM never locked.")
    if not perst_hi and rises == 0:
        h.append("PERST# was never released by the host (slot kept in reset).")
    if perst_hi and rises == 0:
        h.append("PERST# was already high when the FPGA came out of configuration "
                 "(no PERST# edge recorded since FPGA start).")
    rst_state = pe & 0x1F
    if uclk_ever and rst_state != 0:
        h.append("GTP reset FSM is not idle (0x%X %s): transceivers are not out of reset." % (
            rst_state, GTP_RST_FSM.get(rst_state, "?")))
    rxdet_lanes = [n for n in range(4) if (lf >> (8 * n)) & 1]
    good_lanes = [n for n in range(4) if (lf >> (8 * n + 1)) & 1]
    maxst = u8(0x5D)
    if uclk_ever and perst_hi:
        if u16(0x68) <= 1 and maxst == 0:
            h.append("LTSSM never left Detect.Quiet.")
        if not rxdet_lanes:
            h.append("No lane ever detected the host receiver: either the host's receivers (its RX termination) "
                     "are off, or all our TX paths (FPGA TX -> on-card AC caps -> edge pins) are open.")
        else:
            h.append("Host receiver detected by our TX on lane(s) %s; NOT on %s." % (
                rxdet_lanes, [n for n in range(4) if n not in rxdet_lanes] or "none"))
        if maxst >= 0x04 and not good_lanes:
            h.append("Reached Polling but no lane ever received a clean 8b10b stream: the host is not "
                     "transmitting to us (it probably did not detect our receivers) or our RX paths are broken.")
        if good_lanes:
            h.append("Clean data from the host was received on lane(s) %s." % good_lanes)
        if u16(0x6C):
            h.append("Entered Polling.Compliance %d times: some lane that detected a receiver never saw the host "
                     "leave electrical idle." % u16(0x6C))
        if u16(0x6E) and not u16(0x70):
            h.append("Reached Configuration but never L0: lane/width negotiation failed.")
        if u16(0x70):
            h.append("Link reached L0 %d times." % u16(0x70))
    for x in h:
        print(" - " + x)


if __name__ == "__main__":
    main()
