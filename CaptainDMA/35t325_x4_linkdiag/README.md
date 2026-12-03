# CaptainDMA M2 35T x4: PCIe link-training diagnostics

A diagnostic build of the [`CaptainDMA/35t325_x4`](../35t325_x4) firmware (v4.15) for boards that never bring up a PCIe link. In that state PCILeech only reports

```
DEVICE: FPGA: ERROR: Unable to retrieve required Device PCIe ID [4,v4.15,0000]
```

and the stock firmware cannot say why: its PCIe register banks only answer after the link is up.

This build records what the PCIe side of the FPGA sees from the moment the bitstream loads: PERST#, REFCLK, the LTSSM history and per-lane receiver statistics of the GTP transceivers. It exposes the record in the CORE read-only register bank, which is read over USB (FT601) and does not need a PCIe link. `pcileech -vv` prints that bank even when it then fails with PCIe ID `0000`.

The PCIe link parameters are the same as in the stock build, so the card still works as a normal PCILeech device if the link comes up. The x4 core is used so that all four lanes are recorded.

## What it records

Times are counted from FPGA configuration, in steps of 10.24 µs (1024 cycles of the 100 MHz system clock).

| Area | Recorded |
|---|---|
| PERST# | number of deasserts and asserts; first and last deassert; last assert |
| Clocks | first and last time REFCLK and the PCIe user clock were seen; activity in the last 655 µs window; how often each stopped |
| LTSSM | current and highest state; bitmap of visited states; number of transitions; entries into Polling, Polling.Compliance, Configuration, L0, Recovery, Detect.ActiveSecond and hot reset; time of the first Polling, Configuration and link-up; the first 24 and the last 8 transitions with timestamps |
| Transceivers | GTP reset FSM state, shared PLL lock, RXPMARESETDONE per lane |
| Per lane | receiver-detect results (our TX saw the host's RX termination); 8b/10b statistics per 32.8 µs window: highest comma count, lowest error count, number of GOOD windows (≥64 commas and ≤4 error cycles, i.e. a real TS1/TS2 stream from the host); time of the first such event on any lane |

Register layout (CORE-RO, little endian). The custom value at `0x24` is `0xD1A90001` in this build. Details are in the comments of [`src/pcileech_pcie_diag.sv`](src/pcileech_pcie_diag.sv).

```
0x28 u16 magic 0xD1A9               0x2A u16 flags now               0x2C u32 time now
0x30 u16 PERST# deasserts           0x32 u16 PERST# asserts
0x34 u32 first deassert             0x38 u32 last deassert           0x3C u32 last assert
0x40 u32 REFCLK first seen          0x44 u32 REFCLK last seen        0x48 u16 REFCLK activity  0x4A u16 REFCLK lost
0x4C u32 user_clk first seen        0x50 u32 user_clk last seen      0x54 u16 user_clk activity 0x56 u16 user_clk lost
0x58 u32 time of the last snapshot from the PCIe clock domain
--- snapshot from the PCIe clock domain ---
0x5C u8  LTSSM now   0x5D u8 LTSSM max   0x5E u16 link info at first link-up   0x60 u64 visited-states bitmap
0x68 u16 transitions; entries: 0x6A Polling.Active  0x6C Polling.Compliance  0x6E Configuration
0x70 L0  0x72 Recovery  0x74 Detect.ActiveSecond  0x76 hot reset
0x78 u32 first Polling.Active       0x7C u32 first Configuration     0x80 u32 first PHY link-up
0x84 u32 user_clk cycle counter     0x88 u32 per-lane sticky flags   0x8C u32 PHY/GTP status
0x90 u8  entries in first trace     0x91 u8 last-trace write index   0x92 u16 sticky link flags
0x94 u32 first receiver detect      0x98 u32 first GOOD window       0x9C u32 first window with >=64 commas
0xA0  24 x u32 first LTSSM transitions ([31:26] state, [25:0] time)
0x100  8 x u32 last LTSSM transitions (ring)
0x120 u8[4] max commas per window / 4      0x124 u8[4] min errors in a window with >=64 commas
0x128 u16[4] GOOD windows                  0x130 u16[4] receiver-detect events   0x138 u16[4] windows with >=64 commas
```

Writing 1 to CORE-RW bit 233 clears the record.

## Build

Tested with Vivado 2026.2. The free Basic tier license covers Artix-7.

```
vivado -mode batch -notrace -source build_diag.tcl
```

The script produces `pcileech_35t325_x4_diag.bin` (SPI flash image), `pcileech_35t325_x4_diag.bit`, `timing_summary.txt` and `utilization.txt`. It creates the project with the stock project script, which upgrades the 2023.2 IP, and then makes two changes:

- It enables the transceiver control/status ports of `pcie_7x_0`. The PRBS and loopback inputs are tied to normal operation.
- It shrinks the USB TX FIFO `fifo_32_32_clk1_comtx` from 8192 to 2048 entries. The stock design already uses about 91% of the LUTs, and this FIFO is distributed RAM. The change frees about 5.7k LUTs. The result is 74% LUT with timing met.

Four critical warnings `[Vivado 12-2285]` about GT locations are expected: the board pins in the XDC override the IP's default transceiver placement.

## Flash and read

1. Flash `pcileech_35t325_x4_diag.bin` like any CaptainDMA M2 firmware, for example with the CH347 FPGA Tool (see [CaptainDMA](../readme.md)).
2. Put the card in the slot and power the host on from fully off: shut it down, don't restart it. The FPGA then loads the new bitstream when slot power comes up and records the whole boot.
3. Once the host is up, connect the card's DATA USB port to any computer with PCILeech and run:

   ```
   pcileech none -device fpga -vv > read.txt
   ```

   Use `none`: `info` does not open the device. PCILeech exits with the PCIe ID error when there is no link, but it prints the register dump first.
4. Decode the dump:

   ```
   python tools/decode_diag.py read.txt
   ```

## Reading the result

The decoder prints a timeline and automatic hints. Lane n in its output is PCIe core lane n, GTP channel n, and `pcie_rx/tx[n]` in the XDC.

| Observation | Meaning |
|---|---|
| REFCLK never seen | no reference clock reaches the transceivers |
| PERST# never deasserted | the host keeps the card in reset |
| GTP reset FSM not idle, or PLL not locked | transceiver clock or power problem on the card |
| LTSSM only cycles Detect.Quiet ↔ Detect.Active, no receiver detect on any lane | neither side sees the other's receiver termination. This is an electrical problem: open lanes, missing AC-coupling capacitors or no transceiver termination supply on one side, or the host's PHY is off |
| Receiver detect on some lanes only | those lanes are connected and the others are not |
| Polling reached but no GOOD window | the host's TX to our RX path is broken, or the host sends nothing |
| Polling.Compliance entries | a lane never saw the host leave electrical idle |
| Configuration without L0 | link width or lane number negotiation fails |

Receiver detection is a DC test of the far-end termination. It does not depend on lane order, polarity, speed, equalization or firmware.

[`examples/`](examples) has a real readout from a card that never trains in a Lenovo Legion Pro 5 16ARX8 after a cold boot:

- REFCLK runs from 1.52 s to 6.14 s, then the host turns it off.
- PERST# is released at 1.58 s and stays released.
- The GTP PLL locks and the reset sequence finishes on all four lanes.
- The LTSSM loops Detect.Quiet ↔ Detect.Active about 360 times, every 12.6 ms, without detecting a receiver on any lane.
- No lane ever receives a TS stream.

## Simulation

An xsim testbench checks the recorder and the decoder against a known scenario:

```
mkdir sim/work
cd sim/work
xvlog -sv ../../src/pcileech_pcie_diag.sv ../tb_diag.sv
xelab tb_diag -s tb_sim -timescale 1ns/1ps
xsim tb_sim -R
python ../../tools/decode_diag.py diag_dump.txt
```

## Changes against 35t325_x4

The first commit of this directory is an unmodified copy of `35t325_x4`, so the next commit's diff shows only the diagnostic changes.

- `src/pcileech_pcie_diag.sv` (new): the recorder, the REFCLK and user clock monitors, and the per-lane statistics.
- `src/pcileech_pcie_a7x4.sv`: connects the core's LTSSM state, link status and transceiver status ports to the recorder.
- `src/pcileech_header.svh`, `src/pcileech_fifo.sv`: extend the CORE-RO bank from 0x28 to 0x140 bytes. The read mux addresses 16-bit words, since LeechCore always reads aligned words. CORE-RW bit 233 clears the record.
- `src/pcileech_35t325_x4_top.sv`: custom value `0xD1A90001` marks the diagnostic build.
- `src/pcileech_35t325_x4_captaindma_m2.xdc`: false paths for the recorder's clock-domain crossings.
- `vivado_generate_project_captaindma_m2x4.tcl`: adds the new source and uses the installed Vivado version for the runs. Settings that newer Vivado versions reject are wrapped in `catch`.
- `build_diag.tcl` (new): replaces `vivado_build.tcl`.
- `sim/`, `tools/`, `examples/` (new).

Based on [pcileech-fpga](https://github.com/ufrisk/pcileech-fpga) by Ulf Frisk. The upstream files keep their original headers.
