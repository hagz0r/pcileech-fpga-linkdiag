#
# Build the CaptainDMA 35T x4 bitstream with PCIe link-training diagnostics.
# Run from a shell:  vivado -mode batch -notrace -source build_diag.tcl
# Output: pcileech_35t325_x4_diag.bin (SPI flash image) and .bit (JTAG/SRAM)
#
set here [file dirname [file normalize [info script]]]
cd $here
puts "DIAG: Vivado [version -short], working in $here"
if {[file exists ./pcileech_35t325_x4]} { file delete -force ./pcileech_35t325_x4 }

source vivado_generate_project_captaindma_m2x4.tcl -notrace

# per-lane transceiver status ports are required by pcileech_pcie_a7x4.sv (DIAG build)
puts "DIAG: enabling transceiver control/status ports on pcie_7x_0"
set_property CONFIG.en_transceiver_status_ports true [get_ips pcie_7x_0]
if {[get_property CONFIG.en_transceiver_status_ports [get_ips pcie_7x_0]] ne "true"} { error "DIAG: could not enable transceiver status ports" }
# the stock USB TX FIFO (32 x 8192, distributed RAM) uses ~6900 LUTs; the device is full
# (stock ~91% LUT, 97% BRAM). 2048 entries is plenty for diagnostics and frees ~5000 LUTs.
set_property CONFIG.Input_Depth 2048 [get_ips fifo_32_32_clk1_comtx]
puts "DIAG: fifo_32_32_clk1_comtx depth = [get_property CONFIG.Input_Depth [get_ips fifo_32_32_clk1_comtx]]"
report_ip_status

launch_runs -jobs 4 synth_1
wait_on_run synth_1
if {[get_property PROGRESS [get_runs synth_1]] ne "100%"} { error "DIAG: synthesis failed" }
launch_runs -jobs 4 impl_1 -to_step write_bitstream
wait_on_run impl_1
if {[get_property PROGRESS [get_runs impl_1]] ne "100%"} { error "DIAG: implementation failed" }

set rd ./pcileech_35t325_x4/pcileech_35t325_x4.runs/impl_1
file copy -force $rd/pcileech_35t325_x4_top.bin pcileech_35t325_x4_diag.bin
file copy -force $rd/pcileech_35t325_x4_top.bit pcileech_35t325_x4_diag.bit
open_run impl_1
report_timing_summary -file timing_summary.txt
report_utilization -file utilization.txt
puts "DIAG: BUILD DONE"
