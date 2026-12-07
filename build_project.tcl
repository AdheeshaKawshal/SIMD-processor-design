# build_project.tcl: creates the whole Vivado project from this repository, nothing else is needed.
#
#   needs   rtl/*.sv, rtl/*.v          the design
#           rtl/create_ips.tcl         the four block RAM IPs
#           simd_projectv2.tcl         the block design (its cr_bd_SIMD_system procedure is used; the rest of that
#                                      file, which recreates a project from paths of another PC, is ignored)
#           sim/*.sv                   testbenches (optional)
#   makes   project  SIMD_processor      part xc7z010clg400-1 (Zybo Z7-10), Vivado 2024.2
#           4 block RAM IPs              blk_mem_gen_0 .. 3, made by rtl/create_ips.tcl (no .xci files needed)
#           block design SIMD_system     + HDL wrapper, set as the top module
#
# Run (from any folder):
#     vivado -mode batch -source <repo>/build_project.tcl                         project goes to <repo>/vivado_proj
#     vivado -mode batch -source <repo>/build_project.tcl -tclargs C:/some/folder   project goes to that folder
# or in the Vivado Tcl console:   source <repo>/build_project.tcl
#
# Then, in the project:  Generate Bitstream,  File > Export > Export Hardware (include bitstream).

set repo [file dirname [file normalize [info script]]]
set proj_name SIMD_processor
set part      xc7z010clg400-1

if {[info exists ::argv] && [llength $::argv] > 0 && [lindex $::argv 0] ne "" && ![string match "-*" [lindex $::argv 0]]} {
    set proj_dir [file normalize [lindex $::argv 0]]
} else {
    set proj_dir "$repo/vivado_proj"
}

if {![string match "2024.2*" [version -short]]} {
    puts "WARNING: this project is made and tested with Vivado 2024.2, this is [version -short]: the IP versions used (processing_system7 5.5, axi_dma 7.1, smartconnect 1.0, blk_mem_gen 8.4) may not exist or may be upgraded; use 2024.2"
}
foreach f {simd_projectv2.tcl rtl/create_ips.tcl rtl/SIMD_top.v rtl/SIMD_wrapper.sv} {
    if {![file exists "$repo/$f"]} { error "build_project: $repo/$f not found" }
}

# ------------------------------------------------------------------ 1. project
create_project $proj_name $proj_dir -part $part -force
if {[catch {set_property board_part digilentinc.com:zybo:part0:2.0 [current_project]} msg]} {
    puts "NOTE: Zybo board files not installed, continuing with the part only"
}
set_property default_lib xil_defaultlib [current_project]
set_property target_language Verilog   [current_project]

# ------------------------------------------------------------------ 2. RTL
set rtl_files [concat [lsort [glob "$repo/rtl/*.sv"]] [lsort [glob "$repo/rtl/*.v"]]]
add_files -norecurse -fileset sources_1 $rtl_files

# ------------------------------------------------------------------ 3. block RAM IPs
# rtl/create_ips.tcl creates blk_mem_gen_0 .. 3 (names and ports are fixed by memory_design.sv / host_interface.sv)
source "$repo/rtl/create_ips.tcl"
update_compile_order -fileset sources_1

# ------------------------------------------------------------------ 4. block design
# Take only the cr_bd_SIMD_system procedure out of simd_projectv2.tcl and run it. SIMD_top (module reference)
# is found because its RTL is already in the project.
set fh [open "$repo/simd_projectv2.tcl" r]
set text [read $fh]
close $fh
set first [string first "proc cr_bd_SIMD_system" $text]
set last  [string first "# End of cr_bd_SIMD_system()" $text]
if {$first < 0 || $last < 0} { error "build_project: block design procedure not found in simd_projectv2.tcl" }
eval [string range $text $first [expr {$last - 1}]]
cr_bd_SIMD_system ""
if {[llength [get_files -quiet SIMD_system.bd]] == 0} { error "build_project: the block design was not created, see the messages above" }

# ------------------------------------------------------------------ 5. wrapper and top
generate_target all [get_files SIMD_system.bd]
set wrapper [make_wrapper -files [get_files SIMD_system.bd] -top]
add_files -norecurse -fileset sources_1 $wrapper
set_property top SIMD_system_wrapper [get_filesets sources_1]
update_compile_order -fileset sources_1

# ------------------------------------------------------------------ 6. simulation sources
if {[llength [glob -nocomplain "$repo/sim/*.sv"]] > 0} {
    add_files -norecurse -fileset sim_1 [lsort [glob "$repo/sim/*.sv"]]
    if {[file exists "$repo/sim/simd_program_tb.sv"]} {
        set_property top simd_program_tb [get_filesets sim_1]
    }
    update_compile_order -fileset sim_1
}

puts "\nbuild_project: done, project in $proj_dir"
puts "Next: launch_runs impl_1 -to_step write_bitstream -jobs 8   (or Generate Bitstream in the GUI)"
