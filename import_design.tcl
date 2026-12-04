# Run inside an OPEN Vivado 2024.2 project (part xc7z010clg400-1):
#     source "<this folder>/import_design.tcl"
#
# 1. adds the RTL files that are not in the project yet
# 2. creates / configures the three block RAMs (256 bit x 1024)
# 3. imports ONLY the block design of simd_projectv2.tcl (the rest of that file recreates a whole
#    project from paths on another PC)
# 4. creates the HDL wrapper and makes it the top module

set repo [file dirname [file normalize [info script]]]

if {[current_project -quiet] eq ""} { error "open your Vivado project first" }
if {[llength [get_files -quiet SIMD_system.bd]] != 0} {
    error "this project already has a block design called SIMD_system: remove it first"
}

# ---------------------------------------------------------------- 1. RTL
foreach f [concat [glob "$repo/rtl/*.sv"] [glob "$repo/rtl/*.v"]] {
    if {[llength [get_files -quiet [file tail $f]]] == 0} { add_files -norecurse $f }
}

# ---------------------------------------------------------------- 2. block RAMs
proc make_bram {name byte_we ena} {
    if {[llength [get_ips -quiet $name]] == 0} {
        create_ip -name blk_mem_gen -vendor xilinx.com -library ip -module_name $name
    }
    set cfg [list \
        CONFIG.Memory_Type {Simple_Dual_Port_RAM} \
        CONFIG.Use_Byte_Write_Enable $byte_we \
        CONFIG.Write_Width_A {256} \
        CONFIG.Write_Depth_A {1024} \
        CONFIG.Write_Width_B {256} \
        CONFIG.Read_Width_B {256} \
        CONFIG.Enable_A $ena \
        CONFIG.Enable_B {Use_ENB_Pin} \
        CONFIG.Register_PortB_Output_of_Memory_Primitives {false} ]
    if {$byte_we} { lappend cfg CONFIG.Byte_Size {8} }
    set_property -dict $cfg [get_ips $name]
    generate_target all [get_ips $name]
}
make_bram blk_mem_gen_0 true  Always_Enabled   ;# input buffer A
make_bram blk_mem_gen_1 false Always_Enabled   ;# output buffer
make_bram blk_mem_gen_2 true  Use_ENA_Pin      ;# input buffer B
update_compile_order -fileset sources_1

# ---------------------------------------------------------------- 3. block design
set fh [open "$repo/simd_projectv2.tcl" r]
set text [read $fh]
close $fh
set first [string first "proc cr_bd_SIMD_system" $text]
set last  [string first "# End of cr_bd_SIMD_system()" $text]
if {$first < 0 || $last < 0} { error "block design procedure not found in simd_projectv2.tcl" }
eval [string range $text $first [expr {$last - 1}]]
cr_bd_SIMD_system ""
if {[llength [get_files -quiet SIMD_system.bd]] == 0} { error "the block design was not created, see the messages above" }

# ---------------------------------------------------------------- 4. wrapper
set wrapper [make_wrapper -files [get_files SIMD_system.bd] -top]
add_files -norecurse $wrapper
set_property top SIMD_system_wrapper [current_fileset]
update_compile_order -fileset sources_1
puts "\nimport_design: done. Next: Generate Bitstream."
