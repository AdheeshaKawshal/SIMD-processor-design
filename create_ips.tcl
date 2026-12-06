# create_ips.tcl: creates the four Block Memory Generator IPs used by the RTL in this folder.
#
# Run it in the Vivado Tcl console of an open project (Vivado 2024.2), before adding the block design:
#     source <path>/rtl/create_ips.tcl
# The IP names must stay exactly as they are: memory_design.sv and host_interface.sv instantiate them by name.
#
#   blk_mem_gen_0  input buffer A    1024 x 256, simple dual port, port A always enabled
#   blk_mem_gen_1  output buffer     1024 x 256, simple dual port, port A always enabled
#   blk_mem_gen_2  input buffer B    1024 x 256, simple dual port, port A with an ena pin
#   blk_mem_gen_3  instruction mem    512 x  32, simple dual port, port A with an ena pin
# All four: read latency 1 (no output registers), port A NO_CHANGE, port B WRITE_FIRST, no reset pins,
# no byte write enable, no init file, Minimum_Area.

proc make_bram {name width depth ena_a} {
    if {[llength [get_ips -quiet $name]] > 0} {
        puts "create_ips: $name already exists, skipped"
        return
    }
    create_ip -name blk_mem_gen -vendor xilinx.com -library ip -version 8.4 -module_name $name
    set_property -dict [list \
        CONFIG.Memory_Type                                  {Simple_Dual_Port_RAM} \
        CONFIG.Write_Width_A                                $width \
        CONFIG.Write_Depth_A                                $depth \
        CONFIG.Read_Width_A                                 $width \
        CONFIG.Write_Width_B                                $width \
        CONFIG.Read_Width_B                                 $width \
        CONFIG.Enable_A                                     $ena_a \
        CONFIG.Enable_B                                     {Use_ENB_Pin} \
        CONFIG.Operating_Mode_A                             {NO_CHANGE} \
        CONFIG.Operating_Mode_B                             {WRITE_FIRST} \
        CONFIG.Register_PortB_Output_of_Memory_Primitives   {false} \
        CONFIG.Register_PortB_Output_of_Memory_Core         {false} \
        CONFIG.Use_Byte_Write_Enable                        {false} \
        CONFIG.Use_RSTB_Pin                                 {false} \
        CONFIG.Algorithm                                    {Minimum_Area} \
        CONFIG.Primitive                                    {8kx2} \
        CONFIG.Load_Init_File                               {false} \
    ] [get_ips $name]
    generate_target all [get_ips $name]
    create_ip_run [get_ips $name]
}

make_bram blk_mem_gen_0 256 1024 {Always_Enabled}
make_bram blk_mem_gen_1 256 1024 {Always_Enabled}
make_bram blk_mem_gen_2 256 1024 {Use_ENA_Pin}
make_bram blk_mem_gen_3  32  512 {Use_ENA_Pin}

# the instruction memory must have a read latency of 1 and 512 words (the decoder has one wait state for it)
foreach {n lat depth} {blk_mem_gen_0 1 1024 blk_mem_gen_1 1 1024 blk_mem_gen_2 1 1024 blk_mem_gen_3 1 512} {
    set got_l [get_property CONFIG.READ_LATENCY_B [get_ips $n]]
    set got_d [get_property CONFIG.Write_Depth_A  [get_ips $n]]
    puts "create_ips: $n  read latency B = $got_l (expected $lat), depth = $got_d (expected $depth)"
}
puts "create_ips: done. Launch the IP synthesis runs with: launch_runs \[get_runs blk_mem_gen_*_synth_1\] -jobs 4"
