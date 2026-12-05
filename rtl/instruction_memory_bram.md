# Instruction memory: block RAM IP (`blk_mem_gen_3`)

The instruction memory in `host_interface.sv` is a Xilinx Block Memory Generator IP named `blk_mem_gen_3`, not a register array. The IP is not stored as a source file in `rtl/`: create it in the Vivado project with the Tcl below before synthesis or simulation.

## What the IP is

| Setting | Value |
|---|---|
| Component name | `blk_mem_gen_3` (the instance in `host_interface.sv` is `u_instr_mem`) |
| Memory type | Simple Dual Port RAM |
| Width / depth | 32 bits x 512 words (2 KB, the whole instruction window at `0x800`) |
| Port A | write only: `ena`, `wea`, `addra[8:0]`, `dina[31:0]` (AXI-Lite writes) |
| Port B | read only: `enb`, `addrb[8:0]`, `doutb[31:0]` (decoder fetch, AXI-Lite read-back) |
| Read latency | 1 cycle (no output register on port B) |
| Operating mode | port A `NO_CHANGE`, port B `WRITE_FIRST` |
| Reset pin, byte write enable, init file | none |

`INSTRUCTION_COUNT` must be **512** (`host_interface.sv` raises an `$error` at elaboration otherwise). `SIMD_top.v` and `SIMD_wrapper.sv` default to 512.

## Create the IP (Vivado Tcl console)

Run this in the project, then add `blk_mem_gen_3` to the design if it is not already listed. If the IP already exists in the project, run only the last three lines.

```tcl
# Instruction memory: simple dual port, 512 x 32, 1-cycle read, no output register
create_ip -name blk_mem_gen -vendor xilinx.com -library ip -version 8.4 -module_name blk_mem_gen_3

set_property -dict [list \
  CONFIG.Memory_Type                                  {Simple_Dual_Port_RAM} \
  CONFIG.Write_Width_A                                {32} \
  CONFIG.Write_Depth_A                                {512} \
  CONFIG.Read_Width_A                                 {32} \
  CONFIG.Write_Width_B                                {32} \
  CONFIG.Read_Width_B                                 {32} \
  CONFIG.Enable_A                                     {Use_ENA_Pin} \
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
] [get_ips blk_mem_gen_3]

# generate the output products (this creates the behavioral simulation wrapper), then synthesise out of context
generate_target all [get_ips blk_mem_gen_3]
create_ip_run [get_ips blk_mem_gen_3]
launch_runs blk_mem_gen_3_synth_1 -jobs 16
wait_on_run blk_mem_gen_3_synth_1
```

Check the result:

```tcl
get_property CONFIG.READ_LATENCY_B [get_ips blk_mem_gen_3]    ;# must be 1
get_property CONFIG.Write_Depth_A  [get_ips blk_mem_gen_3]    ;# must be 512
```

## Simulation

Add the generated wrapper `blk_mem_gen_3/sim/blk_mem_gen_3.v` (under `<project>.gen/sources_1/ip/blk_mem_gen_3/`) to the simulation sources, as for the other `blk_mem_gen_*` IPs, and compile with the `blk_mem_gen_v8_4_9` library (`-L blk_mem_gen_v8_4_9`). The testbenches `sim/simd_program_tb.sv` and `sim/simd_jump_tb.sv` instantiate the wrapper with `.INSTRUCTION_COUNT(512)`.

## Behaviour to know

- **Fetch takes 3 cycles per instruction.** `decoder.sv` has a wait state `S_FETCHW`: `pc` is presented in `S_FETCH`, and the instruction is captured in `S_FETCHW` because the BRAM data arrives one cycle after the address. If you ever enable the port B output register (latency 2), a second wait state is needed.
- **Port B is shared.** While a program runs (`proc_busy`) the decoder owns it. When idle, the AXI-Lite read-back of the instruction window uses it and `rvalid` comes one cycle later than for CSR reads.
- **Read-back during a run returns 0.** Writes to the window are already ignored while the processor is busy.
- **Firmware limits.** The limit is now 512 instructions: raise `SIMD_MAX_INSTR` (`sw_app/accel.h`, `sw_lib/simd.h`), `INSTR_SLOTS` and the `prog[]` / `gprog[]` arrays (`sw/bench.c`, `sw/test.c`) to match.
- **Address range.** The AXI-Lite segment of `SIMD_top_0` in the block design must cover at least `0x1000` bytes (the window ends at `0xFFF`).
- **`sim/decoder_jump_tb.sv`** models the instruction memory as a combinational ROM and checks the old 2-cycle fetch, so it must be updated for `S_FETCHW` before it is used again.
