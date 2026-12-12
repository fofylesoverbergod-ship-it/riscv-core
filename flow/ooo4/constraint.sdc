current_design core_ooo4
set clk_period 40.0
set clk_port [get_ports clk]
create_clock -name core_clock -period $clk_period $clk_port
set non_clk_inputs [lsearch -inline -all -not -exact [all_inputs] $clk_port]
set_input_delay  [expr $clk_period * 0.2] -clock core_clock $non_clk_inputs
set_output_delay [expr $clk_period * 0.2] -clock core_clock [all_outputs]
