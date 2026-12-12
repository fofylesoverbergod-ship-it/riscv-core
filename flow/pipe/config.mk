# 5-стадийный конвейер RV32IM -> SkyWater 130 нм (sky130hd)
export PLATFORM        = sky130hd
export DESIGN_NAME     = core_pipe
export DESIGN_NICKNAME = core_pipe
export VERILOG_FILES   = $(REPO)/rtl/core_pipe.sv
export SDC_FILE        = $(REPO)/flow/pipe/constraint.sdc
export CORE_UTILIZATION = 40
export PLACE_DENSITY    = 0.60
