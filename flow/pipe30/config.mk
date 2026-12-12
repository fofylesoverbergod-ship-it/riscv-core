# 5-стадийный конвейер RV32IM -> SkyWater 130 нм (sky130hd)
export PLATFORM        = sky130hd
export DESIGN_NAME     = core_pipe
export DESIGN_NICKNAME = core_pipe
export VERILOG_FILES   = $(REPO)/rtl/core_pipe.sv $(REPO)/rtl/div_iter.sv
export SDC_FILE        = $(REPO)/flow/pipe/constraint.sdc
export CORE_UTILIZATION = 30
export PLACE_DENSITY    = 0.50
# ускорение: без долгой подгонки тайминга и проверки эквивалентности — частоту считаем по итоговому отчёту
export GPL_TIMING_DRIVEN       = 0
export SKIP_INCREMENTAL_REPAIR = 1
export SKIP_CTS_REPAIR_TIMING  = 1
export SKIP_LAST_GASP          = 1
export LEC_CHECK               = 0
export DETAILED_ROUTE_END_ITERATION = 20
