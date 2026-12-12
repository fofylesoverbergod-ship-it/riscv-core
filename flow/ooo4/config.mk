# Внеочерёдное ядро шириной 4 (без модели кэшей, урезанный предсказатель) -> SkyWater 130 нм
export PLATFORM        = sky130hd
export DESIGN_NAME     = core_ooo4
export DESIGN_NICKNAME = core_ooo4
export VERILOG_FILES   = $(REPO)/rtl/core_ooo4.sv $(REPO)/rtl/div_iter.sv
export VERILOG_DEFINES = -DSYNTHESIS
export SYNTH_HDL_FRONTEND = slang
export SDC_FILE        = $(REPO)/flow/ooo4/constraint.sdc
export CORE_UTILIZATION = 35
export PLACE_DENSITY    = 0.55
# ускорение: без долгой подгонки тайминга и проверки эквивалентности — частоту считаем по итоговому отчёту
export GPL_TIMING_DRIVEN       = 0
export SKIP_INCREMENTAL_REPAIR = 1
export SKIP_CTS_REPAIR_TIMING  = 1
export SKIP_LAST_GASP          = 1
export LEC_CHECK               = 0
export ABC_AREA               = 1
