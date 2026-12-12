# Внеочерёдное ядро шириной 4 (без модели кэшей, урезанный предсказатель) -> SkyWater 130 нм
export PLATFORM        = sky130hd
export DESIGN_NAME     = core_ooo4
export DESIGN_NICKNAME = core_ooo4
export VERILOG_FILES   = $(REPO)/rtl/core_ooo4.sv
export VERILOG_DEFINES = -DSYNTHESIS
export SYNTH_HDL_FRONTEND = slang
export SDC_FILE        = $(REPO)/flow/ooo4/constraint.sdc
export CORE_UTILIZATION = 35
export PLACE_DENSITY    = 0.55
# ускорение: без итеративной оптимизации тайминга при размещении
export GPL_TIMING_DRIVEN      = 0
export GPL_ROUTABILITY_DRIVEN = 0
export SKIP_INCREMENTAL_REPAIR = 1
