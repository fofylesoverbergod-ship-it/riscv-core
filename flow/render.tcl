# Картинки готового кристалла: весь кристалл и крупный план центра
read_db $::env(ODB)
set out $::env(OUT)
gui::save_image -width 2400 $out/layout.png
set b [[ord::get_db_block] getDieArea]
set x0 [$b xMin]; set y0 [$b yMin]; set x1 [$b xMax]; set y1 [$b yMax]
set dbu [[ord::get_db_tech] getDbUnitsPerMicron]
set cx [expr ($x0+$x1)/2.0/$dbu]; set cy [expr ($y0+$y1)/2.0/$dbu]
set w [expr ($x1-$x0)/$dbu/8.0]
gui::save_image -area [list [expr $cx-$w] [expr $cy-$w] [expr $cx+$w] [expr $cy+$w]] -width 2000 $out/layout_zoom.png
