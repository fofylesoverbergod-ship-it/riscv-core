# Координаты всех ячеек (имя, тип, x, y в микронах) для своей раскраски по блокам ядра
read_db $::env(ODB)
set dbu [[ord::get_db_tech] getDbUnitsPerMicron]
set f [open $::env(OUT)/cells.tsv w]
set b [[ord::get_db_block] getDieArea]
puts $f "DIE\t-\t[expr [$b xMax]/double($dbu)]\t[expr [$b yMax]/double($dbu)]"
foreach i [[ord::get_db_block] getInsts] {
  set l [$i getLocation]
  puts $f "[$i getName]\t[[$i getMaster] getName]\t[expr [lindex $l 0]/double($dbu)]\t[expr [lindex $l 1]/double($dbu)]"
}
close $f
