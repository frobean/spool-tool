set datafile separator ","
set terminal pngcairo size 1200,600 enhanced font "Verdana,10"
set output "out/sim_cascade_stab.png"

set xlabel "Time (s)"
set ylabel "Boost (PSI)"
set yrange [0:10]
set grid
set key top right

plot \
    "out/sim_stab.csv" using 1:6 with lines lw 2 lc rgb "#1f77b4" title "Boost Target", \
    "out/sim_stab.csv" using 1:7 with lines lw 2 lc rgb "#d62728" title "Boost Actual", \
    7 with lines dt 2 lc rgb "#ff7f0e" title "Max Boost (7 PSI)"
