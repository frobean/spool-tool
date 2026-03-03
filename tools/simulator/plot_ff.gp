set datafile separator ","
set terminal pngcairo size 1200,900 enhanced font "Verdana,10"
set output "out/sim_ff_targetrpm.png"

set multiplot layout 2,1 title "Feedforward Target-RPM (Boost Detail)"

# Top panel: boost detail
set xlabel "Time (s)"
set ylabel "Boost (PSI)"
set grid
set yrange [0:12]
set key top right
plot \
    "out/sim_ff_targetrpm.csv" using 1:7 with lines lw 2 lc rgb "#1f77b4" title "Boost Target", \
    "out/sim_ff_targetrpm.csv" using 1:8 with lines lw 2 lc rgb "#d62728" title "Boost Actual", \
    7 with lines dt 2 lc rgb "#ff7f0e" title "Max Boost (7 PSI)", \
    9 with lines dt 2 lc rgb "#9467bd" title "Overboost (9 PSI)"

# Bottom panel: duty + target RPM (right axis)
set xlabel "Time (s)"
set ylabel "Duty (%)"
set y2label "Target RPM"
set yrange [0:100]
set y2range [2000:8000]
set ytics 20
set y2tics 1000
set grid
set key top right
plot \
    "out/sim_ff_targetrpm.csv" using 1:($9*100.0) with lines lw 2 lc rgb "#2ca02c" title "Duty (%)", \
    "out/sim_ff_targetrpm.csv" using 1:6 axes x1y2 with lines lw 2 dt 2 lc rgb "#000000" title "Target RPM"

unset multiplot
