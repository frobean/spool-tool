set terminal png size 1400,900
set datafile separator ','
set datafile commentschars '#'

set xlabel 'Time (s)'

# ============================================================================
# Plot 1: Feedforward Learning - Boost Tracking
# ============================================================================
set output 'out/layered_ff_learning.png'
set title 'Feedforward with Slow Learning: Boost Tracking'
set ylabel 'Boost (PSI)'
set y2label 'Duty Scale / Throttle'
set yrange [0:9]
set y2range [0:1.2]
set ytics nomirror
set y2tics

plot 'out/layered_ff_learning.csv' every ::1 using 1:7 with lines lw 2 lc rgb 'red' title 'Boost Actual', \
     '' every ::1 using 1:6 with lines lw 1.5 lc rgb 'blue' dt 2 title 'Boost Target', \
     '' every ::1 using 1:9 axes x1y2 with lines lw 2 lc rgb 'green' title 'Duty Scale', \
     '' every ::1 using 1:2 axes x1y2 with lines lw 1 lc rgb 'gray' title 'Throttle'

# ============================================================================
# Plot 2: Hard Limits Protection
# ============================================================================
set output 'out/layered_hard_limits.png'
set title 'Hard Limits Protection (Controller Requests 90% Duty)'
set ylabel 'Boost (PSI) / Duty×10'
set yrange [0:12]
unset y2label
unset y2tics
unset y2range

# Add reference lines
set arrow 1 from 0,9 to 8,9 nohead lc rgb 'red' dt 2 lw 2
set arrow 2 from 0,7 to 8,7 nohead lc rgb 'orange' dt 3 lw 1
set arrow 3 from 0,6 to 8,6 nohead lc rgb 'gray' dt 4 lw 1
set label 1 "Overboost Threshold (9 PSI)" at 4,9.3 center tc rgb 'red'
set label 2 "60% Duty Limit" at 4,6.3 center tc rgb 'gray'

plot 'out/layered_hard_limits.csv' every ::1 using 1:3 with lines lw 2 lc rgb 'red' title 'Boost Actual', \
     '' every ::1 using 1:($4*10) with lines lw 1 lc rgb 'blue' dt 2 title 'Duty Requested ×10', \
     '' every ::1 using 1:($5*10) with lines lw 2 lc rgb 'green' title 'Duty Final ×10', \
     '' every ::1 using 1:($6*3) with filledcurves y1=0 lc rgb 'red' fs transparent solid 0.2 title 'In Overboost'

unset arrow 1
unset arrow 2
unset arrow 3
unset label 1
unset label 2

# ============================================================================
# Plot 3: Learning Improvement - First vs Second WOT
# ============================================================================
set output 'out/layered_learning_improvement.png'
set title 'Learning Improvement: First WOT vs Second WOT'
set ylabel 'Boost (PSI)'
set y2label 'Duty Scale'
set yrange [0:9]
set y2range [0.6:1.0]
set ytics nomirror
set y2tics

plot 'out/layered_learning_improvement.csv' every ::1 using 1:4 with lines lw 2 lc rgb 'red' title 'Boost Actual', \
     '' every ::1 using 1:3 with lines lw 1.5 lc rgb 'blue' dt 2 title 'Boost Target', \
     '' every ::1 using 1:5 axes x1y2 with lines lw 2 lc rgb 'green' title 'Duty Scale', \
     '' every ::1 using 1:(-$6) with lines lw 1 lc rgb 'orange' title 'Error (act-tgt)'

# ============================================================================
# Plot 4: Feedforward with PI Comparison
# ============================================================================
set output 'out/layered_ff_with_pi.png'
set title 'Feedforward + Small Bounded PI'
set ylabel 'Boost (PSI)'
set y2label 'PI Output (PSI) / Duty Scale'
set yrange [0:9]
set y2range [-1:1.5]
set ytics nomirror
set y2tics

plot 'out/layered_ff_with_pi.csv' every ::1 using 1:7 with lines lw 2 lc rgb 'red' title 'Boost Actual', \
     '' every ::1 using 1:6 with lines lw 1.5 lc rgb 'blue' dt 2 title 'Boost Target', \
     '' every ::1 using 1:9 axes x1y2 with lines lw 1.5 lc rgb 'purple' title 'PI Output (PSI)', \
     '' every ::1 using 1:8 axes x1y2 with lines lw 2 lc rgb 'green' title 'Duty Scale'

# ============================================================================
# Plot 5: RPM Sweep
# ============================================================================
set output 'out/layered_rpm_sweep.png'
set title 'RPM Sweep with Learning'
set ylabel 'Boost (PSI)'
set y2label 'RPM / Duty Scale×5000'
set yrange [0:9]
set y2range [0:7000]
set ytics nomirror
set y2tics

plot 'out/layered_rpm_sweep.csv' every ::1 using 1:4 with lines lw 2 lc rgb 'red' title 'Boost Actual', \
     '' every ::1 using 1:3 with lines lw 1.5 lc rgb 'blue' dt 2 title 'Boost Target', \
     '' every ::1 using 1:2 axes x1y2 with lines lw 1 lc rgb 'gray' title 'RPM', \
     '' every ::1 using 1:($5*5000) axes x1y2 with lines lw 2 lc rgb 'green' title 'Duty Scale ×5000'
