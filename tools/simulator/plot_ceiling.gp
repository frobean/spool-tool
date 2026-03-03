set terminal png size 1400,900
set datafile separator ','
set datafile commentschars '#'

set xlabel 'Time (s)'

# ============================================================================
# Plot 1: First WOT - Must Not Overshoot
# ============================================================================
set output 'out/ceiling_first_wot.png'
set title 'First WOT Ever - Ceiling Controller (Must Not Overshoot)'
set ylabel 'Boost (PSI) / Duty×10'
set yrange [0:9]

# Reference lines
set arrow 1 from 0,7 to 8,7 nohead lc rgb 'red' dt 2 lw 2
set arrow 2 from 0,6 to 8,6 nohead lc rgb 'orange' dt 3 lw 1
set label 1 "Ceiling (7 PSI)" at 6,7.3 center tc rgb 'red'
set label 2 "Backoff Zone" at 6,6.3 center tc rgb 'orange'

plot 'out/ceiling_first_wot.csv' every ::1 using 1:7 with lines lw 2 lc rgb 'red' title 'Boost Actual', \
     '' every ::1 using 1:6 with lines lw 1.5 lc rgb 'blue' dt 2 title 'Boost Target', \
     '' every ::1 using 1:($8*10) with lines lw 2 lc rgb 'green' title 'Duty ×10', \
     '' every ::1 using 1:2 with filledcurves y1=0 lc rgb 'gray' fs transparent solid 0.1 title 'Throttle'

unset arrow 1
unset arrow 2
unset label 1
unset label 2

# ============================================================================
# Plot 2: Multiple WOT Events
# ============================================================================
set output 'out/ceiling_multiple_wot.png'
set title 'Multiple WOT Events - Consistent Behavior'
set ylabel 'Boost (PSI) / Duty×10'
set yrange [0:9]

set arrow 1 from 0,7 to 15,7 nohead lc rgb 'red' dt 2 lw 2
set label 1 "Ceiling (7 PSI)" at 7.5,7.3 center tc rgb 'red'

plot 'out/ceiling_multiple_wot.csv' every ::1 using 1:4 with lines lw 2 lc rgb 'red' title 'Boost Actual', \
     '' every ::1 using 1:3 with lines lw 1.5 lc rgb 'blue' dt 2 title 'Boost Target', \
     '' every ::1 using 1:($5*10) with lines lw 2 lc rgb 'green' title 'Duty ×10', \
     '' every ::1 using 1:2 with filledcurves y1=0 lc rgb 'gray' fs transparent solid 0.1 title 'Throttle'

unset arrow 1
unset label 1

# ============================================================================
# Plot 3: RPM Change During WOT
# ============================================================================
set output 'out/ceiling_rpm_change.png'
set title 'RPM Change During WOT (3000→6000 RPM)'
set ylabel 'Boost (PSI)'
set y2label 'RPM'
set yrange [0:9]
set y2range [2000:7000]
set ytics nomirror
set y2tics

set arrow 1 from 0,7 to 10,7 nohead lc rgb 'red' dt 2 lw 2

plot 'out/ceiling_rpm_change.csv' every ::1 using 1:5 with lines lw 2 lc rgb 'red' title 'Boost Actual', \
     '' every ::1 using 1:4 with lines lw 1.5 lc rgb 'blue' dt 2 title 'Boost Target', \
     '' every ::1 using 1:3 axes x1y2 with lines lw 1 lc rgb 'gray' title 'RPM', \
     '' every ::1 using 1:($6*10) with lines lw 2 lc rgb 'green' title 'Duty ×10'

unset arrow 1
unset y2label
unset y2tics
unset y2range

# ============================================================================
# Plot 4: Partial Throttle
# ============================================================================
set output 'out/ceiling_partial_throttle.png'
set title 'Partial Throttle (50%) - Lower Boost Target'
set ylabel 'Boost (PSI) / Duty×10'
set yrange [0:9]
set ytics nomirror

set arrow 1 from 0,7 to 8,7 nohead lc rgb 'red' dt 2 lw 2

plot 'out/ceiling_partial_throttle.csv' every ::1 using 1:4 with lines lw 2 lc rgb 'red' title 'Boost Actual', \
     '' every ::1 using 1:3 with lines lw 1.5 lc rgb 'blue' dt 2 title 'Boost Target', \
     '' every ::1 using 1:($5*10) with lines lw 2 lc rgb 'green' title 'Duty ×10', \
     '' every ::1 using 1:2 with filledcurves y1=0 lc rgb 'gray' fs transparent solid 0.1 title 'Throttle'

unset arrow 1

# ============================================================================
# Plot 5: Rapid Throttle Changes (Stress Test)
# ============================================================================
set output 'out/ceiling_rapid_throttle.png'
set title 'Rapid Throttle Changes - Stress Test'
set ylabel 'Boost (PSI) / Duty×10'
set yrange [0:9]

set arrow 1 from 0,7 to 10,7 nohead lc rgb 'red' dt 2 lw 2
set label 1 "Ceiling (7 PSI)" at 5,7.3 center tc rgb 'red'

plot 'out/ceiling_rapid_throttle.csv' every ::1 using 1:4 with lines lw 2 lc rgb 'red' title 'Boost Actual', \
     '' every ::1 using 1:3 with lines lw 1.5 lc rgb 'blue' dt 2 title 'Boost Target', \
     '' every ::1 using 1:($5*10) with lines lw 2 lc rgb 'green' title 'Duty ×10', \
     '' every ::1 using 1:2 with filledcurves y1=0 lc rgb 'gray' fs transparent solid 0.1 title 'Throttle'

unset arrow 1
unset label 1
