set terminal png size 1200,800
set datafile separator ','
set datafile commentschars '#'

# gnuplot treats blank lines as data block separators.

set xlabel 'Time (s)'
set ylabel 'Boost (PSI)'
set y2label 'Throttle'
set y2range [0:1]
set ytics nomirror
set y2tics

# Test 0: Gradual throttle
set output 'out/sim_gradual.png'
set title 'Gradual Throttle: Input vs Boost'
plot 'out/sim_gradual.csv' every ::1 using 1:8 with lines title 'Boost Actual', \
     '' every ::1 using 1:7 with lines title 'Boost Target', \
     '' every ::1 using 1:2 axes x1y2 with lines title 'Throttle'

# Test 1: Throttle stab
set output 'out/sim_stab.png'
set title 'Throttle Stab: Input vs Boost'
set y2label 'Throttle / Duty / Overboost'
set y2range [0:1]
plot 'out/sim_stab.csv' every ::1 using 1:7 with lines title 'Boost Actual', \
     '' every ::1 using 1:6 with lines title 'Boost Target', \
     '' every ::1 using 1:2 axes x1y2 with lines title 'Throttle', \
     '' every ::1 using 1:8 axes x1y2 with lines title 'Duty', \
     '' every ::1 using 1:10 axes x1y2 with lines title 'Overboost'

# Test 2: Steady cruise
set output 'out/sim_cruise.png'
set title 'Steady Cruise: Input vs Boost'
plot 'out/sim_cruise.csv' every ::1 using 1:8 with lines title 'Boost Actual', \
     '' every ::1 using 1:7 with lines title 'Boost Target', \
     '' every ::1 using 1:2 axes x1y2 with lines title 'Throttle'

# Test 3: Feedforward throttle stab (boost detail)
set output 'out/sim_ff_stab.png'
set title 'Feedforward Stab: Boost Actual'
set ylabel 'Boost (PSI)'
unset y2label
unset y2tics
unset y2range
set yrange [0:9]
plot 'out/sim_ff_stab.csv' every ::1 using 1:9 with lines title 'Boost Actual'

# Test 4: Feedforward accel (boost detail)
set output 'out/sim_ff_accel.png'
set title 'Feedforward Accel: Boost Actual'
set ylabel 'Boost (PSI)'
set yrange [0:9]
plot 'out/sim_ff_accel.csv' every ::1 using 1:9 with lines title 'Boost Actual'

# Test 5: Overcap @ 4000/5500 RPM
set output 'out/sim_overcap.png'
set title 'Overcap: Boost Target vs Actual'
set ylabel 'Boost (PSI)'
set y2label 'Shortfall (lb-ft)'
set y2range [-200:300]
set y2tics
plot 'out/sim_overcap.csv' every ::1 using 1:11 with lines title 'Boost Target', \
     '' every ::1 using 1:12 with lines title 'Boost Actual', \
     '' every ::1 using 1:8 axes x1y2 with lines title 'Shortfall'
