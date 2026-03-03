# SpoolTool Simulator Makefile

CC = gcc
CFLAGS = -Wall -Wextra -O2 -I../../src -I../../include
LDFLAGS = -lm

TARGET = sim_test
SOURCES = sim_test.c plant_simulator.c
OBJECTS = $(SOURCES:.c=.o)

TARGET_LIVE = sim_live
SOURCES_LIVE = sim_live.c plant_simulator.c
OBJECTS_LIVE = $(SOURCES_LIVE:.c=.o)
LDFLAGS_LIVE = -lm -lncurses

TARGET_CEILING = sim_ceiling
SOURCES_CEILING = sim_ceiling.c plant_simulator.c
OBJECTS_CEILING = $(SOURCES_CEILING:.c=.o)

TARGET_FF = sim_feedforward
SOURCES_FF = sim_feedforward.c plant_simulator.c
OBJECTS_FF = $(SOURCES_FF:.c=.o)

.PHONY: all clean run live ceiling ff plot-ceiling plot-ff
.PHONY: sweep

all: $(TARGET) $(TARGET_LIVE) $(TARGET_CEILING) $(TARGET_FF)

$(TARGET): $(OBJECTS)
	$(CC) $(OBJECTS) $(LDFLAGS) -o $(TARGET)

$(TARGET_LIVE): $(OBJECTS_LIVE)
	$(CC) $(OBJECTS_LIVE) $(LDFLAGS_LIVE) -o $(TARGET_LIVE)

$(TARGET_CEILING): $(OBJECTS_CEILING)
	$(CC) $(OBJECTS_CEILING) $(LDFLAGS) -o $(TARGET_CEILING)

$(TARGET_FF): $(OBJECTS_FF)
	$(CC) $(OBJECTS_FF) $(LDFLAGS) -o $(TARGET_FF)

%.o: %.c
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f $(TARGET) $(TARGET_LIVE) $(TARGET_CEILING) $(TARGET_FF) $(OBJECTS) $(OBJECTS_LIVE) $(OBJECTS_CEILING) $(OBJECTS_FF)
	rm -f out/sim_*.csv out/ceiling_*.csv out/layered_*.csv

run: $(TARGET)
	@mkdir -p out
	./$(TARGET)
	@echo "Simulation complete. Results in out/sim_*.csv"
	@echo ""
	@echo "To plot results (requires gnuplot):"
	@echo "  make plot"

live: $(TARGET_LIVE)
	@mkdir -p out
	./$(TARGET_LIVE)

ceiling: $(TARGET_CEILING)
	@mkdir -p out
	./$(TARGET_CEILING)
	@echo ""
	@echo "To plot results:"
	@echo "  make plot-ceiling"

ff: $(TARGET_FF)
	@mkdir -p out
	./$(TARGET_FF)

out/ceiling_first_wot.csv: $(TARGET_CEILING)
	@mkdir -p out
	./$(TARGET_CEILING)

out/sim_ff_targetrpm.csv: $(TARGET_FF)
	@mkdir -p out
	./$(TARGET_FF)

plot-ceiling: out/ceiling_first_wot.csv
	@echo "Generating ceiling controller plots..."
	@gnuplot plot_ceiling.gp
	@echo "Plots saved to out/ceiling_*.png"

plot-ff: out/sim_ff_targetrpm.csv
	@echo "Generating feedforward plot..."
	@gnuplot plot_ff.gp
	@echo "Plot saved: out/sim_ff_targetrpm.png"

plot: out/sim_gradual.csv out/sim_stab.csv out/sim_cruise.csv out/sim_ff_stab.csv out/sim_ff_accel.csv out/sim_overcap.csv
	@echo "Generating plots..."
	@gnuplot plot.gp
	@echo "Plots saved: out/sim_gradual.png, out/sim_stab.png, out/sim_cruise.png, out/sim_ff_stab.png, out/sim_ff_accel.png, out/sim_overcap.png"

sweep: $(TARGET)
	./$(TARGET) --sweep
