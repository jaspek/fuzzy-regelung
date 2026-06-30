# Build the C fuzzy controller demo.
#
#   make        build the ./fuzzyctl binary
#   make run    build and run the simulation
#   make test   build and smoke-test (did the loop settle near the set-point?)
#   make clean  remove build artefacts
#
# Reusable layers (copy into your own project as needed):
#   fuzzy.{c,h}            -- generic Mamdani engine, no malloc, no libm
#   temp_controller.{c,h}  -- the fuzzy PD controller, no I/O
#   plant.{c,h}            -- the demo's thermal plant model
#   demo.c                 -- the closed-loop demo (the only file with main)

CC      ?= cc
CFLAGS  ?= -std=c99 -O2 -Wall -Wextra -Wpedantic
# The engine uses only +,-,*,/ and comparisons, so no math library is needed.
LDLIBS  ?=

BIN     := fuzzyctl
OBJS    := fuzzy.o temp_controller.o plant.o demo.o

.PHONY: all run test clean

all: $(BIN)

$(BIN): $(OBJS)
	$(CC) $(CFLAGS) -o $@ $(OBJS) $(LDLIBS)

fuzzy.o: fuzzy.c fuzzy.h
	$(CC) $(CFLAGS) -c fuzzy.c -o $@

temp_controller.o: temp_controller.c temp_controller.h fuzzy.h
	$(CC) $(CFLAGS) -c temp_controller.c -o $@

plant.o: plant.c plant.h
	$(CC) $(CFLAGS) -c plant.c -o $@

demo.o: demo.c temp_controller.h plant.h fuzzy.h
	$(CC) $(CFLAGS) -c demo.c -o $@

run: $(BIN)
	./$(BIN)

# Smoke test: the closed loop must settle near the final set-point (40 degC).
test: $(BIN)
	@./$(BIN) | awk '/final temperature/ { \
		if ($$3 > 38 && $$3 < 42) { print "TEST PASS: final temp", $$3, "degC"; exit 0 } \
		else { print "TEST FAIL: final temp", $$3, "degC"; exit 1 } }'

clean:
	rm -f $(BIN) $(OBJS)
