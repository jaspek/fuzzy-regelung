# Build the C fuzzy controller demo.
#
#   make        build the ./fuzzyctl binary
#   make run    build and run the simulation
#   make clean  remove build artefacts
#
# The code is plain C99 with no dependencies beyond the standard library.

CC      ?= cc
CFLAGS  ?= -std=c99 -O2 -Wall -Wextra -Wpedantic
# The engine uses only +,-,*,/ and comparisons, so no math library is needed.
LDLIBS  ?=

BIN     := fuzzyctl
OBJS    := fuzzy.o controller.o

.PHONY: all run test clean

all: $(BIN)

$(BIN): $(OBJS)
	$(CC) $(CFLAGS) -o $@ $(OBJS) $(LDLIBS)

fuzzy.o: fuzzy.c fuzzy.h
	$(CC) $(CFLAGS) -c fuzzy.c -o $@

controller.o: controller.c fuzzy.h
	$(CC) $(CFLAGS) -c controller.c -o $@

run: $(BIN)
	./$(BIN)

# Smoke test: the closed loop must settle near the final set-point (40 degC).
test: $(BIN)
	@./$(BIN) | awk '/final temperature/ { \
		if ($$3 > 38 && $$3 < 42) { print "TEST PASS: final temp", $$3, "degC"; exit 0 } \
		else { print "TEST FAIL: final temp", $$3, "degC"; exit 1 } }'

clean:
	rm -f $(BIN) $(OBJS)
