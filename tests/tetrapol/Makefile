CC ?= gcc
CFLAGS := -O2 -Wall -Wextra -I.
BUILD := build

.PHONY: all test clean

all: $(BUILD)/tetrapol_rpcelp_q.o $(BUILD)/tetrapol_dm32.o $(BUILD)/tetrapol_rfoundry.o

$(BUILD):
	mkdir -p $(BUILD)

$(BUILD)/tetrapol_rpcelp_q.o: tetrapol_rpcelp_q.c tetrapol_rpcelp_q.h | $(BUILD)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/tetrapol_dm32.o: tetrapol_dm32.c tetrapol_dm32.h tetrapol_rpcelp_q.h | $(BUILD)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/tetrapol_rfoundry.o: tetrapol_rfoundry.c tetrapol_rfoundry.h tetrapol_dm32.h | $(BUILD)
	$(CC) $(CFLAGS) -c $< -o $@

test: all
	$(CC) $(CFLAGS) test_tetrapol_dm32.c $(BUILD)/tetrapol_dm32.o $(BUILD)/tetrapol_rpcelp_q.o -o $(BUILD)/test_tetrapol_dm32
	$(CC) $(CFLAGS) test_tetrapol_loopback.c $(BUILD)/tetrapol_rpcelp_q.o -o $(BUILD)/test_tetrapol_loopback
	$(BUILD)/test_tetrapol_dm32
	$(BUILD)/test_tetrapol_loopback

clean:
	rm -rf $(BUILD)
