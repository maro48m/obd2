# Host tests for the OBD2 parser and PID table.
# Compiles main/obd2.c against the stubs in stubs/ - no ESP32 and no hardware.
#
#   make          build and run
#   make build    build only
#   make clean

CC      ?= gcc
MAIN_DIR = ../../main
BUILD    = build

CFLAGS  = -std=c11 -g -O0 -Wall -Wextra \
          -Wno-unused-parameter -Wno-unused-variable -Wno-unused-but-set-variable \
          -I stubs -I $(MAIN_DIR)

# Stubs must win over the real ESP-IDF headers, so -I stubs comes first above.
SRCS    = test_obd2.c $(MAIN_DIR)/obd2.c
TARGET  = $(BUILD)/test_obd2

.PHONY: all build run clean

all: run

build: $(TARGET)

$(TARGET): $(SRCS) | $(BUILD)
	$(CC) $(CFLAGS) $(SRCS) -o $@ -lm

$(BUILD):
	mkdir -p $(BUILD)

run: $(TARGET)
	@./$(TARGET)

clean:
	rm -rf $(BUILD)
