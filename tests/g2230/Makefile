# Builds the MSP430G2230 test firmware used by MSP430G2230Test.
# Needs TI's msp430-elf-gcc. Set MSP430_GCC_DIR to its installation directory.
# The result is committed as firmware/g2230/g2230-test.elf, because CI has no
# MSP430 compiler.

MSP430_GCC_DIR ?= /opt/msp430/9.3.1
CC = $(MSP430_GCC_DIR)/bin/msp430-elf-gcc
SIZE = $(MSP430_GCC_DIR)/bin/msp430-elf-size
INCLUDE_DIR = $(MSP430_GCC_DIR)/include

MCU = msp430g2230
CFLAGS = -mmcu=$(MCU) -Os -g -Wall -Wextra -I$(INCLUDE_DIR)
LDFLAGS = -L$(INCLUDE_DIR)

TARGET = ../../firmware/g2230/g2230-test.elf

all: $(TARGET)

$(TARGET): g2230-test.c
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $<
	$(SIZE) $@

clean:
	rm -f $(TARGET)

.PHONY: all clean
