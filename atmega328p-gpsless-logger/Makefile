MCU      = atmega328p
F_CPU    = 16000000UL
BAUD     = 9600UL
CC       = avr-gcc
OBJCOPY  = avr-objcopy
SIZE     = avr-size

CFLAGS   = -mmcu=$(MCU) -DF_CPU=$(F_CPU) -DBAUD=$(BAUD) -Os -Wall -Wextra -std=gnu11
LDFLAGS  = -mmcu=$(MCU)
LDLIBS   = -lm

SRCS = \
    src/main.c \
    src/uart.c \
    src/i2c.c \
    src/mpu6050.c \
    src/neo8m.c \
    src/sim800l.c \
    src/kalman.c \
    src/io_feedback.c \
    src/logger.c

OBJS = $(SRCS:.c=.o)
TARGET = build/logger

all: $(TARGET).hex size

$(TARGET).elf: $(OBJS)
	@mkdir -p build
	$(CC) $(LDFLAGS) $(OBJS) $(LDLIBS) -o $@

$(TARGET).hex: $(TARGET).elf
	$(OBJCOPY) -O ihex -R .eeprom $< $@

src/%.o: src/%.c
	$(CC) $(CFLAGS) -c $< -o $@

size: $(TARGET).elf
	$(SIZE) --mcu=$(MCU) -C --format=avr $<

flash: $(TARGET).hex
	avrdude -c usbasp -p m328p -U flash:w:$(TARGET).hex:i

clean:
	rm -rf $(OBJS) build

.PHONY: all size flash clean
