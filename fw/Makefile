# Лига-41А — Makefile для сборки прошивки ATmega8A
#
# Программатор по умолчанию — usbasp. Если у тебя другой (usbtiny, arduino,
# stk500v2, ...) — поменяй PROGRAMMER ниже или вызови:
#   make flash PROGRAMMER=arduino PORT=/dev/ttyUSB0

MCU        = atmega8
F_CPU      = 6000000UL
PROGRAMMER = stk500v1
SPEED      = 19200
PORT       = /dev/ttyUSB0

CC      = avr-gcc
OBJCOPY = avr-objcopy
SIZE    = avr-size
AVRDUDE = avrdude

CFLAGS  = -mmcu=$(MCU) -DF_CPU=$(F_CPU) -Wall -Wextra -Os -std=gnu99
SRC     = src/main.c
ELF     = build/main.elf
HEX     = build/main.hex

.PHONY: all clean flash fuses size

all: $(HEX) size

build:
	mkdir -p build

$(ELF): $(SRC) | build
	$(CC) $(CFLAGS) $(SRC) -o $(ELF)

$(HEX): $(ELF)
	$(OBJCOPY) -O ihex -R .eeprom $(ELF) $(HEX)

size: $(ELF)
	$(SIZE) --format=avr --mcu=$(MCU) $(ELF)

# Прошить flash (сам код). Chip уже должен быть с правильными fuse — см. `make fuses`.
flash: $(HEX)
	$(AVRDUDE) -c $(PROGRAMMER) -p $(MCU) -b $(SPEED) -P $(PORT) -U flash:w:$(HEX):i

# Прошить fuse-биты (один раз, для НОВОГО/чистого чипа или если он ещё не
# настроен на внешний кварц). См. README.md — там объяснение каждого бита,
# ОБЯЗАТЕЛЬНО сверь значения с fuse-калькулятором перед прошивкой.
# lfuse=0xAF: внешний кварц 3-8МГц, BOD включен на 2.7В
# hfuse=0xD9: ISP включен, reset включен, без бутлоадера
fuses:
	$(AVRDUDE) -c $(PROGRAMMER) -p $(MCU) -b $(SPEED) -P $(PORT) -U lfuse:w:0x2F:m -U hfuse:w:0xD9:m

clean:
	rm -rf build
