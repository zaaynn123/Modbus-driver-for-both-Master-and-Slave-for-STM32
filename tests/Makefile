# Host build of the driver plus its tests. Usage: make -C tests

CC      ?= gcc
CFLAGS  ?= -std=c99 -Wall -Wextra -Werror -Wconversion -Wno-sign-conversion -O2 -g
SAN     ?= -fsanitize=address,undefined -fno-omit-frame-pointer
SRC      = ../Src/modbus_crc.c ../Src/modbusSlave.c ../Src/ModbusProtocolHandler.c ../Src/ModbusCommandHandler.c test_modbus.c
INC      = -Ihal_stub -I../Inc

.PHONY: all test clean

all: test

test: test_modbus
	./test_modbus

test_modbus: $(SRC) $(wildcard ../Inc/*.h) hal_stub/main.h
	$(CC) $(CFLAGS) $(SAN) $(INC) $(SRC) -o $@

clean:
	rm -f test_modbus
