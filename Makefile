#==============================================================================
# Makefile for Host-Side Desktop Firmware Verification Suite
# Compiler: GCC / Clang
# Target Platform: Windows / Linux / macOS (Desktop Host Simulation)
#==============================================================================

CC ?= gcc
CFLAGS ?= -Wall -Wextra -O2 -I. -IProjectFiles -Itest/mocks -DHOST_MOCK_I2C -DHOST_TEST

SRCS = \
	test/mocks/mock_hardware.c \
	test/mocks/mock_lcd.c \
	test/mocks/mock_i2c.c \
	ProjectFiles/Code/bno055.c \
	ProjectFiles/Code/sensor.c \
	ProjectFiles/Code/motors.c \
	ProjectFiles/Code/menus.c \
	ProjectFiles/Code/ports.c \
	ProjectFiles/Code/test_modes.c \
	ProjectFiles/Code/switch.c \
	ProjectFiles/Code/Display.c \
	ProjectFiles/Code/init.c \
	ProjectFiles/Code/dac.c \
	ProjectFiles/Code/led.c \
	ProjectFiles/Code/interrupts_timers.c \
	ProjectFiles/Code/interupt_ports.c \
	ProjectFiles/Code/vl53l0x.c \
	ProjectFiles/Code/optical_flow.c \
	ProjectFiles/Code/serial.c \
	test/test_pid.c \
	test/test_sensor.c \
	test/test_motors.c \
	test/test_sensors_i2c.c \
	test/test_fsm.c \
	test/test_serial.c \
	test/main_test.c

TARGET = test_runner.exe

.PHONY: all test clean

all: $(TARGET)

$(TARGET): $(SRCS)
	$(CC) $(CFLAGS) $(SRCS) -o $(TARGET)

test: $(TARGET)
	./$(TARGET)

clean:
	rm -f $(TARGET) test_runner
