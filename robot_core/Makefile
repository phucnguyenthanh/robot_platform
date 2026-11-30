# Build & test robot_core on a PC (Linux/macOS).
#   make test         - build and run every C + Python + end-to-end test
#   make report       - run every test level and generate docs/test/RC-TR-test-report.md
#   make sim          - build the virtual MCU (build/rc_sim) to try host software without hardware
#   make check-ports  - syntax-check the FreeRTOS/STM32 ports with stub headers
#   make clean
#
# On the MCU: do not use this Makefile. Add src/, drivers/, profiles/,
# 1 OSAL port, 1 board HAL file and the robot configuration file to the project
# (STM32CubeIDE, PlatformIO, CMake...). Xem README.md.

CC      ?= gcc
BUILD   := build
WARN    := -Wall -Wextra -Werror -Wshadow -Wdouble-promotion -Wstrict-prototypes -Wundef
CFLAGS  := -std=c11 -O1 -g $(WARN) -Iinclude -Iports/posix
SAN     := -fsanitize=address,undefined -fno-omit-frame-pointer

CORE_SRC := src/rc_core.c src/rc_protocol.c src/rc_hal.c \
            drivers/servo_pwm.c drivers/dc_motor.c drivers/sensors_basic.c \
            profiles/profile_basic.c profiles/profile_legged.c
POSIX_SRC := ports/posix/osal_posix.c ports/posix/hal_sim.c
EX_SRC   := examples/hexapod/hexapod_config.c examples/diffdrive/diffdrive_config.c

.PHONY: all test sim report check-ports clean

all: $(BUILD)/test_rc $(BUILD)/rc_sim

TEST_SRC := tests/tc_runner.c tests/host_sim.c tests/test_protocol.c tests/test_config_comm.c \
            tests/test_control_safety.c tests/test_drivers.c tests/test_profiles.c

$(BUILD)/test_rc: $(CORE_SRC) $(POSIX_SRC) $(EX_SRC) $(TEST_SRC) $(wildcard include/rc/*.h tests/*.h)
	@mkdir -p $(BUILD)
	$(CC) $(CFLAGS) $(SAN) -o $@ $(CORE_SRC) $(POSIX_SRC) $(EX_SRC) $(TEST_SRC) -lm -lpthread

# Virtual MCU running on the PC, talking over a fake serial port (pty)
$(BUILD)/rc_sim: $(CORE_SRC) $(POSIX_SRC) $(EX_SRC) examples/sim_main.c $(wildcard include/rc/*.h)
	@mkdir -p $(BUILD)
	$(CC) $(CFLAGS) -Iexamples -o $@ $(CORE_SRC) $(POSIX_SRC) $(EX_SRC) examples/sim_main.c -lm -lpthread

sim: $(BUILD)/rc_sim

test: $(BUILD)/test_rc $(BUILD)/rc_sim
	./$(BUILD)/test_rc --vectors $(BUILD)/vectors.txt --json $(BUILD)/results_c.json
	python3 tools/test_rc_proto.py --vectors $(BUILD)/vectors.txt --json $(BUILD)/results_py.json
	python3 tools/test_e2e.py --sim $(BUILD)/rc_sim --json $(BUILD)/results_e2e.json

# Run EVERY test level (build, unit, integration, system) and generate docs/test/RC-TR-test-report.md
report:
	python3 tools/run_tests.py

# Test-compile the embedded ports with stub headers (syntax/type checks only, not run)
STUB_FLAGS := -std=c11 -O1 $(WARN) -Wno-unused-parameter -Iinclude -Itests/stubs \
              -Iports/freertos -Iports/stm32 -Iports/cortexm_baremetal
check-ports:
	@mkdir -p $(BUILD)
	$(CC) $(STUB_FLAGS) -c ports/freertos/osal_freertos.c -o $(BUILD)/osal_freertos.o
	$(CC) $(STUB_FLAGS) -c ports/cortexm_baremetal/osal_cortexm.c -o $(BUILD)/osal_cortexm.o
	$(CC) $(STUB_FLAGS) -c ports/stm32/hal_stm32.c -o $(BUILD)/hal_stm32.o
	$(CC) $(STUB_FLAGS) -Iexamples/hexapod -c examples/hexapod/main_freertos.c -o $(BUILD)/main_freertos.o
	$(CC) $(STUB_FLAGS) -Iexamples/diffdrive -c examples/diffdrive/main_baremetal.c -o $(BUILD)/main_baremetal.o
	@echo "check-ports: OK"

clean:
	rm -rf $(BUILD)
