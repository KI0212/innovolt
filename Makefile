CC       ?= gcc
CXX      ?= g++
ARM_CC   ?= arm-none-eabi-gcc
ARM_LD   ?= arm-none-eabi-gcc
ARM_OBJDUMP ?= arm-none-eabi-objdump
ARM_NM   ?= arm-none-eabi-nm
ARM_SIZE ?= arm-none-eabi-size
QEMU     ?= qemu-system-arm
PYTHON   ?= python3

BUILD_DIR := build
FREERTOS_DIR ?= third_party/FreeRTOS-Kernel

COMMON_SRCS := \
	firmware/common/q16.c \
	firmware/common/protocol.c \
	firmware/common/layer1_capture.c \
	firmware/common/layer2_classify.c \
	firmware/common/layer3_telemetry.c \
	firmware/common/selftest.c

HOST_SRCS := \
	$(COMMON_SRCS) \
	firmware/host/mock_platform.c \
	firmware/host/main_host.c

MODEL_SRCS := \
	model/hemopulse_model.cpp \
	model/main_model.cpp

COMMON_CFLAGS := -Wall -Wextra -Werror -Wno-unused-parameter -std=c11 -O2 -Ifirmware/common \
	-Wfloat-conversion -Wdouble-promotion -Wstrict-prototypes

CXXFLAGS := -Wall -Wextra -Werror -std=c++17 -O2 -Imodel -Ifirmware/common

ARM_CFLAGS := -mcpu=cortex-m4 -mthumb -mfloat-abi=soft -ffreestanding -fno-builtin \
	-fdata-sections -ffunction-sections -fno-common -O2 -g3 \
	-Wall -Wextra -Werror -Wno-unused-parameter -std=c11 \
	-Wfloat-conversion -Wdouble-promotion -Wstrict-prototypes \
	-Ifirmware/common -Ifirmware/target_mps2_an386 \
	-I$(FREERTOS_DIR)/include -I$(FREERTOS_DIR)/portable/GCC/ARM_CM3

ARM_LDFLAGS := -mcpu=cortex-m4 -mthumb -mfloat-abi=soft -nostdlib -nostartfiles \
	-T firmware/target_mps2_an386/mps2_an386.ld \
	-Wl,--gc-sections -Wl,-Map=$(BUILD_DIR)/hemopulse_mps2.map

TARGET_SRCS := \
	$(COMMON_SRCS) \
	firmware/target_mps2_an386/startup_mps2.c \
	firmware/target_mps2_an386/freertos_hooks.c \
	firmware/target_mps2_an386/uart_cmsdk.c \
	firmware/target_mps2_an386/libc_min.c \
	firmware/target_mps2_an386/main_target.c \
	$(FREERTOS_DIR)/list.c \
	$(FREERTOS_DIR)/queue.c \
	$(FREERTOS_DIR)/tasks.c \
	$(FREERTOS_DIR)/portable/GCC/ARM_CM3/port.c

STM32L4_CFLAGS := -mcpu=cortex-m4 -mthumb -mfloat-abi=soft -ffreestanding -fno-builtin \
	-fdata-sections -ffunction-sections -fno-common -O2 -g3 \
	-Wall -Wextra -Werror -Wno-unused-parameter -std=c11 \
	-Wfloat-conversion -Wdouble-promotion -Wstrict-prototypes \
	-Ifirmware/common -Ifirmware/target_stm32l4 \
	-I$(FREERTOS_DIR)/include -I$(FREERTOS_DIR)/portable/GCC/ARM_CM3

STM32L4_LDFLAGS := -mcpu=cortex-m4 -mthumb -mfloat-abi=soft -nostdlib -nostartfiles \
	-T firmware/target_stm32l4/stm32l476rg.ld \
	-Wl,--gc-sections -Wl,-Map=$(BUILD_DIR)/hemopulse_stm32l4.map

STM32L4_SRCS := \
	$(COMMON_SRCS) \
	firmware/target_stm32l4/startup_stm32l4.c \
	firmware/target_stm32l4/freertos_hooks.c \
	firmware/target_stm32l4/stm32l4_hw.c \
	firmware/target_stm32l4/libc_min.c \
	firmware/target_stm32l4/main_stm32l4.c \
	$(FREERTOS_DIR)/list.c \
	$(FREERTOS_DIR)/queue.c \
	$(FREERTOS_DIR)/tasks.c \
	$(FREERTOS_DIR)/portable/GCC/ARM_CM3/port.c

.PHONY: all host model train test test-unit target audit-elf target-stm32l4 audit-stm32l4 qemu parity-qemu bench-load demo plots report-pdf hidden-test fetch-freertos clean

all: host model

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

train:
	$(PYTHON) tools/train_classifier.py

host: $(BUILD_DIR) firmware/common/model_params.h $(HOST_SRCS)
	$(CC) $(COMMON_CFLAGS) -o $(BUILD_DIR)/hemopulse_host $(HOST_SRCS)

model: $(BUILD_DIR) firmware/common/model_params.h $(MODEL_SRCS)
	$(CXX) $(CXXFLAGS) -o $(BUILD_DIR)/hemopulse_model $(MODEL_SRCS)

test-unit: $(BUILD_DIR) firmware/common/model_params.h tools/test_q16_bounds.c $(COMMON_SRCS)
	$(CC) -Wall -Wextra -Werror -std=c11 -O2 -Ifirmware/common \
		-o $(BUILD_DIR)/test_q16_bounds tools/test_q16_bounds.c $(COMMON_SRCS) -lm
	./$(BUILD_DIR)/test_q16_bounds

test: host model test-unit
	$(PYTHON) tools/run_testbench.py

parity-qemu: host model
	$(PYTHON) tools/run_qemu_parity.py

bench-load:
	$(PYTHON) tools/bench_qemu_load.py

demo: host
	bash tools/demo.sh

fetch-freertos:
	@if [ ! -d "$(FREERTOS_DIR)" ]; then \
		mkdir -p third_party && \
		git clone --depth 1 --branch V11.1.0 https://github.com/FreeRTOS/FreeRTOS-Kernel.git $(FREERTOS_DIR); \
	else \
		echo "FreeRTOS-Kernel already present at $(FREERTOS_DIR)"; \
	fi

target: $(BUILD_DIR) firmware/common/model_params.h
	@if [ ! -f "$(FREERTOS_DIR)/tasks.c" ]; then \
		echo "ERROR: FreeRTOS-Kernel missing. Run 'make fetch-freertos' first."; exit 1; \
	fi
	$(ARM_CC) $(ARM_CFLAGS) $(ARM_LDFLAGS) -o $(BUILD_DIR)/hemopulse_mps2.elf $(TARGET_SRCS) -lgcc
	$(ARM_SIZE) $(BUILD_DIR)/hemopulse_mps2.elf

audit-elf: target
	$(PYTHON) tools/audit_elf.py $(BUILD_DIR)/hemopulse_mps2.elf \
		--objdump $(ARM_OBJDUMP) --nm $(ARM_NM) --size $(ARM_SIZE) --max-ram 32768 --forbid-l2-div64

target-stm32l4: $(BUILD_DIR) firmware/common/model_params.h
	@if [ ! -f "$(FREERTOS_DIR)/tasks.c" ]; then \
		echo "ERROR: FreeRTOS-Kernel missing. Run 'make fetch-freertos' first."; exit 1; \
	fi
	$(ARM_CC) $(STM32L4_CFLAGS) $(STM32L4_LDFLAGS) -o $(BUILD_DIR)/hemopulse_stm32l4.elf $(STM32L4_SRCS) -lgcc
	$(ARM_SIZE) $(BUILD_DIR)/hemopulse_stm32l4.elf

audit-stm32l4: target-stm32l4
	$(PYTHON) tools/audit_elf.py $(BUILD_DIR)/hemopulse_stm32l4.elf \
		--objdump $(ARM_OBJDUMP) --nm $(ARM_NM) --size $(ARM_SIZE) --max-ram 32768 --forbid-l2-div64

qemu: audit-elf
	$(QEMU) -machine mps2-an386 -cpu cortex-m4 -nographic -monitor none -serial stdio \
		-kernel $(BUILD_DIR)/hemopulse_mps2.elf -semihosting-config enable=on,target=native

plots:
	$(PYTHON) tools/generate_plots.py

report-pdf:
	$(PYTHON) tools/build_report_pdf.py

hidden-test: host
	$(PYTHON) tools/hidden_gen_sim.py

clean:
	rm -rf $(BUILD_DIR)
