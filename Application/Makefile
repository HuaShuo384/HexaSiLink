##############################################################################
# CH32V305GBU6 High-Speed DAPLink  --  command line build
#
#   make            build (elf + hex + bin + size report)
#   make clean      remove build directory
#   make rebuild    clean + build
#   make size       print section sizes
#   make dump       disassemble to build/<proj>.asm
#
# Toolchain: MounRiver Studio bundled xPack riscv-none-embed-gcc 8.2.0
# MRS3 与 MRS2 带的是**同一个 GCC 8.2.0**（只是安装目录不同），所以两者编出的
# 二进制一致；下面按 Studio3 -> Studio2 的顺序自动挑第一个存在的。
# 也可以显式覆盖： make MRS_ROOT=C:/somewhere/win32
# Shell used by make on this machine is cmd.exe (no sh on PATH), therefore all
# recipes avoid POSIX shell builtins.
##############################################################################

PROJECT      := CH32V305HSDAP
PYTHON       ?= python

##############################################################################
# Toolchain
##############################################################################
MRS_CANDIDATES := C:/MounRiver/MounRiver_Studio3/resources/app/resources/win32 \
                  C:/MounRiver/MounRiver_Studio2/resources/app/resources/win32
MRS_ROOT     ?= $(firstword $(wildcard $(MRS_CANDIDATES)))
TC_BIN       := $(MRS_ROOT)/components/WCH/Toolchain/RISC-V Embedded GCC/bin
MAKE_BIN     := $(MRS_ROOT)/others/Build_Tools/Make/bin

CC           := $(TC_BIN)/riscv-none-embed-gcc.exe
OBJCOPY      := $(TC_BIN)/riscv-none-embed-objcopy.exe
OBJDUMP      := $(TC_BIN)/riscv-none-embed-objdump.exe
SIZE         := $(TC_BIN)/riscv-none-embed-size.exe

##############################################################################
# Output layout
##############################################################################
BUILD_DIR    := build
LDSCRIPT     := Ld/Link.ld

##############################################################################
# Target architecture  (CH32V305 = RV32IMAC, soft float, ilp32)
##############################################################################
ARCH         := -march=rv32imac -mabi=ilp32 -msmall-data-limit=8 -msave-restore

##############################################################################
# Includes
##############################################################################
INC_DIRS := \
	-I../Library/Core \
	-I../Library/Debug \
	-I../Library/Peripheral/inc \
	-I../Library/System \
	-IUser \
	-IApp \
	-IDAP/Include \
	-I../Library/CherryUSB/common \
	-I../Library/CherryUSB/core \
	-I../Library/CherryUSB/class/cdc \
	-I../Library/CherryUSB/port/ch32/legacy/ch32hs \
	-ICherryRB

##############################################################################
# Defines
##############################################################################
# EXTRA_DEFS 给"同一份源码、不同编译开关"的对照构建留的口子，默认空。
# 例： make EXTRA_DEFS=-DFOO=1           （目前 SWD 引擎没有 DMA 开关）
# 注意：切换宏之后必须 make clean 再编，否则增量构建会留下旧目标文件。
EXTRA_DEFS   ?=
DEFS         := \
	-DCH32V30x_D8C \
	-DUSE_STDPERIPH_DRIVER \
	-DCONFIG_USBDEV_MAX_BUS=1 \
	$(EXTRA_DEFS)

##############################################################################
# Compiler flags
##############################################################################
CFLAGS       := $(ARCH) $(DEFS) $(INC_DIRS) \
	-Os -g \
	-fmessage-length=0 \
	-fsigned-char \
	-ffunction-sections \
	-fdata-sections \
	-fno-common \
	-Wall -Wno-unused-parameter \
	-Wno-unused-function

ASFLAGS      := $(ARCH) $(DEFS) $(INC_DIRS) -x assembler-with-cpp -c -g

##############################################################################
# Linker flags
##############################################################################
LDFLAGS      := $(ARCH) \
	-nostartfiles \
	-Wl,--gc-sections \
	-Wl,-Map=$(BUILD_DIR)/$(PROJECT).map \
	-Wl,--print-memory-usage \
	-T$(LDSCRIPT) \
	--specs=nano.specs \
	--specs=nosys.specs

##############################################################################
# Sources
##############################################################################
SRC_DIRS := \
	User \
	../Library/System \
	../Library/Core \
	../Library/Debug \
	../Library/Peripheral/src \
	App \
	DAP/Source \
	../Library/CherryUSB/core \
	../Library/CherryUSB/class/cdc \
	../Library/CherryUSB/port/ch32/legacy/ch32hs \
	CherryRB

# DAP/Reference holds the upstream bit-bang drivers (SW_DP.c, JTAG_DP.c, SWO.c,
# UART.c) for reading only.  It is deliberately absent from SRC_DIRS: SWD comes
# from App/SW_DP_GPIO.c + App/SWD_GPIO_Fast.S (GPIO/assembly), JTAG / SWO /
# the UART bridge are v2.
C_SRCS       := $(foreach d,$(SRC_DIRS),$(wildcard $(d)/*.c))
ASM_SRCS     := ../Library/Startup/startup_ch32v30x_D8C.S \
                App/SWD_GPIO_Fast.S

OBJS         := $(addprefix $(BUILD_DIR)/,$(notdir $(C_SRCS:.c=.o)))
OBJS         += $(addprefix $(BUILD_DIR)/,$(notdir $(ASM_SRCS:.S=.o)))

VPATH        := $(SRC_DIRS):../Library/Startup

##############################################################################
# Rules
##############################################################################
.PHONY: all clean rebuild size dump dirs

all: dirs $(BUILD_DIR)/$(PROJECT).hex $(BUILD_DIR)/$(PROJECT).bin size

dirs:
	@if not exist $(BUILD_DIR) mkdir $(BUILD_DIR)

$(BUILD_DIR)/%.o: %.c
	@"$(CC)" -c $(CFLAGS) -MMD -MP -o $@ $<

# JTAG 位拆引擎的代价模型：taken 分支约 5.5 周期、普通指令约 1.4 周期，
# 而 APB2 GPIO 访问只约 1.5 周期 —— 真正的杠杆是"指令数 + taken 分支数"。
# 展开 JTAG_DP.o 里那些编译期常量次数的位循环（31 次读 / 31 次写等），
# 可省掉每次迭代的循环控制与回跳。
#
# 只加在这一个目标文件上，源码零改动。
# 注意：GCC 不一定会展开含 volatile 访问的循环（GPIO 寄存器是 __IO），
# 改完必须用 objdump 确认内层循环真的变长了。
$(BUILD_DIR)/JTAG_DP.o: CFLAGS += -funroll-loops

# SWD 固定开销是 CPU 受限的；热文件单独 -O2，不压全局 -Os。
$(BUILD_DIR)/SW_DP_GPIO.o: CFLAGS += -O2
$(BUILD_DIR)/DAP.o: CFLAGS += -O2

$(BUILD_DIR)/%.o: %.S
	@"$(CC)" $(ASFLAGS) -o $@ $<

$(BUILD_DIR)/$(PROJECT).elf: $(OBJS)
	@"$(CC)" $(OBJS) $(LDFLAGS) -o $@
	@"$(PYTHON)" ../tools/fw.py patch $@

$(BUILD_DIR)/$(PROJECT).hex: $(BUILD_DIR)/$(PROJECT).elf
	@"$(OBJCOPY)" -O ihex $< $@

# NOTE: .init and .vector must be included.  With only "-j .text -j .data" the
# output starts at .text's load address (0x1C0) instead of 0, so the result is
# not a bootable image at all -- flashing it wipes the reset vector.
$(BUILD_DIR)/$(PROJECT).bin: $(BUILD_DIR)/$(PROJECT).elf
	@"$(OBJCOPY)" -O binary -j .image_header -j .init -j .vector -j .text -j .data $< $@

size: $(BUILD_DIR)/$(PROJECT).elf
	@"$(SIZE)" -A $<

dump: $(BUILD_DIR)/$(PROJECT).elf
	@"$(OBJDUMP)" -d -M no-aliases $< > $(BUILD_DIR)/$(PROJECT).asm

clean:
	@if exist $(BUILD_DIR) rmdir /s /q $(BUILD_DIR)

rebuild: clean all

-include $(wildcard $(BUILD_DIR)/*.d)
