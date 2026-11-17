##############################################################################
# Bootloader（MounRiver 工程 Bootloader 的命令行构建）
#
#   make            build（elf + hex + bin + size）
#   make clean
#   make rebuild
#
# MRS 里 Build 走的是同一套源码/链接脚本（Ld/Link.ld，0x0，上限 16 KB）；
# 这个 Makefile 给命令行 / make merged / CI 用。
##############################################################################

PROJECT      := HSDAP_BL

MRS_CANDIDATES := C:/MounRiver/MounRiver_Studio3/resources/app/resources/win32 \
                  C:/MounRiver/MounRiver_Studio2/resources/app/resources/win32
MRS_ROOT     ?= $(firstword $(wildcard $(MRS_CANDIDATES)))
TC_BIN       := $(MRS_ROOT)/components/WCH/Toolchain/RISC-V Embedded GCC/bin

CC           := $(TC_BIN)/riscv-none-embed-gcc.exe
OBJCOPY      := $(TC_BIN)/riscv-none-embed-objcopy.exe
OBJDUMP      := $(TC_BIN)/riscv-none-embed-objdump.exe
SIZE         := $(TC_BIN)/riscv-none-embed-size.exe

BUILD_DIR    := build
LDSCRIPT     := Ld/Link.ld

ARCH         := -march=rv32imac -mabi=ilp32 -msmall-data-limit=8 -msave-restore

INC_DIRS := \
	-IUser \
	-IUser/vfat \
	-I../Library/Core \
	-I../Library/Debug \
	-I../Library/Peripheral/inc \
	-I../Library/System \
	-I../Library/CherryUSB/common \
	-I../Library/CherryUSB/core \
	-I../Library/CherryUSB/class/msc \
	-I../Library/CherryUSB/port/ch32/legacy/ch32hs

DEFS         := \
	-DCH32V30x_D8C \
	-DUSE_STDPERIPH_DRIVER \
	-DCONFIG_USBDEV_MAX_BUS=1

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

LDFLAGS      := $(ARCH) \
	-nostartfiles \
	-Wl,--gc-sections \
	-Wl,-Map=$(BUILD_DIR)/$(PROJECT).map \
	-Wl,--print-memory-usage \
	-T$(LDSCRIPT) \
	--specs=nano.specs \
	--specs=nosys.specs

C_SRCS := \
	User/main.c User/usb_msc.c User/vfat/vfat.c \
	../Library/System/system_ch32v30x.c \
	../Library/Core/core_riscv.c \
	../Library/Debug/debug.c \
	../Library/Peripheral/src/ch32v30x_bkp.c \
	../Library/Peripheral/src/ch32v30x_flash.c \
	../Library/Peripheral/src/ch32v30x_misc.c \
	../Library/Peripheral/src/ch32v30x_pwr.c \
	../Library/Peripheral/src/ch32v30x_rcc.c \
	../Library/CherryUSB/core/usbd_core.c \
	../Library/CherryUSB/class/msc/usbd_msc.c \
	../Library/CherryUSB/port/ch32/legacy/ch32hs/usb_dc_usbhs.c
ASM_SRCS     := ../Library/Startup/startup_ch32v30x_D8C.S

OBJS         := $(addprefix $(BUILD_DIR)/,$(notdir $(C_SRCS:.c=.o))) \
                $(addprefix $(BUILD_DIR)/,$(notdir $(ASM_SRCS:.S=.o)))

VPATH        := User User/vfat ../Library/System ../Library/Core ../Library/Debug ../Library/Peripheral/src ../Library/CherryUSB/core ../Library/CherryUSB/class/msc ../Library/CherryUSB/port/ch32/legacy/ch32hs ../Library/Startup

.PHONY: all clean rebuild size dump dirs

all: dirs $(BUILD_DIR)/$(PROJECT).hex $(BUILD_DIR)/$(PROJECT).bin size

dirs:
	@if not exist $(BUILD_DIR) mkdir $(BUILD_DIR)

$(BUILD_DIR)/%.o: %.c
	@"$(CC)" -c $(CFLAGS) -MMD -MP -o $@ $<

$(BUILD_DIR)/%.o: %.S
	@"$(CC)" $(ASFLAGS) -o $@ $<

$(BUILD_DIR)/$(PROJECT).elf: $(OBJS)
	@"$(CC)" $(OBJS) $(LDFLAGS) -o $@

$(BUILD_DIR)/$(PROJECT).hex: $(BUILD_DIR)/$(PROJECT).elf
	@"$(OBJCOPY)" -O ihex $< $@

$(BUILD_DIR)/$(PROJECT).bin: $(BUILD_DIR)/$(PROJECT).elf
	@"$(OBJCOPY)" -O binary -j .init -j .vector -j .text -j .data $< $@

size: $(BUILD_DIR)/$(PROJECT).elf
	@"$(SIZE)" -A $<

dump: $(BUILD_DIR)/$(PROJECT).elf
	@"$(OBJDUMP)" -d -M no-aliases $< > $(BUILD_DIR)/$(PROJECT).asm

clean:
	@if exist $(BUILD_DIR) rmdir /s /q $(BUILD_DIR)

rebuild: clean all

-include $(wildcard $(BUILD_DIR)/*.d)
