##############################################################################
# 顶层构建：Application（应用，0x4100）+ Bootloader（BL，0x0000）
#
#   make            应用 + BL + 合并镜像（= make merged）
#   make app        只编应用，产出 build/app.bin（0x4000，带头部）
#   make bl         只编 Bootloader，产出 build/bl.bin（0x0）
#   make merged     应用 + BL + 合并整片镜像 build/merged.bin/.hex
#   make clean
#
# 子工程各自有 Makefile；MRS 工程（Application/Application.wvproj、
# Bootloader/Bootloader.wvproj）与这里的源码/链接脚本一致。
##############################################################################

PROJECT      := CH32V305HSDAP
PYTHON       ?= python

.PHONY: all app bl merged clean

all: merged

app:
	@"$(MAKE)" -C Application SHELL=cmd.exe
	@$(PYTHON) -c "import os,shutil;os.makedirs('build',exist_ok=True);shutil.copyfile('Application/build/$(PROJECT).bin','build/app.bin')"

bl:
	@"$(MAKE)" -C Bootloader SHELL=cmd.exe
	@$(PYTHON) -c "import os,shutil;os.makedirs('build',exist_ok=True);shutil.copyfile('Bootloader/build/HSDAP_BL.bin','build/bl.bin')"

merged: app bl
	@$(PYTHON) tools/fw.py merged build/bl.bin build/app.bin build/merged.bin

clean:
	-@"$(MAKE)" -C Application SHELL=cmd.exe clean
	-@"$(MAKE)" -C Bootloader SHELL=cmd.exe clean
	-@$(PYTHON) -c "import shutil;shutil.rmtree('build', ignore_errors=True)"