@echo off
setlocal
chcp 65001 >nul
cd /d "%~dp0.."
set "PATH=C:\Program Files\mingw64\bin;%PATH%"
if not exist build mkdir build

gcc -O2 -Wall -Wextra -static -o build\bl_enter.exe tools\bl_enter.c -lwinusb -lcfgmgr32
if errorlevel 1 (
    echo [x] 编译失败，检查 MinGW64 是否在 C:\Program Files\mingw64
    pause
    exit /b 1
)
copy /y build\bl_enter.exe tools\bl_enter.exe >nul
echo [ok] build\bl_enter.exe 和 tools\bl_enter.exe
pause
endlocal