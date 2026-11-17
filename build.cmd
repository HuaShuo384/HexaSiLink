@echo off
rem Double-click entry for build.ps1 (PowerShell blocks .ps1 double-click).
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0build.ps1"
pause