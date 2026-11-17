# 一键构建合并固件：Bootloader + 镜像头 + 应用 -> build/merged.bin/.hex
#
# 双击用 build.cmd；或在 PowerShell 里：
#   powershell -ExecutionPolicy Bypass -File .\build.ps1
#
# 依赖：MounRiver Studio（自带 RISC-V GCC 与 make）、Python 3（fw.py 打包用）。

$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $MyInvocation.MyCommand.Path
Set-Location $root

function Find-Make {
    $c = Get-Command make -ErrorAction SilentlyContinue
    if ($c) { return $c.Source }
    $c = Get-Command mingw32-make -ErrorAction SilentlyContinue
    if ($c) { return $c.Source }
    $cands = @(
        'C:\MounRiver\MounRiver_Studio3\resources\app\resources\win32\others\Build_Tools\Make\bin\make.exe',
        'C:\MounRiver\MounRiver_Studio2\resources\app\resources\win32\others\Build_Tools\Make\bin\make.exe'
    )
    foreach ($p in $cands) { if (Test-Path $p) { return $p } }
    return $null
}

$python = Get-Command python -ErrorAction SilentlyContinue
if (-not $python) {
    Write-Host '找不到 Python，请安装 Python 3 并加入 PATH' -ForegroundColor Red
    exit 2
}

$make = Find-Make
if (-not $make) {
    Write-Host '找不到 make：请安装 MounRiver Studio（自带 make 与 RISC-V GCC）' -ForegroundColor Red
    exit 2
}

Write-Host "make  : $make"
Write-Host "python: $($python.Source)"
Write-Host ''

& $make merged
if ($LASTEXITCODE -ne 0) {
    Write-Host ''
    Write-Host '构建失败，见上面的错误信息' -ForegroundColor Red
    exit $LASTEXITCODE
}

Write-Host ''
$files = @(
    'build\bl.bin',
    'build\app.bin',
    'build\merged.bin',
    'build\merged.hex'
)
foreach ($f in $files) {
    if (Test-Path $f) {
        Write-Host ('  {0,-16} {1,8:N0} B' -f $f, (Get-Item $f).Length)
    }
}
Write-Host ''
Write-Host '一次烧录：' -NoNewline
Write-Host 'merged.hex' -ForegroundColor Green -NoNewline
Write-Host '（MRS/WCH-LinkUtility，基址 0x08000000 + Erase All）或 '
Write-Host '          merged.bin（python tools/probe_flash.py --merged）'
Write-Host '日常升级：把 app.bin 拖进 U 盘（或用 python tools/dfu_enter.py 进盘）'