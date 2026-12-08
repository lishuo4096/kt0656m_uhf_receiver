$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
New-Item -ItemType Directory -Force (Join-Path $root 'dist') | Out-Null
gcc -std=c11 -O2 -Wall -Wextra -Werror -municode -mwindows `
    (Join-Path $root 'host\rssi_monitor.c') `
    -o (Join-Path $root 'dist\UHF_MIC_RSSI_Monitor.exe') `
    -lgdi32 -lcomctl32 -lcomdlg32 -ladvapi32 -lm
Write-Host "Built: $(Join-Path $root 'dist\UHF_MIC_RSSI_Monitor.exe')"
