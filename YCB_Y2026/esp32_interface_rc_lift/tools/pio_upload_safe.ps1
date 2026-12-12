param(
    [string]$EnvName = "esp32dev-ota"
)

$ErrorActionPreference = "Stop"
Set-Location -Path $PSScriptRoot\..

Write-Host "[safe-upload] workspace: $((Get-Location).Path)"
Write-Host "[safe-upload] env: $EnvName"

# 1) 남아있는 이전 PlatformIO run 프로세스 정리 (경합 방지)
Get-CimInstance Win32_Process |
    Where-Object {
        $_.CommandLine -match "platformio\.exe\s+run" -or
        $_.CommandLine -match "penv\\Scripts\\platformio\.exe\s+run"
    } |
    ForEach-Object {
        try {
            Stop-Process -Id $_.ProcessId -Force -ErrorAction Stop
            Write-Host "[safe-upload] killed stale process: $($_.ProcessId)"
        } catch {
            # 이미 종료된 경우 무시
        }
    }

# 2) 이전 실패 잔재 .a 정리 (ar.exe rename 충돌 방지)
$buildPath = Join-Path ".pio\build" $EnvName
if (Test-Path $buildPath) {
    Get-ChildItem -Path $buildPath -Filter "*.a" -Recurse -ErrorAction SilentlyContinue |
        Remove-Item -Force -ErrorAction SilentlyContinue
    Write-Host "[safe-upload] removed stale .a files under $buildPath"
}

# 3) 업로드 실행 (병렬도 1 고정)
$pio = Join-Path $env:USERPROFILE ".platformio\penv\Scripts\platformio.exe"
if (-not (Test-Path $pio)) {
    throw "platformio.exe not found at $pio"
}

& $pio run -e $EnvName -j 1 -t upload
exit $LASTEXITCODE
