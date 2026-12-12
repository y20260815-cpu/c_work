param(
    [string]$IdfPath = $env:IDF_PATH,
    [string]$BuildDir = 'C:\espbld\tracked_follower_hmi\c6_espnow_relay'
)

$ErrorActionPreference = 'Stop'
$controllerRoot = Split-Path -Parent $PSScriptRoot
$relaySource = Join-Path $controllerRoot 'main\espnow\c6_relay\ez_espnow_relay.c'
$slaveRoot = Join-Path $controllerRoot 'managed_components\espressif__esp_hosted\slave'
$managedSource = Join-Path $slaveRoot 'main\ez_espnow_relay.c'
$builtImage = Join-Path $BuildDir 'network_adapter.bin'
$embeddedImage = Join-Path $controllerRoot 'main\espnow\c6_espnow_relay.bin'

if (-not (Test-Path -LiteralPath $relaySource)) { throw "Missing relay source: $relaySource" }
if (-not (Test-Path -LiteralPath $slaveRoot)) { throw "Run idf.py reconfigure for the P4 project first: $slaveRoot" }
if (-not $IdfPath) { throw 'Set IDF_PATH or pass -IdfPath.' }

$exportScript = Join-Path $IdfPath 'export.bat'
if (-not (Test-Path -LiteralPath $exportScript)) { throw "Missing ESP-IDF export.bat: $exportScript" }

Copy-Item -LiteralPath $relaySource -Destination $managedSource -Force
Push-Location $slaveRoot
try {
    $savedErrorActionPreference = $ErrorActionPreference
    $ErrorActionPreference = 'Continue'
    cmd /c "call `"$exportScript`" && idf.py -B `"$BuildDir`" build"
    $ErrorActionPreference = $savedErrorActionPreference
    if ($LASTEXITCODE -ne 0) { throw "C6 build failed with exit code $LASTEXITCODE" }
} finally {
    $ErrorActionPreference = 'Stop'
    Pop-Location
}

if (-not (Test-Path -LiteralPath $builtImage)) { throw "Missing built image: $builtImage" }
Copy-Item -LiteralPath $builtImage -Destination $embeddedImage -Force
Write-Host "Updated $embeddedImage"
