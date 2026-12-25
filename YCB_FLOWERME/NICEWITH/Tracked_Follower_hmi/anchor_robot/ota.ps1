param(
    [ValidateSet('Build', 'Ota', 'OtaFlash')]
    [string]$Action = 'Build',
    [string]$Address
)
$ErrorActionPreference = 'Stop'
$project = $PSScriptRoot
$secrets = Join-Path (Split-Path $project -Parent) 'ota_password'
$configPath = Join-Path $secrets 'anchor.json'
$headerPath = Join-Path $secrets 'anchor_config.h'
$python = Join-Path $env:USERPROFILE '.platformio\penv\Scripts\python.exe'
$pio = Join-Path $env:USERPROFILE '.platformio\penv\Scripts\pio.exe'

if (-not (Test-Path -LiteralPath $configPath)) { throw 'Anchor OTA configuration is missing.' }
$config = Get-Content -LiteralPath $configPath -Raw | ConvertFrom-Json
if (-not $config.ota_password -or -not $config.wifi_ssid) { throw 'Invalid Anchor OTA configuration.' }
$md5 = [System.Security.Cryptography.MD5]::Create()
try {
    $hash = -join ($md5.ComputeHash([System.Text.Encoding]::UTF8.GetBytes($config.ota_password)) |
        ForEach-Object { $_.ToString('x2') })
} finally { $md5.Dispose() }
$ssidLiteral = ConvertTo-Json ([string]$config.wifi_ssid) -Compress
$wifiLiteral = ConvertTo-Json ([string]$config.wifi_password) -Compress
$header = "#pragma once`n#define ANCHOR_WIFI_SSID $ssidLiteral`n#define ANCHOR_WIFI_PASSWORD $wifiLiteral`n#define ANCHOR_OTA_PASSWORD_HASH `"$hash`"`n"
[System.IO.File]::WriteAllText($headerPath, $header)

if ($Action -ne 'OtaFlash') {
    $ErrorActionPreference = 'Continue'
    & $pio run --project-dir $project
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}
if ($Action -in @('Ota', 'OtaFlash')) {
    if (-not $Address) { throw "$Action requires -Address <Anchor IPv4 address>." }
    $client = Join-Path $env:USERPROFILE '.platformio\packages\framework-arduinoespressif32\tools\espota.py'
    $firmware = 'C:\espbld\anchor_robot\esp32-uwb-anchor\firmware.bin'
    if (-not (Test-Path -LiteralPath $firmware)) { throw 'Anchor firmware not found.' }
    $ErrorActionPreference = 'Continue'
    & $python $client -i $Address -p 3232 -a $config.ota_password -f $firmware
    exit $LASTEXITCODE
}
