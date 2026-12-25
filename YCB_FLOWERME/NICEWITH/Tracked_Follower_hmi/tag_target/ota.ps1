param(
    [ValidateSet('Init', 'Build', 'Usb', 'Ota', 'OtaFlash')]
    [string]$Action = 'Build',
    [string]$Ssid,
    [string]$WifiPassword,
    [string]$Address,
    [string]$Port = 'COM14'
)
$ErrorActionPreference = 'Stop'
$project = $PSScriptRoot
$secrets = Join-Path (Split-Path $project -Parent) 'ota_password'
$python = Join-Path $env:USERPROFILE '.platformio\penv\Scripts\python.exe'
$pio = Join-Path $env:USERPROFILE '.platformio\penv\Scripts\pio.exe'

if ($Action -eq 'Init') {
    if (-not $Ssid) { throw 'Init requires -Ssid (2.4 GHz channel 1, open network).' }
    [void][System.IO.Directory]::CreateDirectory($secrets)
    $rng = [System.Security.Cryptography.RandomNumberGenerator]::Create()
    try {
        foreach ($device in @('tag', 'anchor')) {
            $path = Join-Path $secrets ($device + '.json')
            if (Test-Path -LiteralPath $path) { continue }
            $bytes = New-Object byte[] 24
            $rng.GetBytes($bytes)
            $password = [Convert]::ToBase64String($bytes)
            $json = @{ ota_password = $password; wifi_ssid = $Ssid; wifi_password = $WifiPassword } | ConvertTo-Json
            [System.IO.File]::WriteAllText($path, $json)
        }
    } finally { $rng.Dispose() }
    Write-Output 'Separate tag/anchor credentials prepared; existing keys were not replaced.'
}

$configPath = Join-Path $secrets 'tag.json'
if (-not (Test-Path -LiteralPath $configPath)) {
    throw 'Run .\ota.ps1 -Action Init -Ssid <network> first.'
}
$config = Get-Content -LiteralPath $configPath -Raw | ConvertFrom-Json
if (-not $config.ota_password -or -not $config.wifi_ssid) { throw 'Invalid tag OTA configuration.' }
if ($Ssid -and $Action -ne 'Init') {
    $config.wifi_ssid = $Ssid
    if ($PSBoundParameters.ContainsKey('WifiPassword')) {
        $config.wifi_password = $WifiPassword
    }
    [System.IO.File]::WriteAllText($configPath, ($config | ConvertTo-Json))
    Write-Output 'TAG Wi-Fi SSID updated; OTA password preserved.'
}
$md5 = [System.Security.Cryptography.MD5]::Create()
try {
    $hash = -join ($md5.ComputeHash([System.Text.Encoding]::UTF8.GetBytes($config.ota_password)) |
        ForEach-Object { $_.ToString('x2') })
} finally { $md5.Dispose() }
$ssidLiteral = ConvertTo-Json ([string]$config.wifi_ssid) -Compress
$wifiLiteral = ConvertTo-Json ([string]$config.wifi_password) -Compress
$header = "#pragma once`n#define TAG_WIFI_SSID $ssidLiteral`n#define TAG_WIFI_PASSWORD $wifiLiteral`n#define TAG_OTA_PASSWORD_HASH `"$hash`"`n"
[System.IO.File]::WriteAllText((Join-Path $secrets 'tag_config.h'), $header)
if ($Action -eq 'Init') { exit 0 }

if ($Action -eq 'Usb') {
    $ErrorActionPreference = 'Continue'
    & $pio run --project-dir $project --target upload --upload-port $Port
    exit $LASTEXITCODE
}
if ($Action -ne 'OtaFlash') {
    $ErrorActionPreference = 'Continue'
    & $pio run --project-dir $project
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}
$ErrorActionPreference = 'Stop'
if ($Action -in @('Ota', 'OtaFlash')) {
    if (-not $Address) { throw "$Action requires -Address <TAG IPv4 address>." }
    $client = Join-Path $env:USERPROFILE '.platformio\packages\framework-arduinoespressif32\tools\espota.py'
    $firmware = 'C:\espbld\tag_target\esp32-uwb-tag\firmware.bin'
    if (-not (Test-Path -LiteralPath $firmware)) { throw 'TAG firmware not found.' }
    $ErrorActionPreference = 'Continue'
    & $python $client -i $Address -p 3232 -a $config.ota_password -f $firmware
    exit $LASTEXITCODE
}
