param(
    [Parameter(Mandatory = $true)]
    [ValidateSet('P4', 'Tag', 'Anchor')]
    [string]$Device,
    [Parameter(Mandatory = $true)]
    [ValidateSet('Build', 'Flash')]
    [string]$Action
)

$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot

if ($Action -eq 'Flash') {
    $ports = @([System.IO.Ports.SerialPort]::GetPortNames() | Sort-Object)
    if ($ports.Count -eq 0) {
        throw 'No COM ports found. Connect the device and retry.'
    }
    Write-Host "Select the COM port for ${Device}:"
    for ($i = 0; $i -lt $ports.Count; $i++) {
        Write-Host "  $($i + 1). $($ports[$i])"
    }
    $answer = Read-Host 'Port number (leave empty to cancel)'
    if ([string]::IsNullOrWhiteSpace($answer)) {
        throw 'Flash cancelled; no port selected.'
    }
    $selection = 0
    if (-not [int]::TryParse($answer, [ref]$selection) -or $selection -lt 1 -or $selection -gt $ports.Count) {
        throw "Invalid port selection: $answer"
    }
    $port = $ports[$selection - 1]
    Write-Host "Flashing $Device on $port"
}

if ($Device -eq 'P4') {
    $idfPath = 'C:\Users\admin\esp-idf-v5.5.3'
    $export = Join-Path $idfPath 'export.ps1'
    if (-not (Test-Path -LiteralPath $export -PathType Leaf)) {
        throw "ESP-IDF export script not found: $export"
    }
    $ErrorActionPreference = 'Continue'
    try {
        . $export
    } finally {
        $ErrorActionPreference = 'Stop'
    }
    $idf = Join-Path $idfPath 'tools\idf.py'
    $buildDir = 'C:\espbld\tracked_follower_hmi\controller'
    $idfArgs = @('-B', $buildDir)
    if ($Action -eq 'Flash') {
        $idfArgs += @('-p', $port, 'flash')
    } else {
        $idfArgs += 'build'
    }
    Push-Location (Join-Path $root 'esp32p4_controller')
    try {
        $ErrorActionPreference = 'Continue'
        & python $idf @idfArgs
        $result = $LASTEXITCODE
    } finally {
        $ErrorActionPreference = 'Stop'
        Pop-Location
    }
} else {
    $pio = Join-Path $env:USERPROFILE '.platformio\penv\Scripts\pio.exe'
    if (-not (Test-Path -LiteralPath $pio -PathType Leaf)) {
        throw "PlatformIO executable not found: $pio"
    }
    $project = if ($Device -eq 'Tag') { 'tag_target' } else { 'anchor_robot' }
    $pioArgs = @('run', '--project-dir', (Join-Path $root $project))
    if ($Action -eq 'Flash') {
        $pioArgs += @('--target', 'upload', '--upload-port', $port)
    }
    $ErrorActionPreference = 'Continue'
    try {
        & $pio @pioArgs
        $result = $LASTEXITCODE
    } finally {
        $ErrorActionPreference = 'Stop'
    }
}

if ($result -ne 0) {
    throw "$Device $Action failed with exit code $result."
}
