param(
    [Parameter(Mandatory = $true)]
    [string]$ElfPath,
    [string]$Objcopy = 'arm-none-eabi-objcopy'
)

$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path -Parent $PSScriptRoot
$elf = Get-Item -LiteralPath $ElfPath
if ($elf.PSIsContainer -or $elf.Extension -ne '.elf') {
    throw "Expected an ELF file: $ElfPath"
}
$converter = Get-Command -Name $Objcopy -CommandType Application -ErrorAction Stop
$buildDate = $elf.LastWriteTime.ToString('yyyyMMdd')
$outputPath = Join-Path $elf.DirectoryName ('YDRIVER_' + $buildDate + '.bin')
$temporaryPath = $outputPath + '.' + [guid]::NewGuid().ToString('N') + '.tmp'
try {
    & $converter.Source '-O' 'binary' $elf.FullName $temporaryPath
    if ($LASTEXITCODE -ne 0) {
        throw "objcopy failed with exit code $LASTEXITCODE."
    }
    if (-not (Test-Path -LiteralPath $temporaryPath -PathType Leaf)) {
        throw 'objcopy did not create the binary file.'
    }
    if ((Get-Item -LiteralPath $temporaryPath).Length -eq 0) {
        throw 'objcopy created an empty binary file.'
    }
    Move-Item -LiteralPath $temporaryPath -Destination $outputPath -Force
    Write-Host "Firmware binary: $outputPath"
}
finally {
    if (Test-Path -LiteralPath $temporaryPath) {
        Remove-Item -LiteralPath $temporaryPath -Force
    }
}
