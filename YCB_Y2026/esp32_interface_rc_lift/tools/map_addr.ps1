Param(
    [Parameter(ValueFromRemainingArguments=$true)]
    [string[]]$Addrs
)

$elf = ".pio/build/esp32dev/firmware.elf"
if(-not (Test-Path $elf)){
    Write-Error "ELF not found: $elf"
    Exit 1
}

$addrTool = "xtensa-esp32-elf-addr2line"
# fallback locations
$alt1 = Join-Path $env:USERPROFILE ".platformio\packages\toolchain-xtensa\bin\xtensa-esp32-elf-addr2line"
$alt2 = Join-Path $PSScriptRoot "..\.platformio\packages\toolchain-xtensa\bin\xtensa-esp32-elf-addr2line"

if(-not (Get-Command $addrTool -ErrorAction SilentlyContinue)){
    if(Test-Path $alt1){
        $addrTool = $alt1
    } elseif(Test-Path $alt2){
        $addrTool = $alt2
    } else {
        Write-Error "addr2line not found. Run this in PlatformIO terminal or install the Xtensa toolchain."
        Exit 1
    }
}

if(-not $Addrs -or $Addrs.Count -eq 0){
    Write-Host "Usage: .\tools\map_addr.ps1 0x400d1234 0x400d4567"
    Exit 0
}

# Run addr2line with pretty options
& $addrTool -pfiaC -e $elf @Addrs
