param([string]$ArmBin = '')

$ErrorActionPreference = 'Stop'
$compiler = 'arm-none-eabi-gcc.exe'
$objcopy = 'arm-none-eabi-objcopy.exe'
if ($ArmBin) {
    $compiler = Join-Path $ArmBin $compiler
    $objcopy = Join-Path $ArmBin $objcopy
}

Push-Location -LiteralPath $PSScriptRoot
try {
    & $compiler -mcpu=cortex-m3 -mthumb -std=gnu11 -Os -ffreestanding `
        -Wall -Wextra -Werror -ffunction-sections -fdata-sections `
        -I include/device -I include/cmsis generator.c -nostdlib -T stm32f103c8.ld `
        '-Wl,--gc-sections' -lm -lgcc -o generator.elf
    if ($LASTEXITCODE -ne 0) { throw 'Firmware compilation failed.' }
    & $objcopy -O ihex generator.elf generator.hex
    if ($LASTEXITCODE -ne 0) { throw 'HEX export failed.' }
} finally {
    Pop-Location
}
