param(
    [string]$Port = "COM8",
    [string]$ArduinoCli = "arduino-cli",
    [string]$Esptool = ""
)

$ErrorActionPreference = "Stop"

$SKETCH = $PSScriptRoot
$BOOT_FIXED = Join-Path $SKETCH "xmc_bootloader_fix\bootloader_xmc_207018.bin"
$BUILD_DIR = Join-Path $env:LOCALAPPDATA "arduino\build_brake_v2"
$FQBN = "esp32:esp32:esp32s3:FlashMode=dio,FlashSize=16M,PartitionScheme=app3M_fat9M_16MB,PSRAM=opi,CDCOnBoot=default,USBMode=hwcdc"

if (-not (Test-Path $BOOT_FIXED)) {
    throw "Patched bootloader not found: $BOOT_FIXED"
}

# Auto-locate esptool and boot_app0.bin from Arduino15 if not explicitly passed
$espPkgRoot = Join-Path $env:LOCALAPPDATA "Arduino15\packages\esp32"
if (-not $Esptool) {
    $foundEsptool = Get-ChildItem -Path "$espPkgRoot\tools\esptool_py" -Filter "esptool.exe" -Recurse -ErrorAction SilentlyContinue | Select-Object -First 1
    if ($foundEsptool) { $Esptool = $foundEsptool.FullName } else { $Esptool = "esptool.py" }
}
$foundBootApp0 = Get-ChildItem -Path "$espPkgRoot\hardware\esp32" -Filter "boot_app0.bin" -Recurse -ErrorAction SilentlyContinue | Select-Object -First 1
if (-not $foundBootApp0) {
    throw "boot_app0.bin not found under $espPkgRoot. Please install esp32 Arduino core first."
}
$BOOT_APP0 = $foundBootApp0.FullName

Write-Host "[1/2] Compiling BrakeBenchFirmware (USE_V2_BOARD_HW=1, FlashMode=dio)..."
& $ArduinoCli compile --fqbn $FQBN --build-path $BUILD_DIR $SKETCH
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

$PART_BIN = Join-Path $BUILD_DIR "BrakeBenchFirmware.ino.partitions.bin"
$APP_BIN  = Join-Path $BUILD_DIR "BrakeBenchFirmware.ino.bin"

Write-Host "[2/2] Flashing to $Port with XMC 0x207018 patched bootloader..."
& $Esptool --chip esp32s3 --port $Port --baud 921600 --before default-reset --after hard-reset write-flash -z --flash-mode dio --flash-freq 80m --flash-size 16MB `
    0x0 $BOOT_FIXED `
    0x8000 $PART_BIN `
    0xe000 $BOOT_APP0 `
    0x10000 $APP_BIN
exit $LASTEXITCODE
