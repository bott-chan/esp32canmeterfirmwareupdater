$ErrorActionPreference = "Stop"

$RepoRoot = Split-Path -Parent $PSScriptRoot
$FirmwareDir = Join-Path $PSScriptRoot "firmware"
$CommonDir = Join-Path $FirmwareDir "common"

New-Item -ItemType Directory -Force -Path $CommonDir | Out-Null

$BootApp0 = Join-Path $env:USERPROFILE ".platformio\packages\framework-arduinoespressif32\tools\partitions\boot_app0.bin"

$Files = @(
    @{
        Src = Join-Path $RepoRoot "CANmeterforGRCopen\ESP32CANmeter\.pio\build\waveshare_esp32s3_43b\bootloader.bin"
        Dst = Join-Path $CommonDir "bootloader.bin"
    },
    @{
        Src = Join-Path $RepoRoot "CANmeterforGRCopen\ESP32CANmeter\.pio\build\waveshare_esp32s3_43b\partitions.bin"
        Dst = Join-Path $CommonDir "partitions.bin"
    },
    @{
        Src = $BootApp0
        Dst = Join-Path $CommonDir "boot_app0.bin"
    },
    @{
        Src = Join-Path $RepoRoot "CANmeterforGRCopen\ESP32CANmeter\.pio\build\waveshare_esp32s3_43b\firmware.bin"
        Dst = Join-Path $FirmwareDir "grcopen_waveshare43b.bin"
    },
    @{
        Src = Join-Path $RepoRoot "CANmeterforRX8\ESP32CANmeter\.pio\build\waveshare_esp32s3_43b\firmware.bin"
        Dst = Join-Path $FirmwareDir "rx8_waveshare43b.bin"
    },
    @{
        Src = Join-Path $RepoRoot "CANmeterTemplate\ESP32CANmeter\.pio\build\waveshare_esp32s3_43b\firmware.bin"
        Dst = Join-Path $FirmwareDir "template_waveshare43b.bin"
    }
)

Write-Host "=== Syncing built ESP32-S3 binaries to docs/firmware/ ===" -ForegroundColor Cyan

foreach ($Item in $Files) {
    if (-not (Test-Path $Item.Src)) {
        throw "Source binary not found: $($Item.Src)`nPlease run 'pio run' first."
    }
    Copy-Item -Path $Item.Src -Destination $Item.Dst -Force
    $Info = Get-Item $Item.Dst
    $Hash = (Get-FileHash -Path $Item.Dst -Algorithm SHA256).Hash.Substring(0, 16)
    $Rel = $Item.Dst.Replace($RepoRoot + "\", "")
    Write-Host ("  [OK] {0,-44} {1,9:N0} bytes  SHA256:{2}..." -f $Rel, $Info.Length, $Hash)
}

Write-Host ""
Write-Host "Next steps to publish the update to Web Flasher:" -ForegroundColor Yellow
Write-Host "  1. Update version in docs/manifest_*.json and docs/index.html if needed"
Write-Host "  2. git add docs/firmware docs/manifest_*.json docs/index.html"
Write-Host "  3. git commit -m `"Update firmware binaries`""
Write-Host "  4. git push"
