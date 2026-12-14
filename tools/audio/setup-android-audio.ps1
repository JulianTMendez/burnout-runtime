param(
    [Parameter(Mandatory = $true)][string]$GameDir,
    [string]$Device,
    [string]$CacheDir = "$env:LOCALAPPDATA\burnout-runtime\android-audio-v1"
)
$ErrorActionPreference = 'Stop'
$runtimeRoot = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$checker = Join-Path $runtimeRoot 'target/release/bp-audio-check.exe'
if (!(Test-Path -LiteralPath $checker)) {
    throw 'Build bp-audio-check first: .\run.cmd build --release -p viewer --bin bp-audio-check'
}
& $checker --game-dir $GameDir --output $CacheDir --prepare-mobile-cache
if ($LASTEXITCODE -ne 0) { throw 'Audio cache preparation failed' }
$adbArgs = @()
if ($Device) { $adbArgs = @('-s', $Device) }
& adb @adbArgs shell mkdir -p /sdcard/BurnoutRuntime/audio-v1
if ($LASTEXITCODE -ne 0) { throw 'Cannot create phone cache directory' }
& adb @adbArgs push (Join-Path $GameDir 'SOUND') /sdcard/BurnoutRuntime/game/
if ($LASTEXITCODE -ne 0) { throw 'Sound asset transfer failed' }
& adb @adbArgs push (Join-Path $CacheDir '.') /sdcard/BurnoutRuntime/audio-v1/
if ($LASTEXITCODE -ne 0) { throw 'Audio cache transfer failed' }
Write-Host 'Retail audio data installed. Restart Burnout Runtime to load it.'
