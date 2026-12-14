$ErrorActionPreference = 'Stop'
$destination = Join-Path $PSScriptRoot 'vgmstream'
$archive = Join-Path $env:TEMP 'bp-vgmstream-r2117-win64.zip'
Invoke-WebRequest 'https://github.com/vgmstream/vgmstream/releases/download/r2117/vgmstream-win64.zip' -OutFile $archive
if ((Get-FileHash -LiteralPath $archive -Algorithm SHA256).Hash -ne '6C4A8A3813864FEFED081BBD337DBC0AD93BF88E0B92F5DB98D7AB258B22DC6C') {
    throw 'The decoder archive does not match the pinned release checksum.'
}
New-Item -ItemType Directory -Force -Path $destination | Out-Null
Expand-Archive -LiteralPath $archive -DestinationPath $destination -Force
Write-Output "Retail EA decoder installed in $destination; licenses are in COPYING."
