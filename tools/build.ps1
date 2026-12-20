# Builds the firmware for one board and optionally flashes it.
#   tools/build.ps1                                   # board without display (console on the S3's USB), build/
#   tools/build.ps1 -Board crowpanel35 -Port COM9     # CrowPanel 3.5" with display, build-crowpanel35/, + flash
param(
    [ValidateSet('usb', 'crowpanel35')][string]$Board = 'usb',
    [string]$Port,
    [string]$IdfProfile = 'C:\Espressif\tools\Microsoft.v6.1.PowerShell_profile.ps1'
)
$ErrorActionPreference = 'Stop'
$root = Split-Path $PSScriptRoot -Parent

if (-not $env:IDF_PATH) { . $IdfProfile *> $null }

$idfArgs = @('-C', $root)
if ($Board -ne 'usb') {
    $dir = "$root\build-$Board"
    $idfArgs += @('-B', $dir, '-D', "SDKCONFIG=$dir\sdkconfig",
        '-D', "SDKCONFIG_DEFAULTS=$root\sdkconfig.defaults;$root\sdkconfig.defaults.$Board")
}
if ($Port) { $idfArgs += @('-p', $Port) }  # global option: before the actions
$idfArgs += 'build'
if ($Port) { $idfArgs += 'flash' }

python "$env:IDF_PATH\tools\idf.py" @idfArgs
exit $LASTEXITCODE
