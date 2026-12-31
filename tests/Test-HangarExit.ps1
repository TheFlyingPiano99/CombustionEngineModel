<#
.SYNOPSIS
Flies through both hangar exits twice with the truck stopped and audio enabled.
.DESCRIPTION
The first turn uses startup geometry. The second needs streamed terrain from
the local cache or a working terrain connection. Allow 48 seconds after the
first frame. The default uses a hidden Vulkan window. Keep the application
focused during a visible run. Logs go to hangar-exit.csv and hangar-exit.err
in the parent of the executable directory. Use -FullDetail to keep the
configured scenery ranges at 100 percent throughout the route. The flight
starts at local noon on 20 March 2026.
.EXAMPLE
./tests/Test-HangarExit.ps1 -Visible
.EXAMPLE
./tests/Test-HangarExit.ps1 -Build ./build/stable/Release -Validate -FullDetail
#>
param([string]$Build = "$PSScriptRoot/../build/Release", [switch]$Visible, [switch]$Validate, [switch]$FullDetail,
      [switch]$RequireTraffic)
$ErrorActionPreference = 'Stop'
$app = Join-Path $Build 'CombustionEngineModel.exe'
$frames = Join-Path $Build '../hangar-exit.csv'
$log = Join-Path $Build '../hangar-exit.err'
$options = @('--engine-baseline', '--benchmark-audio', '--debug-fps')
if ($Visible) { $options += '--visible-benchmark' }
$previous = $env:ENGINE_TEST_HANGAR_EXIT
$layers = $env:VK_INSTANCE_LAYERS
$checks = $env:VK_LAYER_ENABLES
try {
    $env:ENGINE_TEST_HANGAR_EXIT = if ($FullDetail) { 'full' } else { '1' }
    if ($Validate) {
        $env:VK_INSTANCE_LAYERS = 'VK_LAYER_KHRONOS_validation'
        $env:VK_LAYER_ENABLES = 'VK_VALIDATION_FEATURE_ENABLE_SYNCHRONIZATION_VALIDATION_EXT'
    }
    & $app @options > $frames 2> $log
    if ($LASTEXITCODE -ne 0) { throw "Hangar flight failed. See $log and $frames" }
} finally {
    $env:ENGINE_TEST_HANGAR_EXIT = $previous
    $env:VK_INSTANCE_LAYERS = $layers
    $env:VK_LAYER_ENABLES = $checks
}
if (Select-String -Quiet -Path $frames,$log -Pattern 'Validation Error|VUID-|ErrorDeviceLost|SYNC-HAZARD|^Error:') {
    throw "Graphics failure during the flight. See $log and $frames"
}
if ($Visible -and !(Select-String -Quiet -Path $log -Pattern '^\[display\].*fullscreen=1 visible=1 .*rebuild=0')) {
    throw 'The benchmark did not start in visible fullscreen mode'
}
if ($FullDetail -and (Select-String -Path $log -Pattern '^\[exit\] frame ' | Where-Object { $_.Line -notmatch ' quality 1\.0000$' })) {
    throw 'Missing or reduced scenery detail during the full-detail run'
}
$turns = @(Select-String -Path $frames -Pattern '^baseline,\d' | ForEach-Object {
    $row = $_.Line.Split(',')
    $t = [double]$row[1]
    if ($row[20] -ne '1' -or $row[21] -ne '0') { throw "Audio closed or starved at $t seconds" }
    if (($t -ge 5.4 -and $t -le 6) -or ($t -ge 27.4 -and $t -le 28)) {
        [pscustomobject]@{ Time = $t; Traffic = [int]$row[18]; Terrain = [long]$row[19] }
    }
})
if (!($turns | Where-Object { $_.Time -le 6 -and $_.Terrain -eq 1 -and $_.Traffic -eq 0 })) {
    throw 'Missed the first turn with startup terrain and no traffic'
}
if (!($turns | Where-Object { $_.Time -ge 27.4 -and $_.Terrain -gt 1 })) {
    throw 'Missed the second turn with streamed terrain. Check the local terrain cache.'
}
if ($RequireTraffic -and !($turns | Where-Object { $_.Time -ge 27.4 -and $_.Terrain -gt 1 -and $_.Traffic -gt 0 })) {
    throw 'The second turn had no traffic on streamed terrain.'
}
$crossings = @(Select-String -Path $log -Pattern '^\[exit\] frame (\d+) time ([\d.]+) x ([-\d.]+)' |
    ForEach-Object {
        $fields = $_.Matches[0].Groups
        [pscustomobject]@{ Frame = [long]$fields[1].Value; Time = [double]$fields[2].Value; X = [double]$fields[3].Value }
    })
foreach ($start in 0,22) {
    $lap = @($crossings | Where-Object { $_.Time -ge $start -and $_.Time -lt ($start+22) })
    if (!($lap | Where-Object { $_.X -lt -40 }) -or !($lap | Where-Object { $_.X -gt 30 })) {
        throw "Did not verify both exits on the lap starting at $start seconds"
    }
}
$crossings | Select-Object -Last 1
Select-String -Path $log -Pattern '^\[gpu-memory\]' | Select-Object -Last 1 | ForEach-Object { $_.Line }
