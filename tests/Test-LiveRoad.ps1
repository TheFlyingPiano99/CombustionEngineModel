# Check all cold installations in a hidden Vulkan window.
param([string]$Build = "$PSScriptRoot/../build/Release", [switch]$World, [switch]$Recovery)
$ErrorActionPreference = 'Stop'
$app = Join-Path $Build 'CombustionEngineModel.exe'
if ($env:OS -eq 'Windows_NT') {
    $memory = @(& $app --check-memory-limit)
    if ($LASTEXITCODE -ne 0 -or !($memory -match '^process_limit_bytes,6000000000,committed_bytes,\d+$')) {
        throw 'Missing 6 GB process memory limit'
    }
}
$output = @(& $app --check-road-host)
$rows = @($output | Where-Object { $_ -like 'road_host,*' })
if ($LASTEXITCODE -ne 0 -or $rows.Count -ne 1 -or $rows[0].Split(',')[1] -ne 'predictive') {
    throw 'Unexpected cold T4 solver'
}
$stands = @($output | Where-Object { $_ -like 'stand_host,*' } |
    ConvertFrom-Csv -Header host,drawing,solver,cylinders)
if ($stands.Count -ne 14 -or ($stands.drawing | Sort-Object -Unique).Count -ne 14) {
    throw 'Expected exactly 14 distinct workshop installations'
}
foreach ($stand in $stands) {
    if ($stand.solver -ne 'predictive') { throw "Unexpected solver for $($stand.drawing)" }
}
$rows[0] | Write-Host
& (Join-Path $Build 'engine_scene_tests.exe') "$PSScriptRoot/../engines" --predictive-road | Out-Host
if ($LASTEXITCODE -ne 0) { throw 'Driving, towing or recovery failed' }
$measure = Join-Path $PSScriptRoot 'Measure-EngineBaseline.ps1'
if ($Recovery) {
    $path = Join-Path $Build '../truck-recovery.csv'
    $log = Join-Path $Build '../truck-recovery.err'
    & $app --engine-road-recover > $path 2> $log
    if ($LASTEXITCODE -ne 0 -or @(Select-String -Path $log -SimpleMatch '[T4] Vulkan renderer restored').Count -ne 1) {
        throw 'Missing renderer recovery during cranking'
    }
    $gpu = @(Get-Content $log | Where-Object { $_.StartsWith('[render] Vulkan adapter ') })
    if ($gpu.Count -ne 2 -or $gpu[0] -ne $gpu[1]) {
        throw 'Renderer recovery must retain the dedicated GPU'
    }
    & $measure -Path $path -PredictiveRoad -LiveEntry | Tee-Object -Variable restored | Out-Host
    $restored | Export-Csv (Join-Path $Build '../truck-recovery-summary.csv')
}
if (!$World) { return }
$entry = Join-Path $Build '../truck-entry.csv'
& $app --engine-road-live > $entry
if ($LASTEXITCODE -ne 0) { throw 'Truck entry failed' }
& $measure -Path $entry -PredictiveRoad -LiveEntry | Tee-Object -Variable live | Out-Host
$live | Export-Csv (Join-Path $Build '../truck-entry-summary.csv')
$path = Join-Path $Build '../live-road.csv'
& $app --engine-road-predictive > $path
if ($LASTEXITCODE -ne 0) { throw 'Rendered road smoke test failed' }
& $measure -Path $path -PredictiveRoad
# An otherwise valid report must fail if even one frame used the wrong engine.
$trace = Get-Content -LiteralPath $path
$indices = @(for ($i=0; $i -lt $trace.Count; ++$i) {
    if ($trace[$i] -like 'baseline,*,predictive,*') { $i }
})
$index = $indices[[int]($indices.Count/2)]
# The road column precedes the stand column. Change only the road solver.
$trace[$index] = ([regex]',predictive,').Replace($trace[$index],',legacy,',1)
$mixed = Join-Path $Build '../live-road-mixed.csv'
$trace | Set-Content -LiteralPath $mixed
try {
    & $measure -Path $mixed -PredictiveRoad | Out-Null
    throw 'Mixed solver trace accepted'
} catch {
    if ($_.Exception.Message -notlike 'Unexpected truck solver*') { throw }
}
Write-Host 'Mixed solver trace rejected'
