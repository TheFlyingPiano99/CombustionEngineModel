# Fingerprint source and drawing inputs for an independent replay. Only
# -Record writes a new manifest, and it refuses to replace a frozen one.
param(
    [string]$Manifest,
    [switch]$Original,
    [switch]$Revised,
    [switch]$Performance,
    [switch]$Batch,
    [switch]$Precision,
    [switch]$Adaptive,
    [switch]$Mesh,
    [switch]$Scaling,
    [switch]$Interactive,
    [switch]$Road,
    [switch]$Tick,
    [switch]$Single,
    [switch]$Worker,
    [switch]$Latency,
    [switch]$Stalls,
    [switch]$Live,
    [switch]$Pacing,
    [switch]$Gpu,
    [switch]$Driving,
    [switch]$Record
)
$ErrorActionPreference = 'Stop'
$historical = @($Original,$Revised,$Performance,$Batch,$Precision,$Adaptive,$Mesh,$Scaling,$Interactive,$Road,$Tick,$Single,$Worker,$Latency,$Stalls,$Live,$Pacing,$Gpu,$Driving |
    Where-Object { $_.IsPresent })
if ($historical.Count -gt 1) {
    throw 'Choose only one historical candidate'
}
$root = (Get-Item -LiteralPath (Join-Path $PSScriptRoot '..')).FullName
if (!$Manifest) {
    $name = if ($Original) { 'candidate.tsv' } elseif ($Revised) { 'revised-candidate.tsv' }
            elseif ($Performance) { 'performance-candidate.tsv' } elseif ($Batch) { 'batch-candidate.tsv' }
            elseif ($Precision) { 'precision-candidate.tsv' } elseif ($Adaptive) { 'adaptive-candidate.tsv' }
            elseif ($Mesh) { 'mesh-candidate.tsv' } elseif ($Scaling) { 'scaling-candidate.tsv' }
            elseif ($Interactive) { 'interactive-candidate.tsv' } elseif ($Road) { 'road-candidate.tsv' }
            elseif ($Tick) { 'tick-candidate.tsv' } elseif ($Single) { 'single-candidate.tsv' }
            elseif ($Worker) { 'worker-candidate.tsv' }
            elseif ($Latency) { 'latency-candidate.tsv' }
            elseif ($Stalls) { 'stalls-candidate.tsv' }
            elseif ($Live) { 'live-candidate.tsv' }
            elseif ($Pacing) { 'pacing-candidate.tsv' }
            elseif ($Gpu) { 'gpu-candidate.tsv' }
            elseif ($Driving) { 'driving-candidate.tsv' }
            else { 'continuity-candidate.tsv' }
    $Manifest = Join-Path $root "docs/engines/$name"
}
$folders = 'common','editor','electrical','engine','gas','hydraulics','layout','mechanics'
if (!$historical.Count -or $Single -or $Worker -or $Latency -or $Stalls -or $Live -or $Pacing -or $Gpu -or $Driving) { $folders += 'airflow','audio','world' }
$paths = @(
    foreach ($folder in $folders) {
        Get-ChildItem -LiteralPath (Join-Path $root "src/$folder") -File -Recurse |
            Where-Object Extension -In '.hpp','.cpp','.inl' |
            ForEach-Object { [IO.Path]::GetRelativePath($root,$_.FullName).Replace('\','/') }
    }
    if (!$historical.Count -or $Live -or $Pacing -or $Gpu -or $Driving) {
        'src/render/engine_scene.hpp'
        'src/render/engine_scene.cpp'
        'src/render/truck_fleet.inl'
        'tests/Test-LiveRoad.ps1'
    }
    if (!$historical.Count -or $Stalls -or $Live -or $Pacing -or $Gpu -or $Driving) { 'tests/Test-FlightStalls.ps1' }
    'src/render/xray_colors.hpp'
    'src/workshop/view_settings.hpp'
    'src/car/catalogue.hpp'
    'src/car/frame_pacing.hpp'
    if (!$historical.Count -or $Worker -or $Latency -or $Stalls -or $Live -or $Pacing -or $Gpu -or $Driving) {
        'tests/interactive_cost.cpp'
    }
    if (!$historical.Count -or $Single -or $Worker -or $Latency -or $Stalls -or $Live -or $Pacing -or $Gpu -or $Driving) {
        'src/app/single_flight_rig.hpp'
        'src/workshop/test_stand.hpp'
        'tests/Measure-SingleFlight.ps1'
    }
    if (!$historical.Count -or $Road -or $Tick -or $Single -or $Worker -or $Latency -or $Stalls -or $Live -or $Pacing -or $Gpu -or $Driving) {
        'src/car/car.hpp'
        'src/car/car.inl'
        'src/car/predictive_drive.hpp'
        'src/render/vulkan_engine_view.hpp'
        'src/render/vulkan_engine_view.cpp'
        'tests/Measure-EngineBaseline.ps1'
        'tests/engine_scene_tests.cpp'
    }
    'src/car/manual_gear.hpp'
    'tests/engine_replay_tests.cpp'
    'tests/engine_comparison.hpp'
    'tests/naca_bench.hpp'
    'docs/engines/naca-protocol.md'
    if (!$Original) {
        'tests/naca_audit.hpp'
        'tests/naca_observations.cpp'
        'tests/duct_outlet.hpp'
    }
    if (!$Original -and !$Revised) {
        if (!$Performance -and !$Batch) {
            'src/app/main.cpp'
            'tests/Compare-EnginePrecision.ps1'
        }
        'tests/engine_cost.cpp'
        'tests/Measure-EngineCost.ps1'
        'tests/Measure-FlightRig.ps1'
        'src/app/flight_rig.hpp'
        'engines/v12.xml'
        if (Test-Path -LiteralPath (Join-Path $root 'engines/inputs/v12.xml')) { 'engines/inputs/v12.xml' }
    }
    foreach ($drawing in 'packard-v1650-7.xml','om352.xml') {
        "engines/$drawing"
        if (Test-Path -LiteralPath (Join-Path $root "engines/inputs/$drawing")) { "engines/inputs/$drawing" }
    }
)
$rows = @(
    "path`tsha256"
    foreach ($path in ($paths | Sort-Object -Culture en-US)) {
        $hash = (Get-FileHash -LiteralPath (Join-Path $root $path) -Algorithm SHA256).Hash
        "$path`t$hash"
    }
)
if ($Record) {
    $stream = [IO.File]::Open($Manifest,[IO.FileMode]::CreateNew)
    try {
        $bytes = [Text.Encoding]::UTF8.GetBytes(($rows -join "`n")+"`n")
        $stream.Write($bytes,0,$bytes.Length)
    } finally { $stream.Dispose() }
}
$delta = Compare-Object -CaseSensitive -ReferenceObject (Get-Content -LiteralPath $Manifest) -DifferenceObject $rows
if ($delta) {
    $delta | Format-Table | Out-Host
    throw 'Frozen drawing, solver or test changed. Do not reuse the previous score.'
}
"Verified $($rows.Count-1) files in $Manifest"
