# PowerShell 7. Compare like histories. Report drift without treating this short
# timing experiment as a validation or accuracy threshold.
param(
    [string]$DoubleTrace = 'build/engine-batch-trace.csv',
    [string]$FloatTrace = 'build/engine-batch-float-trace.csv',
    [string]$ScalarFloatTrace = 'build/engine-scalar-float-trace.csv',
    [string]$DoubleRig,
    [string]$FloatRig,
    [switch]$Hold
)
$ErrorActionPreference = 'Stop'
Set-StrictMode -Version Latest
if ((Get-FileHash -LiteralPath $FloatTrace).Hash -ne (Get-FileHash -LiteralPath $ScalarFloatTrace).Hash) {
    throw 'Batched float diverged from scalar float'
}
function Measure-Drift($D, $F, $Field, $Mode, $Engine) {
    $maximum = $relative = $left = $right = 0.0
    for ($i=0; $i -lt $D.Count; ++$i) {
        $frame = if ($Engine) { $i+1 } else { $i }
        if ($D[$i].frame -ne "$frame" -or $F[$i].frame -ne "$frame") { throw 'Misaligned frame' }
        foreach ($s in $D[$i].$Field,$F[$i].$Field) {
            if ([string]::IsNullOrWhiteSpace($s) -or ![double]::IsFinite([double]$s)) { throw "Invalid $Field" }
        }
        $x = [double]$D[$i].$Field
        $y = [double]$F[$i].$Field
        $maximum = [Math]::Max($maximum,[Math]::Abs($x-$y))
        if ($Mode -eq 'instant') {
            if ($x -le 0) { throw "Invalid reference $Field" }
            $relative = [Math]::Max($relative,[Math]::Abs($y/$x-1))
        }
        if ($Mode -eq 'sum') { $left += $x; $right += $y }
        else { $left = $x; $right = $y }
    }
    [pscustomobject]@{
        engine = $Engine; field = $Field; mode = $Mode
        double_value = $left; float_value = $right; max_sample_abs = $maximum
        max_sample_pct = if ($Mode -eq 'instant') { 100*$relative } else { 'NA' }
        delta_pct = if ($left) { 100*($right-$left)/[Math]::Abs($left) } else { 'NA' }
    }
}
$d = @(Import-Csv -LiteralPath $DoubleTrace)
$f = @(Import-Csv -LiteralPath $FloatTrace)
$length = if ($Hold) { 500 } else { 36 }
if ($d.Count -ne $length -or $f.Count -ne $length) { throw 'Incomplete single-engine history' }
foreach ($field in 'rpm','pressure_Pa') { Measure-Drift $d $f $field instant 0 }
foreach ($field in 'fuel_kg','burned_kg','wall_J') { Measure-Drift $d $f $field cumulative 0 }
foreach ($field in 'propeller_Nms','work_J') { Measure-Drift $d $f $field sum 0 }
if (!$DoubleRig -and !$FloatRig) { return }
function Read-Rig([string]$Path) {
    & (Join-Path $PSScriptRoot 'Measure-FlightRig.ps1') -Path $Path | Out-Null
    Get-Content -LiteralPath $Path | Where-Object { $_ -match '^(rig,frame,|flight_load_rig,)' } | ConvertFrom-Csv
}
$doubleRows = @(Read-Rig $DoubleRig)
$floatRows = @(Read-Rig $FloatRig)
foreach ($id in 1..4) {
    $d = @($doubleRows | Where-Object engine -eq $id)
    $f = @($floatRows | Where-Object engine -eq $id)
    for ($i=0; $i -lt 36; ++$i) {
        foreach ($field in 'time_ms','altitude_m','pressure_kPa','inflow_m_s','throttle','ignition') {
            if ($d[$i].$field -ne $f[$i].$field) { throw "Unmatched rig input $field" }
        }
    }
    Measure-Drift $d $f rpm instant $id
    foreach ($field in 'propeller_Nms','thrust_Ns','absorbed_J','metered_mg') {
        Measure-Drift $d $f $field sum $id
    }
}
