# Read observations only after both simulations have finished.
param(
    [string]$Nominal = 'build/bench-run.tsv',
    [string]$Recorded = 'build/observations.tsv',
    [string]$Report = 'build/naca-comparison.tsv',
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
    [switch]$Driving
)
$ErrorActionPreference = 'Stop'
Set-StrictMode -Version Latest
& (Join-Path $PSScriptRoot 'Test-EngineCandidate.ps1') -Original:$Original -Revised:$Revised -Performance:$Performance -Batch:$Batch -Precision:$Precision -Adaptive:$Adaptive -Mesh:$Mesh -Scaling:$Scaling -Interactive:$Interactive -Road:$Road -Tick:$Tick -Single:$Single -Worker:$Worker -Latency:$Latency -Stalls:$Stalls -Live:$Live -Pacing:$Pacing -Gpu:$Gpu -Driving:$Driving
$commands = @(Import-Csv -LiteralPath $Nominal -Delimiter "`t")
$actual = @(Import-Csv -LiteralPath $Recorded -Delimiter "`t")
$observations = @(Import-Csv -LiteralPath (Join-Path $PSScriptRoot 'data/naca-e7e02.tsv') -Delimiter "`t")
if ($commands.Count -ne 70 -or $actual.Count -ne 6 -or $observations.Count -ne 2) {
    throw 'Incomplete bench replay'
}
function Get-CycleMean($Rows, [string]$Field) {
    $value = 0.0
    foreach ($r in $Rows) {
        $x = [double]$r.$Field
        if (![double]::IsFinite($x)) { throw "Nonfinite $Field" }
        $value += $x
    }
    return $value / $Rows.Count
}
function Get-MeasurementWindow($Rows, [int]$Flow, [int]$Speed, [double]$Boost, [double]$Temperature) {
    $window = @($Rows | Where-Object { [int]$_.gpm -eq $Flow -and [int]$_.cycle -gt 32 })
    if ($window.Count -ne 3) { throw "Missing $Flow gal/min window" }
    for ($i = 0; $i -lt 3; ++$i) {
        $r = $window[$i]
        if ([int]$r.cycle -ne 33+$i -or [int]$r.stable -lt $i+1 -or $r.controlled -ne '1' -or
            ($Speed -and [int]$r.rpm -ne $Speed) -or (!$Speed -and $r.window -ne 'measure') -or
            $r.throttle -ne $window[0].throttle -or $r.charge_coolant_K -ne $window[0].charge_coolant_K -or
            !([Math]::Abs([double]$r.residual_J) -lt 1e-6) -or
            !([Math]::Abs([double]$r.manifold_kPa / $Boost - 1) -le 0.01) -or
            !([Math]::Abs([double]$r.manifold_K - $Temperature) -le 1)) {
            throw "Incompatible or unstable $Flow gal/min measurement window"
        }
    }
    return $window
}
function Get-DifferenceRow($Quantity,$Unit,$Location,$Estimate,$Reference,$Limit,$Allowance,$Use,$Source) {
    $difference = $percent = $screen = $absoluteLimit = 'NA'
    if ($null -ne $Reference) {
        $difference = $Estimate - $Reference
        $percent = 100*$difference/[Math]::Abs($Reference)
        $absoluteLimit = $Limit*[Math]::Abs($Reference)
        $screen = if ([Math]::Abs($difference) -le $absoluteLimit) { 'inside' } else { 'outside' }
    }
    [pscustomobject]@{
        flow_US_gpm=$obs.gpm; rpm=$obs.rpm; unverified_inputs=$cycles[0].unverified
        quantity=$Quantity; unit=$Unit; location=$Location; prediction=$Estimate
        reference=if ($null -eq $Reference) { 'NA' } else { $Reference }
        measurement_uncertainty='NA'; graph_allowance=$Allowance; difference=$difference
        error_percent=$percent; absolute_limit=$absoluteLimit; screen=$screen; use=$Use
        simulation_window='cycles 33-35'; reference_window='duration unknown'
        validation='unqualified'; source=$Source
    }
}
$bhp = .74569987158227
$btuPerMinute = 1055.05585262/60000
$table = 'NACA RM E7E02 table I'
$plot = 'NACA RM E7E02 figure 20 (approximate)'
$reportRows = foreach ($flow in 189,151) {
    $matchesForFlow = @($observations | Where-Object { [int]$_.gpm -eq $flow })
    if ($matchesForFlow.Count -ne 1) { throw 'Duplicate or missing observation' }
    $obs = $matchesForFlow[0]
    $target = [double]$obs.manifold_inHg*3.386389
    $temperature = ([double]$obs.manifold_F-32)*5/9+273.15
    $initial = @(Get-MeasurementWindow $commands $flow 0 (46*3.386389) ((138-32)*5/9+273.15))
    $cycles = @(Get-MeasurementWindow $actual $flow $obs.rpm $target $temperature)
    $allowance = [double]$obs.graph_allowance_Btu_min*$btuPerMinute
    $fuel = Get-CycleMean $cycles fuel_kg_h
    $air = Get-CycleMean $cycles air_kg_h
    if (!($air -gt 0 -and $fuel -gt 0)) { throw 'Invalid inlet mass flows' }
    Get-DifferenceRow 'manifold pressure' 'kPa absolute' 'intake plenum proxy' (Get-CycleMean $cycles manifold_kPa) $target .01 NA 'control' $table
    Get-DifferenceRow 'peak pressure' 'kPa absolute' 'cylinder 1' (Get-CycleMean $cycles peak_kPa) $null 0 NA 'unavailable' $table
    Get-DifferenceRow 'fuel rate' 'kg/h' 'carburetor' $fuel $null 0 NA 'unavailable' $table
    Get-DifferenceRow 'fuel/air' 'kg/kg' 'metered fuel / net inlet air' ($fuel/$air) ([double]$obs.fuel_air) .03 NA 'diagnostic' $table
    Get-DifferenceRow 'power' 'kW' 'crank brake' (Get-CycleMean $cycles brake_kW) ([double]$obs.power_bhp*$bhp) .03 NA 'diagnostic' $table
    Get-DifferenceRow 'heat rate' 'kW' 'engine coolant' (Get-CycleMean $cycles water_kW) ([double]$obs.coolant_Btu_min*$btuPerMinute) .06 $allowance 'diagnostic' $plot
    Get-DifferenceRow 'heat rate' 'kW' 'oil' (Get-CycleMean $cycles oil_kW) ([double]$obs.oil_Btu_min*$btuPerMinute) .06 $allowance 'diagnostic' $plot
    Get-DifferenceRow 'heat rate' 'kW' 'charge cooler' (Get-CycleMean $cycles charge_kW) ([double]$obs.charge_Btu_min*$btuPerMinute) .06 $allowance 'diagnostic' $plot
    Write-Host "Flow $flow US gal/min, nominal brake power $([Math]::Round((Get-CycleMean $initial brake_kW),3)) kW"
}
$reportRows | Export-Csv -LiteralPath $Report -NoTypeInformation -Delimiter "`t" -UseQuotes AsNeeded -Encoding utf8NoBOM
