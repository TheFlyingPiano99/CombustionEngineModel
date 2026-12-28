<# Check a rendered --engine-flight-rig trace. This is a coupling test. #>
param([Parameter(Mandatory)][string]$Path, [string]$Reference, [switch]$Cruise, [string]$FullFloat)
$ErrorActionPreference = 'Stop'
$rows = @(Get-Content -LiteralPath $Path | Where-Object { $_ -match '^(rig,frame,|flight_load_rig,)' } | ConvertFrom-Csv)
$steady = if ($Cruise) { 1250 } else { 12 }
$frames = $steady+24
$drawing=[xml](Get-Content -Raw -LiteralPath (Join-Path $PSScriptRoot '../engines/v12.xml'))
$rate=[double]$drawing.SelectSingleNode('//propeller/pitchControl').actuatorRate_rad_s
if ($rate -le 0 -or $rate*.024 -ge .04) { throw 'Expected a rate-limited manual pitch ramp' }
$previousPitch = [double[]]::new(4)
if ($rows.Count -ne 4*$frames) { throw "Expected $frames frames of four engines" }
if ($FullFloat) {
    # Validate the reference independently, including its fuel cutoff and propeller response.
    & $PSCommandPath -Path $FullFloat -Cruise:$Cruise | Out-Null
    $full = @(Get-Content -LiteralPath $FullFloat | Where-Object { $_ -match '^(rig,frame,|flight_load_rig,)' } | ConvertFrom-Csv)
    if ($null -ne $full[0].replayed_us -or $null -eq $rows[0].replayed_us) { throw 'Expected adaptive and full runs' }
}
if ($Reference) {
    $prior = @(Get-Content -LiteralPath $Reference | Where-Object { $_ -match '^(rig,frame,|flight_load_rig,)' } | ConvertFrom-Csv)
    if ($prior.Count -ne $rows.Count) { throw 'Incomplete reference rig' }
    $fields = $rows[0].PSObject.Properties.Name | Where-Object { $_ -notin 'worker_us','protected_deficit_us','presents' }
    for ($i = 0; $i -lt $rows.Count; ++$i) {
        foreach ($field in $fields) {
            if ($rows[$i].$field -cne $prior[$i].$field) { throw "Changed $field on rig record $i" }
        }
    }
}
$last = 0
$misses = 0
for ($n = 0; $n -lt $frames; ++$n) {
    $stage = if ($n -lt $steady) { 0 } else { 1+[int][Math]::Floor(($n-$steady)/12) }
    $first = $rows[4*$n]
    if ([string]::IsNullOrWhiteSpace($first.protected_deficit_us) -or
        ![double]::IsFinite([double]$first.protected_deficit_us) -or [double]$first.protected_deficit_us -lt 0) {
        throw 'Invalid protected group deficit'
    }
    if ([int]$first.presents -lt $last -or [int]$first.presents -gt $n+1) { throw 'Invalid Vulkan present count' }
    $last = [int]$first.presents
    if ([double]$first.protected_deficit_us -gt 0) { ++$misses }
    for ($i = 0; $i -lt 4; ++$i) {
        $r = $rows[4*$n+$i]
        $cut = $stage -eq 2 -and $i -eq 1
        $change = $n -eq 0 -or $n -eq $steady -or $n -eq ($steady+12)
        if ($null -ne $r.tick_us -and ([int]$r.tick_us -notin 20,40,60,80,100,120,140,160,180,200 -or
            [int]$r.steps -lt (2000/[int]$r.tick_us) -or [int]$r.steps -gt 100 -or
            (($change -or $cut) -and [int]$r.tick_us -ne 20))) {
            throw "Unexpected physics tick on engine $($r.engine) at frame $n"
        }
        if ($null -ne $r.duct_cells -and ([int]$r.duct_cells -notin 48,60,72,96,120,144,168,180 -or
            (($change -or $cut) -and [int]$r.duct_cells -ne 180))) {
            throw "Unexpected duct resolution on engine $($r.engine) at frame $n"
        }
        if ($FullFloat) {
            foreach ($field in 'pressure_kPa','inflow_m_s','throttle') {
                if ($r.$field -cne $full[4*$n+$i].$field) { throw "Unmatched input $field" }
            }
        }
        # pitch_rad is the achieved actuator position. Both commands
        # exceed the possible travel during their 24 ms stages. Check
        # each exchange against the drawing, including the full run.
        # Bound rounding for the rate calculation and each float addition,
        # plus two endpoints printed to eight decimal places.
        $pitch=[double]$r.pitch_rad
        $ticks=if ($null -eq $r.steps) { 100 } else { [int]$r.steps }
        $travel=if ($stage) { $rate*.002 } else { 0 }
        $expectedPitch=$previousPitch[$i]+$travel
        $roundoff=1e-8+($ticks*$expectedPitch+5*$travel)/16777216
        if ((!$stage -and $pitch -ne 0) -or [Math]::Abs($pitch-$expectedPitch) -gt $roundoff) {
            throw "Unexpected actuator travel on engine $($r.engine) at frame $n"
        }
        $previousPitch[$i]=$pitch
        if ($null -ne $r.replayed_us) {
            $before = if ($n) { [double]$rows[4*$n+$i-4].replayed_us } else { 0 }
            $delta = [double]$r.replayed_us-$before
            if ([string]::IsNullOrWhiteSpace($r.replayed_us) -or ![double]::IsFinite($delta) -or
                $delta -lt 0 -or $delta -gt 2000.001 -or ($stage -and $delta -ne 0) -or
                [int]$r.wall_updates_1 -le 0) { throw "Invalid replay or wall timing at frame $n" }
        }
        if ($r.rig -ne 'flight_load_rig' -or [int]$r.frame -ne $n+1 -or [int]$r.engine -ne $i+1 -or
            [int]$r.time_ms -ne 2*($n+1) -or [int]$r.altitude_m -ne 1000*$stage -or
            [int]$r.presents -ne $last -or [int]$r.ignition -ne [int](!$cut) -or
            $r.protected_deficit_us -ne $first.protected_deficit_us) { throw 'Wrong rig or timeline' }
        foreach ($name in 'rpm','worker_us','propeller_Nms','thrust_Ns','absorbed_J','metered_mg','pitch_rad','inflow_m_s','pressure_kPa') {
            if ([string]::IsNullOrWhiteSpace($r.$name) -or ![double]::IsFinite([double]$r.$name)) {
                throw "Missing or non-finite $name on engine $($r.engine)"
            }
        }
        if ([double]$r.worker_us -le 0 -or [double]$r.rpm -le 0 -or ($cut -and [double]$r.metered_mg -ne 0)) {
            throw 'Invalid shaft result or fuel cutoff'
        }
    }
}
foreach ($id in 1..4) {
    $shaft = @($rows | Where-Object { [int]$_.engine -eq $id })
    $tail = $shaft[-12..-1]
    if ([double]$tail[-1].pressure_kPa -ge [double]$shaft[0].pressure_kPa -or
        [double]$tail[-1].inflow_m_s -le [double]$shaft[0].inflow_m_s -or
        $tail[-1].pitch_rad -eq $shaft[0].pitch_rad -or
        [int]$shaft[-25].presents -le 0 -or [int]$shaft[-13].presents -le [int]$shaft[-25].presents -or
        [int]$shaft[-1].presents -le [int]$shaft[-13].presents) { throw 'An air or display stage was skipped' }
    $result = [ordered]@{ Engine = $id; FramesPresented = $last; Misses = $misses }
    if ($null -ne $tail[-1].tick_us) {
        $result.MaxTick_us = ($shaft | Measure-Object -Property tick_us -Maximum).Maximum
        $result.Steps = ($shaft | Measure-Object -Property steps -Sum).Sum
        $result.ScaledFrames = @($shaft | Where-Object { [int]$_.tick_us -gt 20 }).Count
    }
    if ($null -ne $tail[-1].duct_cells) {
        $result.MinimumCells = ($shaft | Measure-Object -Property duct_cells -Minimum).Minimum
        $result.CoarseFrames = @($shaft | Where-Object { [int]$_.duct_cells -lt 180 }).Count
        $result.MinimumMeshFrames = @($shaft | Where-Object duct_cells -eq 48).Count
    }
    if ($FullFloat) {
        $baseline = @($full | Where-Object { [int]$_.engine -eq $id })
        $peak = 0.0
        $peakPitch = 0.0
        for ($i = 0; $i -lt $frames; ++$i) {
            $peak = [Math]::Max($peak,[Math]::Abs([double]$shaft[$i].rpm-[double]$baseline[$i].rpm))
            $peakPitch = [Math]::Max($peakPitch,[Math]::Abs([double]$shaft[$i].pitch_rad-[double]$baseline[$i].pitch_rad))
        }
        $result.MaxDelta_rpm = $peak
        $result.MaxDeltaPitch_rad = $peakPitch
        foreach ($name in 'propeller_Nms','thrust_Ns','absorbed_J','metered_mg') {
            $actual = ($shaft | Measure-Object -Property $name -Sum).Sum
            $expected = ($baseline | Measure-Object -Property $name -Sum).Sum
            $result["Delta_${name}_pct"] = 100*($actual-$expected)/[Math]::Abs($expected)
        }
        if ($Cruise -and [double]$shaft[-1].replayed_us -le 0) { throw "Engine $id never used replay" }
    }
    if ($null -ne $tail[-1].replayed_us) {
        foreach ($name in 'replayed_us','entries','refreshes','rejections','wall_updates_1') {
            $result[$name] = $tail[-1].$name
        }
    }
    # A zero deficit gives only an upper bound on the elapsed interval.
    if ($misses -eq $frames) {
        $times = @($shaft | ForEach-Object { 2 + [double]$_.protected_deficit_us/1000 } | Sort-Object)
        $stats = $times | Measure-Object -Average -Minimum -Maximum -Sum
        $result.GroupMean_ms = $stats.Average
        $result.GroupMin_ms = $stats.Minimum
        $result.GroupMax_ms = $stats.Maximum
        $result.GroupP95_ms = $times[[Math]::Ceiling(.95*$frames)-1]
        $result.GroupTotal_ms = $stats.Sum
    }
    foreach ($name in 'propeller_Nms','thrust_Ns','absorbed_J','metered_mg') {
        $result[$name] = ($tail | ForEach-Object { [double]$_.$name } | Measure-Object -Sum).Sum
    }
    if ($id -eq 2) {
        if ($result.absorbed_J -ge 0 -or $result.propeller_Nms -le 0 -or $result.metered_mg -ne 0) {
            throw 'Engine two failed to windmill with fuel cut'
        }
    } elseif ($result.metered_mg -le 0) { throw "Engine $id stopped metering fuel" }
    [pscustomobject]$result
}
