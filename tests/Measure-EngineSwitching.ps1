# Analyze existing timing traces. Run the corresponding workload validator first.
param([Parameter(Mandatory)][string[]]$Path)
$ErrorActionPreference = 'Stop'
foreach ($file in $Path) {
    $source = Split-Path $file -Leaf
    $trace = @(Get-Content -LiteralPath $file | Where-Object { $_ -like 'baseline,*' -or $_ -like 'single_step,*' })
    if ($trace.Count -lt 3) { throw "Missing trace in $file" }
    $rows = @($trace | ConvertFrom-Csv)
    if ($trace[0].StartsWith('baseline,')) {
        # The newest tick in a frame cannot rule out shorter ticks earlier
        # in that frame. Use the accumulated duration of all scaled steps.
        $late = @($rows | Where-Object { [double]$_.wall_s -ge 12 })
        if ($late.Count -lt 2 -or [double]$late[-1].wall_s -lt 32 -or
            ($rows | Where-Object { $_.road_policy -ne 'live' -or $_.road_solver -ne 'predictive' })) {
            throw "Expected a complete live predictive road trace in $file"
        }
        $first = $late[0]
        $last = $late[-1]
        $ticks = [long]$last.road_steps - [long]$first.road_steps
        $scaled = [long]$last.road_scaled_steps - [long]$first.road_scaled_steps
        $duration = [long]$last.road_scaled_us - [long]$first.road_scaled_us
        $peak = [int]$last.road_max_tick_us
        if ($ticks -le 0 -or $peak -le 0 -or $scaled -lt 0 -or $scaled -gt $ticks -or
            $duration -gt $scaled*$peak) { throw "Invalid engine counters in $file" }
        [pscustomobject]@{
            File=$source
            Cells=($rows.road_cells | Sort-Object -Unique) -join '/'
            Ticks=$ticks
            BaseTicks=$ticks-$scaled
            Peak_us=$peak
            AllAtPeak=($ticks -eq $scaled -and $duration -eq $ticks*$peak)
            Busy_s=[double]$last.road_busy_s-[double]$first.road_busy_s
        }
        continue
    }

    # Group whole 2 ms solves. A group includes the physics performed
    # during the exchange, so it only bounds the cost of switching itself.
    if (!$rows[0].PSObject.Properties['solve_us'] -or [double]$rows[-1].wall_s -lt 149.99) {
        throw "Expected a long instrumented single V12 trace in $file"
    }
    $prior = $null
    $bins = [ordered]@{}
    foreach ($row in $rows) {
        if ([double]$row.wall_s -gt 150) { break }
        if ([double]$row.wall_s -gt 30) {
            if (!$prior) { throw "Missing V12 warm-up in $file" }
            $used = [double]$row.replay_us - [double]$prior.replay_us
            $cost = [double]$row.solve_us
            if ($used -lt 0 -or $used -gt 2000.001 -or $cost -le 0 -or ![double]::IsFinite($cost)) {
                throw "Invalid V12 interval in $file"
            }
            $group = if ($row.cells -ne $prior.cells) { 'Mesh change' }
                elseif ($row.tick_us -ne $prior.tick_us) { 'Tick change' }
                elseif (($used -gt 0) -ne $wasReplaying -or ($used -gt 0 -and $used -lt 1999.999)) { 'Replay boundary' }
                elseif ($used -gt 0) { 'Replay' }
                else { 'Fresh' }
            if (!$bins.Contains($group)) { $bins[$group] = [Collections.Generic.List[double]]::new() }
            $bins[$group].Add($cost)
        }
        $wasReplaying = $null -ne $prior -and [double]$row.replay_us -gt [double]$prior.replay_us
        $prior = $row
    }
    foreach ($group in $bins.Keys) {
        $summary = $bins[$group] | Measure-Object -Sum -Average -Maximum
        [pscustomobject]@{
            File=$source
            Group=$group
            Exchanges=$summary.Count
            Total_s=$summary.Sum/1e6
            Mean_us=$summary.Average
            Max_us=$summary.Maximum
        }
    }
}
