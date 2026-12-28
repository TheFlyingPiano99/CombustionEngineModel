<# Summarise the live Vulkan --engine-baseline trace; this is not a qualification run. #>
param([Parameter(Mandatory)][string]$Path, [switch]$HistoricalDiscard, [switch]$PredictiveRoad, [switch]$LiveEntry,
      [switch]$PredictiveStand)

$ErrorActionPreference = 'Stop'
$frames = @(Get-Content -LiteralPath $Path | Where-Object { $_ -like 'baseline,*' } | ConvertFrom-Csv)
$end = if ($LiveEntry) { 32 } else { 48 }
if ($frames.Count -lt 3 -or [double]$frames[-1].wall_s -lt $end) { throw 'Incomplete baseline trace' }
# Older scripts pass explicit predictive switches. Current traces always use the same drive.
if (!$HistoricalDiscard) { $PredictiveRoad = $PredictiveStand = $true }
if ($PredictiveStand -or $frames[0].PSObject.Properties['stand_solver']) {
    foreach ($row in $frames) {
        if ($row.stand_solver -ne 'predictive') { throw "Unexpected stand solver at $($row.wall_s) s" }
    }
}
$priorReplay = 0.
if ($frames[0].PSObject.Properties['stand_replay_s']) {
    foreach ($row in $frames) {
        $replay = [double]$row.stand_replay_s
        if ([string]::IsNullOrWhiteSpace($row.stand_replay_s) -or ![double]::IsFinite($replay) -or
            $replay -lt $priorReplay -or (!$LiveEntry -and $replay -ne 0)) {
            throw "Invalid stand audio replay at $($row.wall_s) s"
        }
        $priorReplay = $replay
    }
}
if (!$LiveEntry -and $frames[0].PSObject.Properties['road_policy'] -and
    ($frames | Where-Object { $_.road_policy -ne 'protected' -or [double]$_.stand_skip_s -ne 0 -or
        [double]$_.road_skip_s -ne 0 -or [double]$_.road_rest_s -ne 0 })) {
    throw 'Skipped time or live pacing in a protected trace'
}
if ([double]$frames[-1].terrain_revision -le [double]$frames[0].terrain_revision) {
    throw 'Terrain never advanced'
}
if ($PredictiveRoad) {
    if ($HistoricalDiscard) { throw 'Predictive road tests require the current clock' }
    $cells = [int]$frames[0].road_cells
    $validTicks = @(0,20,40,80,100,200)
    if ($LiveEntry) { $validTicks += 400,500 }
    $maxTick = $validTicks[-1]
    $variable = $null -ne $frames[0].PSObject.Properties['road_scaled_us']
    $previousSteps = $previousScaled = $previousTime = $previousMax = 0L
    $priorSkip = $priorRest = $priorWall = $priorClock = $priorStandSkip = 0.
    $stall = $false
    foreach ($row in $frames) {
        $count = [long]$row.road_steps
        $scaled = [long]$row.road_scaled_steps
        $duration = [long]$row.road_scaled_us
        $newSteps = $scaled - $previousScaled
        $advanced = $duration - $previousTime
        if ($variable -and ($newSteps -lt 0 -or $newSteps -gt ($count-$previousSteps) -or
            $advanced -lt (40*$newSteps) -or $advanced -gt ($maxTick*$newSteps) -or
            [long]$row.road_tick_us -notin $validTicks -or
            [long]$row.road_max_tick_us -notin $validTicks -or
            [long]$row.road_max_tick_us -lt $previousMax -or
            [long]$row.road_max_tick_us -lt [long]$row.road_tick_us -or
            (($count -eq 0) -ne ([long]$row.road_tick_us -eq 0)))) {
            throw "Invalid road tick accounting at $($row.wall_s) s"
        }
        $rest = 0.
        if ($LiveEntry) {
            foreach ($field in 'wall_s','road_rest_s','road_skip_s','road_sim_s','road_backlog_s','stand_skip_s') {
                if ([string]::IsNullOrWhiteSpace($row.$field) -or ![double]::IsFinite([double]$row.$field)) {
                    throw "Missing or invalid $field"
                }
            }
            $rest = [double]$row.road_rest_s
            $skip = [double]$row.road_skip_s
            $clock = [double]$row.road_sim_s + [double]$row.road_backlog_s + $skip
            # The worker may advance held controls during presentation.
            # Wall time is sampled at frame entry, before those extra ticks.
            if ($row.PSObject.Properties['road_credit_s']) {
                $credit = [double]$row.road_credit_s
                if ([string]::IsNullOrWhiteSpace($row.road_credit_s) -or ![double]::IsFinite($credit) -or
                    $credit -lt 0 -or $credit -gt .100001 -or
                    $credit -gt ([double]$row.sample_wall_s - [double]$row.wall_s + .00001)) {
                    throw "Invalid presentation credit at $($row.wall_s) s"
                }
                $clock -= $credit
            }
            $elapsed = [double]$row.wall_s - $priorWall
            if ($row.road_policy -ne 'live' -or $skip -lt $priorSkip -or $rest -lt $priorRest -or
                $count -lt $previousSteps -or ($priorRest -gt 0 -and $row.driving -ne '1') -or
                [double]$row.stand_skip_s -lt $priorStandSkip -or $elapsed -lt 0 -or
                ($row.driving -eq '1' -and [Math]::Abs($clock-$priorClock-$elapsed) -gt .00001)) {
                throw "Invalid live clock at $($row.wall_s) s"
            }
            if ($row.after_stall -eq '1' -and $elapsed -ge .15 -and $skip -gt $priorSkip) { $stall=$true }
            $priorSkip,$priorRest,$priorClock,$priorWall,$priorStandSkip = $skip,$rest,$clock,[double]$row.wall_s,[double]$row.stand_skip_s
        }
        $previousSteps,$previousScaled,$previousTime,$previousMax = $count,$scaled,$duration,[long]$row.road_max_tick_us
        if ($row.road_solver -ne 'predictive' -or $cells -le 0 -or [int]$row.road_cells -ne $cells -or
            (!$LiveEntry -and [double]$row.road_skip_s -ne 0) -or
            [Math]::Abs((($count-$scaled)*20+$duration)*1e-6 + $rest - [double]$row.road_sim_s) -gt .000001) {
            throw "Unexpected truck solver, mesh or clock at $($row.wall_s) s"
        }
        foreach ($field in 'road_fuel_kg','road_mount_roll_rad','road_vertical_Ns','road_roll_Nms','road_output_J') {
            if ([string]::IsNullOrWhiteSpace($row.$field) -or ![double]::IsFinite([double]$row.$field)) {
                throw "Missing or invalid $field"
            }
        }
    }
    if ($LiveEntry) {
        $peak = ($frames | Measure-Object road_rpm -Maximum).Maximum
        $crank = $frames | Where-Object { [long]$_.road_steps -gt 0 } | Select-Object -First 1
        $caught = $frames | Where-Object { [double]$_.road_rpm -ge 500 } | Select-Object -First 1
        if (!$stall -or $priorRest -le 0 -or $peak -lt 500 -or
            !$crank -or !$caught -or [double]$crank.road_rpm -ge 500 -or
            [double]$frames[-1].road_fuel_kg -ge [double]$frames[0].road_fuel_kg) {
            throw 'Live entry did not exercise rest, start and overload'
        }
        # A fixed wall window makes runs comparable even if one truck
        # travels much further. Include overloads and stalls within it.
        $late = @($frames | Where-Object { [double]$_.wall_s -ge 12 })
        if ($late.Count -lt 2) { throw 'Insufficient driving samples' }
        $wall = [double]$late[-1].wall_s - [double]$late[0].wall_s
        if ($wall -le 0) { throw 'Empty driving window' }
        $sim = [double]$late[-1].road_sim_s - [double]$late[0].road_sim_s
        $ms = @($late | Select-Object -Skip 1 | ForEach-Object { [double]$_.frame_ms } | Sort-Object)
        [pscustomobject]@{
            Mode='LiveEntry'; Wall_s=$priorWall; RoadSim_s=$frames[-1].road_sim_s; Rest_s=$priorRest
            RoadSkipped_s=$priorSkip; StandSkipped_s=$priorStandSkip; PeakRPM=$peak
            FirstCrank_s=[double]$crank.wall_s; Reached500_s=[double]$caught.wall_s
            CrankingWall_s=[double]$caught.wall_s-[double]$crank.wall_s
            Cells=$cells; MaxTick_us=$previousMax
            LateWall_s=$wall; LateSim_s=$sim; LateRealtime=$sim/$wall
            LateFPS=$ms.Count/$wall; LateP95_ms=$ms[[Math]::Ceiling(.95*$ms.Count)-1]
            LateSkipped_s=$priorSkip-[double]$late[0].road_skip_s
            LateEngine_s=[double]$late[-1].road_busy_s-[double]$late[0].road_busy_s
            LateReplay_s=$priorReplay-[double]$late[0].stand_replay_s
            LateStand_s=[double]$late[-1].stand_sim_s-[double]$late[0].stand_sim_s
            LateUnderruns=[long]$late[-1].underruns-[long]$late[0].underruns
            PeakTraffic=($frames|Measure-Object traffic -Maximum).Maximum
            FrameP95_ms=(@($frames.frame_ms | ForEach-Object { [double]$_ } | Sort-Object))[[Math]::Ceiling(.95*$frames.Count)-1]
        }
        return
    }
    if ([double]$frames[-1].road_fuel_kg -ge [double]$frames[0].road_fuel_kg -or
        !($frames | Where-Object { [double]$_.road_output_J -gt 0 -and [double]$_.speed_m_s -gt 0 -and
            [double]$_.road_mount_roll_rad -ne 0 -and [double]$_.road_roll_Nms -ne 0 })) {
        throw 'Missing predictive fuel use, shaft work or mount reaction'
    }
}

# The 150 ms sleep happens after the first frame starting at or after 44 s.
$index = 0
while ($index -lt $frames.Count -and [double]$frames[$index].wall_s -lt 44) { ++$index }
if ($index + 1 -ge $frames.Count) { throw 'Missing stall frame' }
$after = $frames[$index + 1]
$before = $frames[$index]
$skip = 1000 * ([double]$after.road_skip_s - [double]$before.road_skip_s)
$advanced = 1000 * ([double]$after.road_sim_s - [double]$before.road_sim_s)
$deferred = 1000 * ([double]$after.road_backlog_s - [double]$before.road_backlog_s)
$elapsed = [double]$after.frame_ms
if (($after.PSObject.Properties['after_stall'] -and $after.after_stall -ne '1') -or
    $elapsed -lt 150 -or $after.driving -ne '1') {
    throw 'Missing injected driving stall'
}
if ($HistoricalDiscard) {
    if ([Math]::Abs($skip - ($elapsed - 65)) -gt .01) { throw 'Incorrect historical stall discard' }
} elseif ($skip -ne 0 -or $deferred -le 0 -or $advanced -le 0 -or
          [Math]::Abs($elapsed - $advanced - $deferred) -gt .01) {
    # Backlog includes the chassis remainder, so individual frames can
    # advance 66 ms even though the pacing budget is capped at 65 ms.
    throw 'Driving clock lost time or failed to defer the stall'
}

function Measure-EngineWindow([string]$Engine, [double]$Start, [double]$End) {
    $rows = @($frames | Where-Object { [double]$_.wall_s -ge $Start -and [double]$_.wall_s -le $End })
    if ($rows.Count -lt 3) { throw "Too few $Engine samples" }
    $first = $rows[0]
    $last = $rows[-1]
    $intervals = $rows[1..($rows.Count - 1)]
    $ms = @($intervals | ForEach-Object { [double]$_.frame_ms } | Sort-Object)
    $steps = [long]$last."${Engine}_steps" - [long]$first."${Engine}_steps"
    $busy = [double]$last."${Engine}_busy_s" - [double]$first."${Engine}_busy_s"
    $lag = $rows | ForEach-Object { [double]$_."${Engine}_backlog_s" } | Measure-Object -Maximum
    $traffic = $rows | ForEach-Object { [int]$_.traffic } | Measure-Object -Maximum
    $flow = [double]$last.airflow_s - [double]$first.airflow_s
    if ($steps -le 0 -or $busy -le 0 -or $traffic.Maximum -le 0 -or $flow -le 0 -or
        $rows.audio_open -contains '0' -or ($Engine -eq 'road' -and
        ($rows.driving -contains '0' -or !($rows | Where-Object { [double]$_.speed_m_s -gt 0 })))) {
        throw "Inactive workload in $Engine window"
    }
    $result = [ordered]@{
        Window = $Engine
        Frames = $ms.Count
        Wall_s = [double]$last.wall_s - [double]$first.wall_s
        Sim_s = [double]$last."${Engine}_sim_s" - [double]$first."${Engine}_sim_s"
        Skipped_s = [double]$last."${Engine}_skip_s" - [double]$first."${Engine}_skip_s"
        PeakLag_ms = 1000 * $lag.Maximum
        Busy_s = $busy
        MeanStep_us = 1e6 * $busy / $steps
        FrameP95_ms = $ms[[Math]::Ceiling(.95 * $ms.Count) - 1]
        FrameP99_ms = $ms[[Math]::Ceiling(.99 * $ms.Count) - 1]
        Underruns = [long]$last.underruns - [long]$first.underruns
        Airflow_s = $flow
        PeakTraffic = $traffic.Maximum
        StallFrame_ms = [double]$after.frame_ms
        StallSkipped_ms = $skip
        StallAdvanced_ms = $advanced
        StallBacklogChange_ms = $deferred
    }
    if ($PredictiveRoad) {
        $result.Solver = 'predictive'
        $result.RoadCells = $cells
        if ($variable) {
            $result.RoadPeakTick_us = ($rows | Measure-Object -Property road_tick_us -Maximum).Maximum
            $result.RoadScaled_s = ([long]$last.road_scaled_us - [long]$first.road_scaled_us)*1e-6
            $result.RoadSteps = [long]$last.road_steps - [long]$first.road_steps
        }
        $result.RoadFuelUsed_kg = [double]$first.road_fuel_kg - [double]$last.road_fuel_kg
        $result.RoadOutput_J = [double]$last.road_output_J - [double]$first.road_output_J
        $result.RoadVertical_Ns = [double]$last.road_vertical_Ns - [double]$first.road_vertical_Ns
        $result.RoadRoll_Nms = [double]$last.road_roll_Nms - [double]$first.road_roll_Nms
    }
    [pscustomobject]$result
}

Measure-EngineWindow stand 8 19
Measure-EngineWindow road 26 41
