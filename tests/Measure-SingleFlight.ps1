# Analyze completed exchanges within a wall-clock window, including any
# backlog inherited from warm-up. Never extrapolate unfinished work.
param([Parameter(Mandatory)][string[]]$Path, [switch]$Long, [string]$StallPath)
$ErrorActionPreference = 'Stop'
$start = if ($Long) { 30 } else { 0 }
$end = if ($Long) { 150 } else { 20 }
$stageLength = if ($Long) { 2500 } else { 900 }
function Get-FlightPercentile([double[]]$Sorted, [double]$Fraction) {
    $Sorted[[Math]::Ceiling($Fraction*$Sorted.Count)-1]
}
function Assert-FlightNumber($Row, [string[]]$Fields) {
    foreach ($key in $Fields) {
        if ([string]::IsNullOrWhiteSpace($Row.$key) -or ![double]::IsFinite([double]$Row.$key)) {
            throw "Missing or invalid $key at $($Row.wall_s)"
        }
    }
}
$fixture = $null
$events = [Collections.Generic.List[object]]::new()
foreach ($file in $Path) {
    $raw = Get-Content -LiteralPath $file
    $world = @($raw -like 'single_world,*')
    if ($world.Count -ne 1 -or $world[0] -notmatch '^single_world,([1-9]\d*),([1-9]\d*),([0-9]+)$') {
        throw 'Missing local terrain fixture'
    }
    if ($fixture -and $fixture -cne $world[0]) { throw 'Local terrain inputs differ between runs' }
    $fixture=$world[0]
    $grid = @($raw -like 'single_air,*')
    if ($grid.Count -ne 1 -or $grid[0] -notmatch '^single_air,([1-9]\d*),([1-9]\d*),([1-9]\d*),([1-9]\d*),([1-9]\d*)$') {
        throw 'Missing wake grid dimensions'
    }
    $target=[long]$Matches[1]
    $actual=[long]$Matches[2]*[long]$Matches[3]*[long]$Matches[4]
    $lanes=[int]$Matches[5]
    $frames = @($raw -like 'single_frame,*' | ConvertFrom-Csv)
    $steps = @($raw -like 'single_step,*' | ConvertFrom-Csv)
    if ($frames.Count -lt 3 -or [double]$frames[-1].wall_s -lt $end -or !$steps.Count) {
        throw 'Incomplete single-engine trace'
    }
    $audio = @($raw -like 'single_audio,*')
    if ($audio.Count -ne 1 -or $audio[0] -notmatch '^single_audio,([1-9]\d*),([1-9]\d*),([1-9]\d*)$') {
        throw 'Missing exhaust queue counters'
    }
    $submitted=[long]$Matches[1]
    $rendered=[long]$Matches[2]
    $peakQueue=[int]$Matches[3]
    $worker=@($raw -like 'single_worker,*')
    if ($worker.Count -ne 1 -or $worker[0] -notmatch '^single_worker,([01]),([01])$' -or
        [int]$Matches[2] -gt [int]$Matches[1]) { throw 'Invalid worker scheduling trace' }
    $requested=[bool][int]$Matches[1]
    $promoted=[bool][int]$Matches[2]
    # One last batch may have been submitted before its deadline was missed.
    if ($submitted -ne $rendered -or $peakQueue -gt 32 -or
        ($submitted-[long]$steps[-1].samples) -notin 0,49,50,51) {
        throw 'Invalid exhaust queue accounting'
    }
    $priorWall = $priorShown = $priorAir = $priorPresents = $priorUnderruns = $priorSkipped = 0
    foreach ($f in $frames) {
        Assert-FlightNumber $f wall_s,frame_ms,presents,airflow_s,traffic,terrain,audio,underruns,shown_s,air_skipped_s
        if ([double]$f.wall_s -le $priorWall -or [Math]::Abs(([double]$f.wall_s-$priorWall)*1000-[double]$f.frame_ms) -gt .001 -or
            [double]$f.shown_s -lt $priorShown -or [double]$f.shown_s -gt [double]$f.wall_s -or
            [double]$f.airflow_s -lt $priorAir -or [int]$f.presents -lt $priorPresents -or
            [double]$f.air_skipped_s -lt $priorSkipped -or
            [long]$f.underruns -lt $priorUnderruns -or [int]$f.audio -notin 0,1) {
            throw "Invalid frame clock at $($f.wall_s)"
        }
        $priorWall=[double]$f.wall_s
        $priorShown=[double]$f.shown_s
        $priorAir=[double]$f.airflow_s
        $priorSkipped=[double]$f.air_skipped_s
        $priorPresents=[int]$f.presents
        $priorUnderruns=[long]$f.underruns
    }
    $priorWall = $priorReplay = $sim = $warm = $warmReplay = $peakLag = $missed = 0
    $atMinimum = $scaled = $fullCost = $full = $minimumCost = 0
    $replayCount = $replayCost = $freshCount = $freshCost = 0
    $stages = [Collections.Generic.HashSet[int]]::new()
    $recovery = [Collections.Generic.List[double]]::new()
    $changes = $unsettled = $changeAt = $earlyPeak = 0
    $solveSum = $audioSum = $blockedSum = $blockedCount = $cpuSum = $cycleSum = 0
    $maxSolve = $maxWait = $maxGap = $maxSnapshot = $maxLateRelease = $previousSnapshot = 0
    $peakCoarseSolve = $peakCoarseCycles = $longSolves = $peakCoarseAt = 0
    $coarseCycles=[Collections.Generic.List[long]]::new()
    $tracePeak=0
    foreach ($s in $steps) {
        Assert-FlightNumber $s wall_s,sim_ms,cost_us,altitude_m,inflow_m_s,pitch_rad,rpm,fuel_mg,work_J,thrust_Ns,propeller_Nms,cells,tick_us,steps,replay_us,samples
        $stage = [int][Math]::Floor($sim/$stageLength)%3
        $reset = ($sim%$stageLength) -eq 0
        $sim+=2
        $lag=1000*[double]$s.wall_s-$sim
        $reused=[double]$s.replay_us-$priorReplay
        if ([int]$s.sim_ms -ne $sim -or [double]$s.wall_s -le $priorWall -or [double]$s.wall_s -gt $end -or
            $lag -lt -.001 -or [double]$s.cost_us -le 0 -or [double]$s.cost_us -gt (([double]$s.wall_s-$priorWall)*1e6+.01) -or
            [int]$s.altitude_m -ne 1000*$stage -or [int]$s.inflow_m_s -ne 20+10*$stage -or
            [double]$s.rpm -le 0 -or [double]$s.fuel_mg -lt 0 -or
            [int]$s.cells -notin 48,60,72,96,120,144,168,180 -or [int]$s.tick_us -notin 20,40,60,80,100,120,140,160,180,200 -or
            [int]$s.steps -gt 100 -or [int]$s.steps*[int]$s.tick_us -lt 2000 -or
            ($reset -and ([int]$s.tick_us -ne 20 -or [int]$s.cells -ne 180 -or $reused -ne 0)) -or
            $reused -lt 0 -or $reused -gt 2000.001 -or ([long]$s.samples-$sim*25) -notin 0,1) {
            throw "Invalid time, load or resolution at $sim ms"
        }
        Assert-FlightNumber $s start_s,solve_us,audio_us,blocked_us,snapshot_us,solve_cycles,solve_cpu_ns,queue_depth
        $solve=[double]$s.solve_us
        $audioCost=[double]$s.audio_us
        $blocked=[double]$s.blocked_us
        $snapshot=[double]$s.snapshot_us
        $cycles=[long]$s.solve_cycles
        $cpu=[long]$s.solve_cpu_ns
        $depth=[int]$s.queue_depth
        $gap=([double]$s.start_s-$priorWall)*1e6
        $lateRelease=1e6*([double]$s.wall_s-[Math]::Max($sim/1000.,[double]$s.start_s+[double]$s.cost_us/1e6))
        # Snapshot publication follows release, so it belongs in the
        # gap before the next start. The CPU clock can tick in large jumps.
        if ($solve -le 0 -or $blocked -lt 0 -or $blocked -gt $audioCost -or $snapshot -lt 0 -or
            $solve+$audioCost -gt [double]$s.cost_us+.01 -or $cycles -lt 0 -or $cpu -lt 0 -or
            $depth -lt 1 -or $depth -gt $peakQueue -or $gap+.01 -lt $previousSnapshot -or $lateRelease -lt -.01) {
            throw "Inconsistent worker timing at $sim ms"
        }
        $tracePeak=[Math]::Max([int]$tracePeak,$depth)
        $priorSnapshot=$previousSnapshot
        $previousSnapshot=$snapshot
        $priorWall=[double]$s.wall_s
        $priorReplay=[double]$s.replay_us
        if ($priorWall -le $start) { $warm=$sim; $warmReplay=$priorReplay; continue }
        $solveSum+=$solve
        $audioSum+=$audioCost
        $blockedSum+=$blocked
        $cpuSum+=$cpu
        $cycleSum+=$cycles
        if ($blocked -gt 0) { ++$blockedCount }
        $maxSolve=[Math]::Max([double]$maxSolve,$solve)
        $maxWait=[Math]::Max([double]$maxWait,$blocked)
        $maxSnapshot=[Math]::Max([double]$maxSnapshot,$priorSnapshot)
        $maxGap=[Math]::Max([double]$maxGap,$gap)
        $maxLateRelease=[Math]::Max([double]$maxLateRelease,$lateRelease)
        if ([int]$s.cells -eq 48 -and $reused -eq 0) {
            $coarseCycles.Add($cycles)
            if ($solve -gt 4000) { ++$longSolves }
            if ($solve -gt $peakCoarseSolve) {
                $peakCoarseSolve=$solve
                $peakCoarseCycles=$cycles
                $peakCoarseAt=$sim
            }
        }
        if ($StallPath -and ([double]$s.cost_us -gt 4000 -or $gap -gt 2000 -or $lateRelease -gt 2000 -or $blocked -gt 1000)) {
            $events.Add([pscustomobject]@{
                File=Split-Path -Leaf $file
                Sim_ms=$sim
                Wall_s=$priorWall
                Lag_ms=$lag
                Change=$reset
                Cells=$s.cells
                Steps=$s.steps
                Replay_us=$reused
                Gap_us=$gap
                PriorSnapshot_us=$priorSnapshot
                Cost_us=$s.cost_us
                Solve_us=$solve
                SolveCycles=$cycles
                AudioSubmit_us=$audioCost
                Blocked_us=$blocked
                QueueDepth=$depth
                LateRelease_us=$lateRelease
            })
        }
        # Include the time spent on the change itself. Keep missed
        # recoveries visible when a later change or the window ends.
        if ($reset -and $sim -gt 2) {
            if ($changeAt) { ++$unsettled }
            ++$changes
            $changeAt=$sim-2
        }
        if ($sim -gt $stageLength -and (($sim-2)%$stageLength) -lt 100) {
            $earlyPeak=[Math]::Max([double]$earlyPeak,$lag)
        }
        if ($changeAt -and $lag -le 2) {
            $recovery.Add($priorWall*1000-$changeAt)
            $changeAt=0
        }
        $null=$stages.Add($stage)
        if ([int]$s.cells -eq 48) {
            ++$atMinimum
            $minimumCost+=[double]$s.cost_us
            # Compare whole intervals only. Replay transitions count toward
            # total cost and time, but belong to neither group below.
            if ($reused -ge 1999.999) { ++$replayCount; $replayCost+=[double]$s.cost_us }
            if ($reused -eq 0) { ++$freshCount; $freshCost+=[double]$s.cost_us }
        }
        if ([int]$s.cells -eq 180 -and [int]$s.tick_us -eq 20) { ++$full; $fullCost+=[double]$s.cost_us }
        if ([int]$s.tick_us -gt 20) { ++$scaled }
        $peakLag=[Math]::Max([double]$peakLag,$lag)
        if ([double]$s.cost_us -gt 2000) { ++$missed }
    }
    $fWindow = @($frames | Where-Object { [double]$_.wall_s -gt $start -and [double]$_.wall_s -le $end })
    $window = @($steps | Where-Object { [double]$_.wall_s -gt $start })
    if ($window.Count -eq 0 -or $fWindow.Count -lt 2) { throw 'No timed workload' }
    $cost = [double[]]$window.cost_us
    $frameTimes = [double[]]$fWindow.frame_ms
    [array]::Sort($cost)
    [array]::Sort($frameTimes)
    if ($changeAt) { ++$unsettled }
    if ($tracePeak -ne $peakQueue -and $submitted -eq [long]$steps[-1].samples) {
        throw 'Exhaust queue peak differs from completed submissions'
    }
    $coarseCycles.Sort()
    $recovery.Sort()
    $first=$fWindow[0]
    $last=$fWindow[-1]
    $active = [int]$last.presents -gt [int]$first.presents -and [double]$last.airflow_s -gt [double]$first.airflow_s -and
        [double]$last.shown_s -gt [double]$first.shown_s -and [int]$last.terrain -gt 0 -and
        ($fWindow | Measure-Object audio -Minimum).Minimum -eq 1 -and ($fWindow | Measure-Object traffic -Maximum).Maximum -gt 0
    $lagStart=$start*1000-$warm
    $lagEnd=$end*1000-$sim
    $pitch=$window | Measure-Object pitch_rad -Minimum -Maximum
    $varied=$stages.Count -eq 3 -and $pitch.Maximum -gt $pitch.Minimum
    [pscustomobject]@{
        File = Split-Path -Leaf $file
        Terrain = $fixture.Split(',')[3]
        ActiveWorld = $active
        AllStages = $varied
        Wall_s = $end-$start
        Sim_s = ($sim-$warm)/1000
        StartLag_ms = $lagStart
        EndLag_ms = $lagEnd
        PeakLag_ms = [Math]::Max($peakLag,[double]$lagEnd)
        InputChanges = $changes
        First100msPeakLag_ms = $earlyPeak
        UnrecoveredChanges = $unsettled
        MedianRecovery_ms = if ($recovery.Count) { Get-FlightPercentile $recovery.ToArray() .5 }
        P95Recovery_ms = if ($recovery.Count) { Get-FlightPercentile $recovery.ToArray() .95 }
        Skipped_ms = 0
        Intervals = $window.Count
        PhysicsSteps = ($window | Measure-Object steps -Sum).Sum
        Busy_s = ($cost | Measure-Object -Sum).Sum/1e6
        PriorityRequested = $requested
        PriorityApplied = $promoted
        SolveWall_s = $solveSum/1e6
        SolveCPU_s = if ($cpuSum) { $cpuSum/1e9 }
        SolveCycles = if ($cycleSum) { $cycleSum }
        MaxSolve_ms = $maxSolve/1000
        FreshMinimumOver4ms = $longSolves
        FreshMinimumMax_ms = $peakCoarseSolve/1000
        FreshMinimumMaxAt_ms = $peakCoarseAt
        FreshMinimumMaxCostCycles = $peakCoarseCycles
        FreshMinimumMedianCycles = if ($coarseCycles.Count) { $coarseCycles[[int][Math]::Floor(($coarseCycles.Count-1)/2)] }
        Submit_ms = $audioSum/1000
        FullQueueWaits = $blockedCount
        FullQueueWait_ms = $blockedSum/1000
        MaxQueueWait_ms = $maxWait/1000
        MaxStartGap_ms = $maxGap/1000
        MaxSnapshot_ms = $maxSnapshot/1000
        MaxLateRelease_ms = $maxLateRelease/1000
        OverBudget = $missed
        Mean_ms = ($cost | Measure-Object -Average).Average/1000
        P95_ms = (Get-FlightPercentile $cost .95)/1000
        P99_ms = (Get-FlightPercentile $cost .99)/1000
        FrameP95_ms = Get-FlightPercentile $frameTimes .95
        FrameP99_ms = Get-FlightPercentile $frameTimes .99
        Presents = [int]$last.presents-[int]$first.presents
        PeakTraffic = ($fWindow | Measure-Object traffic -Maximum).Maximum
        TerrainRevision = $last.terrain
        Airflow_s = [double]$last.airflow_s-[double]$first.airflow_s
        OriginalAirTarget = $target
        AirCells = $actual
        AirLanes = $lanes
        AirflowSkipped_s = $priorSkipped
        Underruns = [long]$last.underruns-[long]$first.underruns
        RenderedSamples = $rendered
        PeakQueuedIntervals = $peakQueue
        MinCells = ($window | Measure-Object cells -Minimum).Minimum
        MaxTick_us = ($window | Measure-Object tick_us -Maximum).Maximum
        Scaled_s = $scaled*.002
        AtMinimum_s = $atMinimum*.002
        AtMinimumMean_ms = if ($atMinimum) { $minimumCost/$atMinimum/1000 }
        MinimumFreshIntervals = $freshCount
        MinimumFreshMean_ms = if ($freshCount) { $freshCost/$freshCount/1000 }
        MinimumReplayIntervals = $replayCount
        MinimumReplayMean_ms = if ($replayCount) { $replayCost/$replayCount/1000 }
        FullMean_ms = if ($full) { $fullCost/$full/1000 }
        Replay_s = ($priorReplay-$warmReplay)/1e6
        Fuel_g = ($window | Measure-Object fuel_mg -Sum).Sum/1000
        Work_J = ($window | Measure-Object work_J -Sum).Sum
        Thrust_Ns = ($window | Measure-Object thrust_Ns -Sum).Sum
        Propeller_Nms = ($window | Measure-Object propeller_Nms -Sum).Sum
        WithinTime = $Long -and $active -and $varied -and $priorSkipped -eq 0 -and $lagEnd -le 2 -and [Math]::Abs($lagEnd-$lagStart) -le 2
    }
}
if ($StallPath) { $events | Export-Csv -LiteralPath $StallPath -NoTypeInformation }
