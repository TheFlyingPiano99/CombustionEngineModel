# Analyze scripted timing. Only a paired native-mode display log can
# establish fullscreen operation. A muted trace cannot certify listening.
param(
    [Parameter(Mandatory)][string]$Path,
    [Parameter(Mandatory)][ValidateSet('road','stand')][string]$Workload,
    [ValidateSet('unknown','clean','clicks')][string]$Listening='unknown',
    [string]$DisplayLog
)
$ErrorActionPreference='Stop'
Set-StrictMode -Version Latest
$raw=Get-Content -LiteralPath $Path
$display='Unverified'
$streamDropout=$false
$soundEnabled=$false
$vehicleReplay=$null
if ($DisplayLog) {
    $log=Get-Content -LiteralPath $DisplayLog
    $soundEnabled=@($log -match '^\[benchmark-audio\] muted=0 ').Count -eq 1
    $streamDropout=[bool]($log -match '\[audio\].*waveOut stream, [1-9]\d* underruns')
    if ($log -match '^\[pcm\].* clipped=[1-9]\d*') { $streamDropout=$true }
    $records=@($log | Where-Object {$_ -like '[[]display]*'})
    if ($records.Count -ne 1 -or $log -match 'DeviceLost|Benchmark interrupted') {
        $display='Interrupted'
    } elseif ($records[0] -match 'fullscreen=1 visible=1 size=1920x1080 rebuild=0$') {
        $display='Fullscreen'
    } elseif ($records[0] -match 'fullscreen=0 visible=0') {
        $display='Hidden'
    } else {
        $display='Unexpected mode'
    }
    if ($Workload -eq 'road' -and $display -eq 'Fullscreen') {
        # A healthy device can still be playing an empty vehicle channel.
        # This is a whole-run check, just like underruns reported at close.
        $stats=@($log -match '^\[vehicle-audio\]')
        if ($stats.Count -ne 1 -or $stats[0] -notmatch '^\[vehicle-audio\] 24000 Hz \| fresh ([1-9]\d*) \| bridged (\d+) \| overwritten 0 \| unfilled 0$') {
            $streamDropout=$true
        } else {
            $vehicleReplay=[double]$Matches[2]/24000
        }
    }
}
$physics=@($raw | Where-Object {$_ -like 'baseline,*'} | ConvertFrom-Csv)
$frames=@($raw | Where-Object {$_ -like 'live,*'} | ConvertFrom-Csv)
if (!$physics.Count -or $physics.Count -ne $frames.Count) {throw 'Missing or unmatched render and physics samples'}
$sim=$Workload+'_sim_s'
$skip=$Workload+'_skip_s'
$lag=$Workload+'_backlog_s'
$tolerance=if($Workload -eq 'road'){.002}else{.020}
function Read-Metric($Row,[string]$Field) {
    $value=0.0
    if (![double]::TryParse($Row.$Field,[Globalization.NumberStyles]::Float,
            [Globalization.CultureInfo]::InvariantCulture,[ref]$value) -or
            [double]::IsInfinity($value) -or [double]::IsNaN($value)) {
        throw "Missing or non-finite $Field"
    }
    return $value
}
$last=-1.0
$index=0
$prior=-1
$previousSteps=0
$previousReplay=0.
foreach($end in 150,270,390) {
    $times=[Collections.Generic.List[double]]::new()
    $queueTimes=[Collections.Generic.List[double]]::new()
    $inputTimes=[Collections.Generic.List[double]]::new()
    $queue=[double]::PositiveInfinity
    $dispatch=0.0
    $misses=0
    $invalid=$streamDropout
    $minScale=1.1
    $maxTick=0
    $maxStandTick=0
    $first=$prior
    while($index -lt $frames.Count -and $last -lt $end) {
        $f=$frames[$index]
        $p=$physics[$index]
        $wall=Read-Metric $f wall_s
        if($wall -le $last -or $wall -ne (Read-Metric $p sample_wall_s)) {throw 'Time mismatch'}
        $last=$wall
        # A fixed 400 us interval is the declared V12 test profile.
        # Check the solver and its own counters even during warm-up.
        $steps=Read-Metric $p stand_steps
        $replay=Read-Metric $p stand_replay_s
        if ($p.stand_solver -ne 'predictive' -or $steps -lt $previousSteps -or
            ($steps -gt 0 -and (Read-Metric $f stand_tick_us) -ne 400) -or
            (Read-Metric $f stand_changes) -ne 0 -or (Read-Metric $f stand_scaled_steps) -ne 0 -or
            [Math]::Abs((Read-Metric $p stand_sim_s)-$steps*.0004) -gt .000001 -or
            $replay -lt $previousReplay) {
            throw "Unexpected stand solver, step or clock at $wall s"
        }
        $previousSteps=$steps
        $previousReplay=$replay
        if ($first -lt 0 -and $wall -ge 30) {$first=$index}
        if ($first -ge 0 -and $index -gt $first) {
            $interval=1000*($wall-[double]$frames[$index-1].wall_s)
            $times.Add($interval)
            if ($interval -gt 1000/60) {++$misses}
            $low=Read-Metric $f min_queue_ms
            if($low -ge 0) {$queue=[Math]::Min($queue,$low)}
            $inputTimes.Add((Read-Metric $f input_dispatch_ms))
            $queueTimes.Add((Read-Metric $f queue_ms))
            $dispatch=[Math]::Max($dispatch,$inputTimes[$inputTimes.Count-1])
            $minScale=[Math]::Min($minScale,(Read-Metric $f detail))
            $maxTick=[Math]::Max([double]$maxTick,(Read-Metric $p road_tick_us))
            $standTick=Read-Metric $f stand_tick_us
            $maxStandTick=[Math]::Max([double]$maxStandTick,$standTick)
            if ((Read-Metric $f frame_id) -ne 1+[double]$frames[$index-1].frame_id -or
                (Read-Metric $p audio_open) -ne 1 -or (Read-Metric $p traffic) -lt 1 -or
                (Read-Metric $f queue_ms) -lt 0 -or (Read-Metric $f starvations) -gt 0 -or
                (Read-Metric $p underruns) -gt 0 -or (Read-Metric $p $skip) -gt 0 -or
                ($Workload -eq 'road' -and ($p.road_solver -ne 'predictive' -or
                    $p.road_policy -ne 'live' -or $p.driving -ne '1'))) {$invalid=$true}
        }
        ++$index
    }
    if ($last -lt $end -or !$times.Count) {
        [pscustomobject]@{End_s=$end;Result='Incomplete'}
        continue
    }
    $prior=$index-1
    $a=$physics[$first]
    $b=$physics[$prior]
    $duration=$last-[double]$frames[$first].wall_s
    $fps=([double]$frames[$prior].frame_id-[double]$frames[$first].frame_id)/$duration
    $deficit=$duration-((Read-Metric $b $sim)-(Read-Metric $a $sim))
    $growth=(Read-Metric $b $lag)-(Read-Metric $a $lag)
    $standReplay=if ($a.PSObject.Properties['stand_replay_s']) {
        (Read-Metric $b stand_replay_s)-(Read-Metric $a stand_replay_s)
    }
    $times.Sort()
    $queueTimes.Sort()
    $inputTimes.Sort()
    $p95=[int][Math]::Ceiling(.95*$times.Count)-1
    $invalid=$invalid -or $duration -lt 119.9 -or $fps -lt 60 -or [Math]::Abs($deficit) -gt $tolerance -or
        $growth -gt $tolerance -or $queue -le 0 -or [double]::IsInfinity($queue) -or
        $maxTick -gt 500 -or $minScale -lt .2 -or $Listening -eq 'clicks'
    $result=if($invalid -or $display -in 'Interrupted','Unexpected mode'){'Fail'}
        elseif($display -ne 'Fullscreen'){'Fullscreen required'}
        elseif(!$soundEnabled){'Sound-on run required'}
        elseif($Listening -eq 'unknown'){'Listening required'}else{'Diagnostic pass'}
    [pscustomobject]@{
        End_s=$end;Result=$result;Display=$display;Measured_s=$duration;FPS=$fps;Misses=$misses
        P95_ms=$times[$p95]
        P99_ms=$times[[int][Math]::Ceiling(.99*$times.Count)-1]
        Worst_ms=$times[$times.Count-1];Deficit_s=$deficit;LagGrowth_s=$growth
        MinQueue_ms=$queue;QueueP95_ms=$queueTimes[$p95]
        DispatchP95_ms=$inputTimes[$p95];MaxDispatch_ms=$dispatch;MinDetail=$minScale
        MaxStandTick_us=$maxStandTick
        StandReplay_s=$standReplay
        StandChanges=([long]$frames[$prior].stand_changes-[long]$frames[$first].stand_changes)
        StandScaledSteps=([long]$frames[$prior].stand_scaled_steps-[long]$frames[$first].stand_scaled_steps)
        MaxRoadTick_us=$maxTick;Underruns=$b.underruns;Starvations=$frames[$prior].starvations
        RunVehicleReplay_s=$vehicleReplay
    }
}
