# Pair --debug-fps scene timings with presents from --engine-road-live.
# Short runs diagnose CPU and optional GPU timings. Use Measure-LiveContinuity for qualification.
param([Parameter(Mandatory)][string]$Path,[Parameter(Mandatory)][string]$DisplayLog,
      [double]$FromSeconds=12,[switch]$Vulkan,[switch]$Intervals)
$ErrorActionPreference='Stop'
Set-StrictMode -Version Latest
$trace=Get-Content -LiteralPath $Path
$frames=@($trace | Where-Object {$_ -like 'live,*'} | ConvertFrom-Csv)
if($Intervals) {
    $Vulkan=$true
    $physics=@($trace | Where-Object {$_ -like 'baseline,*'} | ConvertFrom-Csv)
    if($physics.Count -ne $frames.Count) {throw 'Unmatched physics and frame counts'}
    $hasVehicle=$frames.Count -gt 0 -and $null -ne $frames[0].PSObject.Properties['vehicle_bridged_samples']
}
$log=Get-Content -LiteralPath $DisplayLog
$samples=@($log -match '^\[scene-ms\] ')
if (!$frames.Count -or $frames.Count -ne $samples.Count) {throw 'Unmatched scene and frame counts'}
$names='camera','setup','terrain','roads','machinery','boats','trucks','traffic','hangar','effects','lighting'
$metrics=@('frame','scene')+$names
if($Vulkan) {
    $draws=@($log -match '^\[vulkan-ms\] ')
    $gpu=@($log -match '^\[gpu-ms\] ')
    # Query results are read after the next fence. Match the fence on
    # frame N with work submitted on frame N-1, including the final wait.
    if($draws.Count -ne $frames.Count -or $gpu.Count -ne $frames.Count-1) {
        throw 'Missing Vulkan draw or GPU timestamps'
    }
    $cpuNames='build','pose','fence','acquire','scenery','recordAndUpload','submit','present','workerJoin','draw'
    $gpuNames='forward','shadow','far','near','sceneryGPU','post'
    $metrics=@('frame','outsideDraw')+$cpuNames+@('priorGPU')+$gpuNames
}
$values=@{}
foreach($name in $metrics) { $values[$name]=[Collections.Generic.List[double]]::new() }
$last=0.0
for($i=0;$i -lt $frames.Count;++$i) {
    $row=$samples[$i] -split ' '
    $wall=[double]$frames[$i].wall_s
    if ($row.Count -ne $names.Count+3 -or [int]$row[1] -ne $i+1 -or
        $row[1] -ne $frames[$i].frame_id -or ![double]::IsFinite($wall) -or $wall -le $last) {
        throw "Invalid frame or timing at row $i"
    }
    if ($i -gt 0 -and $last -ge $FromSeconds) {
        $interval=($wall-$last)*1000
        $values.frame.Add($interval)
        if($Vulkan) {
            $cpu=$draws[$i] -split ' '
            $previous=$gpu[$i-1] -split ' '
            if($cpu.Count -ne $cpuNames.Count+2 -or $previous.Count -ne $gpuNames.Count+2 -or
                [int]$cpu[1] -ne $i+1 -or [int]$previous[1] -ne $i) { throw "Unpaired Vulkan sample at $i" }
            for($j=0;$j -lt $cpuNames.Count;++$j) {
                $ms=[double]$cpu[$j+2]
                if (![double]::IsFinite($ms) -or $ms -lt 0) {throw "Invalid CPU time at $i"}
                $values[$cpuNames[$j]].Add($ms)
            }
            $values.outsideDraw.Add($interval-[double]$cpu[-1])
            $total=0.0
            for($j=0;$j -lt $gpuNames.Count;++$j) {
                $ms=[double]$previous[$j+2]
                if (![double]::IsFinite($ms) -or $ms -lt 0) {throw "Invalid GPU time at $i"}
                $values[$gpuNames[$j]].Add($ms)
                $total+=$ms
            }
            $values.priorGPU.Add($total)
            if($Intervals) {
                # Associate each cumulative audio delta with the same
                # interval as the present. Older traces lack vehicle counts.
                if([double]$physics[$i].sample_wall_s -ne $wall -or
                   [double]$physics[$i-1].sample_wall_s -ne $last) {throw "Unpaired physics at $i"}
                $vehicle=$null
                if($hasVehicle) {
                    $vehicle=([long]$frames[$i].vehicle_bridged_samples-[long]$frames[$i-1].vehicle_bridged_samples)/24.0
                }
                $stand=1000*([double]$physics[$i].stand_replay_s-[double]$physics[$i-1].stand_replay_s)
                if($stand -lt 0 -or ($hasVehicle -and $vehicle -lt 0)) {throw "Replay counter decreased at $i"}
                [pscustomobject]@{
                    Frame=$i+1; Wall_s=$wall; Frame_ms=[Math]::Round($interval,6)
                    Roads_ms=[double]$row[5]; Scenery_ms=[double]$cpu[6]; Fence_ms=[double]$cpu[4]
                    StandReplay_ms=[Math]::Round($stand,6); VehicleReplay_ms=$vehicle
                }
            }
            $last=$wall
            continue
        }
        $total=0.0
        for($j=0;$j -lt $names.Count;++$j) {
            $ms=[double]$row[$j+2]
            if (![double]::IsFinite($ms) -or $ms -lt 0) {throw "Invalid cost at row $i"}
            $values[$names[$j]].Add($ms)
            $total+=$ms
        }
        $values.scene.Add($total)
    }
    $last=$wall
}
$n=$values.frame.Count
if (!$n) {throw 'No complete intervals in selection'}
if($Intervals) {return}
$slow=@(0..($n-1) | Sort-Object {$values.frame[$_]} -Descending | Select-Object -First ([Math]::Ceiling(.05*$n)))
foreach($name in $metrics) {
    $v=$values[$name]
    $worst=0.0
    foreach($index in $slow) { $worst+=$v[$index] }
    $v.Sort()
    [pscustomobject]@{
        Stage=$name
        Intervals=$n
        Mean_ms=[Math]::Round(($v | Measure-Object -Average).Average,4)
        P95_ms=$v[[Math]::Ceiling(.95*$n)-1]
        P99_ms=$v[[Math]::Ceiling(.99*$n)-1]
        Max_ms=$v[$n-1]
        Slowest5pctFramesMean_ms=[Math]::Round($worst/$slow.Count,4)
    }
}
