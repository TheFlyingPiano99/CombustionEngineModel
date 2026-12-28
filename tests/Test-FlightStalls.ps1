# Synthetic timing records exercise the analyzer without a GPU or audio device.
$ErrorActionPreference='Stop'
$root=Join-Path $PSScriptRoot '../build'
$name=Join-Path $root "timing-fixture-$([guid]::NewGuid().ToString('N'))"
$trace="$name.csv"
$events="$name-events.csv"
$rows=@(
    'single_world,1,1,123'
    'single_air,1000,10,10,10,1'
    'single_frame,wall_s,frame_ms,presents,airflow_s,traffic,terrain,audio,underruns,shown_s,air_skipped_s'
    'single_frame,0.001,1,1,0,1,1,1,0,0,0'
    'single_frame,0.010,9,2,0.004,1,1,1,0,0.002,0'
    'single_frame,20,19990,3,0.008,1,1,1,0,0.006,0'
    'single_audio,151,151,2'
    'single_worker,1,1'
    'single_step,wall_s,sim_ms,cost_us,altitude_m,inflow_m_s,pitch_rad,rpm,fuel_mg,work_J,thrust_Ns,propeller_Nms,cells,tick_us,steps,replay_us,samples,start_s,solve_us,audio_us,blocked_us,snapshot_us,solve_cycles,solve_cpu_ns,queue_depth'
    'single_step,0.005,2,5000,0,20,0,1800,1,1,1,-1,180,20,100,0,51,0,4900,50,0,200,9500,0,1'
    'single_step,0.009,4,3700,0,20,0,1800,1,1,1,-1,48,200,10,0,101,0.0053,1500,2150,2100,0,7500,15625000,2'
    'single_step,0.011,6,1500,0,20,0,1800,1,1,1,-1,48,200,10,0,151,0.009,1400,50,0,0,6000,0,1'
)
$analyzer=Join-Path $PSScriptRoot 'Measure-SingleFlight.ps1'
$rows | Set-Content -LiteralPath $trace
$result=& $analyzer -Path $trace -StallPath $events
$details=@(Import-Csv $events)
if (!$result.PriorityApplied -or $result.WithinTime -or $result.FullQueueWaits -ne 1 -or
    $result.MaxQueueWait_ms -ne 2.1 -or $result.MaxSnapshot_ms -ne .2 -or
    $result.SolveCycles -ne 23000 -or $result.SolveCPU_s -ne .015625 -or
    $details.Count -ne 2 -or $details[1].PriorSnapshot_us -ne '200') {
    throw 'Worker timing attribution changed'
}
$baseline=$rows[-2]
foreach ($case in @(@(17,.0051),@(18,1600),@(19,2000),@(20,-1),@(21,900),@(22,-1),@(23,-1),@(24,3))) {
    $parts=$baseline.Split(',')
    $parts[$case[0]]=[string]$case[1]
    $rows[-2]=$parts -join ','
    $rows | Set-Content -LiteralPath $trace
    try {
        & $analyzer -Path $trace | Out-Null
        throw "Missed corrupt worker field $($case[0])"
    } catch { if ($_.Exception.Message -notlike 'Inconsistent worker timing*') { throw } }
}
'Worker stall attribution and eight invalid traces checked'
