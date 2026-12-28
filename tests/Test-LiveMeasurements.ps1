# Synthetic timing traces exercise the analyzer without opening a device.
param([string]$Build="$PSScriptRoot/../build")
$ErrorActionPreference='Stop'
$file=Join-Path $Build 'live-measurement-fixture.csv'
$display=Join-Path $Build 'live-measurement-fixture.err'
$measure=Join-Path $PSScriptRoot 'Measure-LiveContinuity.ps1'
$rows=[Collections.Generic.List[string]]::new()
$rows.Add('baseline,sample_wall_s,road_sim_s,road_skip_s,road_backlog_s,road_tick_us,audio_open,traffic,underruns,road_solver,road_policy,driving,stand_solver,stand_steps,stand_sim_s,stand_replay_s')
$rows.Add('live,wall_s,frame_id,deadline_miss,queue_ms,min_queue_ms,starvations,input_dispatch_ms,detail,stand_tick_us,stand_scaled_steps,stand_changes')
for($i=0;$i -le 23040;++$i) {
    $t=(30.0+$i/64.0).ToString([Globalization.CultureInfo]::InvariantCulture)
    $skip=[int]($i -gt 7680 -and $i -le 15360)
    $starved=[int]($i -gt 15360)
    $tick=if($i -lt 2048){200}else{500}
    $steps=[Math]::Floor((30.0+$i/64.0)*2500)
    $stand=($steps*.0004).ToString('F4',[Globalization.CultureInfo]::InvariantCulture)
    $rows.Add("baseline,$t,$t,$skip,0,$tick,1,750,0,predictive,live,1,predictive,$steps,$stand,0")
    $rows.Add("live,$t,$i,0,60,30,$starved,3,0.8,400,0,0")
}
$rows | Set-Content -LiteralPath $file
'[display] handle=123 fullscreen=1 visible=1 size=1920x1080 rebuild=0' | Set-Content -LiteralPath $display
'[benchmark-audio] muted=0 master=0.80' | Add-Content -LiteralPath $display
'[vehicle-audio] 24000 Hz | fresh 9360000 | bridged 240 | overwritten 0 | unfilled 0' | Add-Content -LiteralPath $display
$report=@(& $measure -Path $file -Workload road -Listening clean -DisplayLog $display)
if (($report.Result -join ',') -ne 'Diagnostic pass,Fail,Fail') {
    throw "Incorrect adaptive, skipped-time or starvation verdicts $($report.Result)"
}
$rows[0..15363] | Set-Content -LiteralPath $file
if ($report[0].RunVehicleReplay_s -ne .01) {throw 'Wrong vehicle bridge duration'}
$valid=Get-Content -LiteralPath $display
($valid -replace 'muted=0','muted=1') | Set-Content -LiteralPath $display
$report=@(& $measure -Path $file -Workload road -Listening clean -DisplayLog $display)
if ($report[0].Result -ne 'Sound-on run required') {throw 'Muted run counted as a listening check'}
($valid -replace 'unfilled 0','unfilled 1') | Set-Content -LiteralPath $display
$report=@(& $measure -Path $file -Workload road -Listening clean -DisplayLog $display)
if ($report[0].Result -ne 'Fail') {throw 'Missing vehicle pressure passed'}
$valid | Set-Content -LiteralPath $display
'[audio] 48000 Hz waveOut stream, 1 underruns' | Add-Content -LiteralPath $display
$report=@(& $measure -Path $file -Workload road -Listening clean -DisplayLog $display)
if ($report[0].Result -ne 'Fail') {throw 'Device underrun reported at close passed'}
'[display] handle=123 fullscreen=0 visible=0 size=1920x1080 rebuild=0' | Set-Content -LiteralPath $display
$report=@(& $measure -Path $file -Workload road -Listening clean -DisplayLog $display)
if ($report[0].Result -ne 'Fullscreen required') {throw 'Hidden run counted as fullscreen'}
$report=@(& $measure -Path $file -Workload road -Listening clicks)
if (($report.Result -join ',') -ne 'Fail,Incomplete,Incomplete') {throw 'Clicks or missing windows passed'}
$rows[0..4] | Set-Content -LiteralPath $file
$rejected=$false
try { & $measure -Path $file -Workload road | Out-Null }
catch { $rejected=$_.Exception.Message -like 'Missing or unmatched*' }
if(!$rejected) {throw 'Unmatched samples passed'}
# Three V12 windows. Replay is reported independently of clock coverage.
$rows.Clear()
$rows.Add('baseline,sample_wall_s,stand_sim_s,stand_skip_s,stand_backlog_s,road_tick_us,audio_open,traffic,underruns,stand_solver,stand_steps,stand_replay_s')
$rows.Add('live,wall_s,frame_id,deadline_miss,queue_ms,min_queue_ms,starvations,input_dispatch_ms,detail,stand_tick_us,stand_scaled_steps,stand_changes')
for ($i=0;$i -le 22500;++$i) {
    $t=(30.0+$i*.016).ToString('F3',[Globalization.CultureInfo]::InvariantCulture)
    $steps=75000+$i*40
    $rows.Add("baseline,$t,$t,0,0,0,1,750,0,predictive,$steps,0")
    $rows.Add("live,$t,$i,0,60,30,0,0,1,400,0,0")
}
$rows | Set-Content -LiteralPath $file
'[display] handle=123 fullscreen=1 visible=1 size=1920x1080 rebuild=0' | Set-Content -LiteralPath $display
'[benchmark-audio] muted=0 master=0.80' | Add-Content -LiteralPath $display
$report=@(& $measure -Path $file -Workload stand -DisplayLog $display)
if (($report.Result -join ',') -ne 'Listening required,Listening required,Listening required') {
    throw 'Valid V12 fixture failed timing or bypassed listening'
}
foreach ($replace in 'legacy','bad-step') {
    $bad=$rows.GetRange(0,8)
    if($replace -eq 'legacy') {$bad[4]=$bad[4].Replace('predictive','legacy')}
    else {$bad[5]=$bad[5].Replace(',400,',',200,')}
    $bad | Set-Content -LiteralPath $file
    $rejected=$false
    try { & $measure -Path $file -Workload stand | Out-Null }
    catch { $rejected=$_.Exception.Message -like 'Unexpected stand solver*' }
    if(!$rejected) {throw "Accepted mixed V12 trace with $replace"}
}
'Live timing analyzer checks passed'
