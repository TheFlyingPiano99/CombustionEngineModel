param([string]$Build="$PSScriptRoot/../build")
$ErrorActionPreference='Stop'
$file=Join-Path $Build 'scene-timing-fixture.csv'
$log=Join-Path $Build 'scene-timing-fixture.err'
$measure=Join-Path $PSScriptRoot 'Measure-SceneStages.ps1'
@('live,wall_s,frame_id,vehicle_bridged_samples','live,12.000,1,240','live,12.020,2,240','live,12.070,3,300',
  'baseline,sample_wall_s,stand_replay_s','baseline,12.000,0.2','baseline,12.020,0.205','baseline,12.070,0.205') |
    Set-Content -LiteralPath $file
$lines=foreach($i in 1..3) {
    if($i -gt 1) { "[gpu-ms] $($i-1) 1 1 1 1 1 $($i*3)" }
    "[scene-ms] $i 1 0 0 0 0 0 1 1 0 0 0 120"
    "[vulkan-ms] $i 3 0 $($i*2) 0 1 1 0 0 0 $($i*5)"
}
$lines | Set-Content -LiteralPath $log
$cpu=& $measure -Path $file -DisplayLog $log
if(($cpu | Where-Object Stage -eq scene).Mean_ms -ne 3) {throw 'Wrong CPU stage sum'}
$gpu=& $measure -Path $file -DisplayLog $log -Vulkan
if(($gpu | Where-Object Stage -eq priorGPU).Slowest5pctFramesMean_ms -ne 14 -or
   ($gpu | Where-Object Stage -eq outsideDraw).Mean_ms -ne 22.5 -or
   ($gpu | Where-Object Stage -eq fence).P95_ms -ne 6) {throw 'Wrong previous GPU frame or CPU interval'}
$spans=@(& $measure -Path $file -DisplayLog $log -Intervals)
if($spans.Count -ne 2 -or $spans[0].StandReplay_ms -ne 5 -or $spans[0].VehicleReplay_ms -ne 0 -or
   $spans[1].VehicleReplay_ms -ne 2.5 -or $spans[1].StandReplay_ms -ne 0 -or $spans[1].Scenery_ms -ne 1 -or
   $spans[1].Frame_ms -ne 50 -or $spans[1].Fence_ms -ne 6) {throw 'Wrong audio and present interval pairing'}
($lines -replace 'gpu-ms\] 2 ','gpu-ms] 1 ') | Set-Content -LiteralPath $log
$rejected=$false
try { & $measure -Path $file -DisplayLog $log -Vulkan | Out-Null }
catch { $rejected=$_.Exception.Message -like 'Unpaired Vulkan*' }
if(!$rejected) {throw 'Duplicate GPU ID passed'}
'Scene and prior GPU timing checks passed'
