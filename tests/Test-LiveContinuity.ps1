param([string]$Build = "$PSScriptRoot/../build/stable/Release", [switch]$Visible)
$ErrorActionPreference='Stop'
$app = Join-Path $Build 'PassingThrough.exe'
$priorFault=$env:ENGINE_TEST_STARTUP_FAULT
$priorRepeat=$env:ENGINE_TEST_REPEAT_LOSS
try {
    $env:ENGINE_TEST_STARTUP_FAULT='1'
    $env:ENGINE_TEST_REPEAT_LOSS='1'
    $mode=if($Visible){'visible'}else{'hidden'}
    $flags=if($Visible){'--visible-benchmark'}
    $trace=Join-Path $Build "../continuity-recovery-$mode.csv"
    $log=Join-Path $Build "../continuity-recovery-$mode.err"
    & $app --engine-road-recover $flags > $trace 2> $log
    if ($LASTEXITCODE) {throw "Recovery process exited with $LASTEXITCODE"}
    $rows=Get-Content -LiteralPath $log
    $displays=@($rows | Where-Object {$_ -like '[[]display]*'})
    $expected=if($Visible){'fullscreen=1 visible=1'}else{'fullscreen=0 visible=0'}
    if ($displays.Count -ne 3 -or @($displays | Where-Object {$_ -notmatch $expected}).Count) {
        throw "Expected one $mode launch and two $mode recoveries"
    }
    if (@($displays | ForEach-Object {$_ -replace ' rebuild=.$',''} | Sort-Object -Unique).Count -ne 1) {
        throw 'Window identity or dimensions changed during recovery'
    }
    foreach($event in @('Injected startup failure','cold restart predictive=1','Simulated truck entry device loss','Simulated driving device loss')) {
        if (@($rows | Select-String -SimpleMatch $event).Count -ne 1) {throw "Expected exactly one $event"}
    }
    if (@($rows | Select-String -SimpleMatch 'Vulkan renderer restored').Count -ne 2) {throw 'Expected two successful restores'}
    # Both faults must interrupt a real mapped allocation. Cancellation
    # and joining precede a fresh device replay of the same interval.
    $events=@($rows | Where-Object {$_ -match '^\[recovery-upload\]'})
    if($events.Count -ne 6) {throw "Expected two mapped, joined and replayed uploads. See $log"}
    $current=$null
    for($i=0;$i -lt 6;$i+=3) {
        if($events[$i] -notmatch 'mapped device=(\d+) bytes=[1-9]\d* frame=(\d+) tick=(\d+)$') {
            throw "Expected a partially written transfer. See $log"
        }
        $device=[long]$Matches[1]
        $frame=$Matches[2]
        $tick=$Matches[3]
        if($null -ne $current -and $device -ne $current) {throw 'Unexpected device between faults'}
        if($events[$i+1] -ne "[recovery-upload] joined device=$device frame=$frame tick=$tick") {
            throw 'Old device worker was not joined at the failure tick'
        }
        if($events[$i+2] -notmatch "replay device=(\d+) frame=$frame tick=$tick seconds=0\.000000$") {
            throw 'Frame, simulation tick or elapsed time changed during replay'
        }
        $current=[long]$Matches[1]
        if($current -le $device) {throw 'A lost device generation was reused'}
        if(@($rows | Where-Object {$_ -match "^\[renderer-event\] lost device=$device .* frame=$frame tick=$tick$"}).Count -ne 1 -or
           @($rows | Where-Object {$_ -match "^\[renderer-event\] ready device=$current .* frame=$frame tick=$tick$"}).Count -ne 1) {
            throw 'Missing loss or replacement event for the interrupted frame'
        }
    }
    if($rows -match 'VUID-|Validation Error') {throw "Vulkan validation failed. See $log"}
    $samples=@(Get-Content $trace | Where-Object {$_ -like 'baseline,*'} | ConvertFrom-Csv)
    if (!$samples.Count -or @($samples | Where-Object {$_.road_solver -ne 'predictive'}).Count -or
        !($samples | Where-Object {[double]$_.road_rpm -gt 500})) {throw 'No successful predictive restart'}
    "Predictive cold restart and two mid-upload $mode recoveries passed"
} finally {
    $env:ENGINE_TEST_STARTUP_FAULT=$priorFault
    $env:ENGINE_TEST_REPEAT_LOSS=$priorRepeat
}
