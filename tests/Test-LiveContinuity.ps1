param([string]$Build = "$PSScriptRoot/../build/stable/Release", [switch]$Visible)
$ErrorActionPreference='Stop'
$app = Join-Path $Build 'CombustionEngineModel.exe'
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
    $samples=@(Get-Content $trace | Where-Object {$_ -like 'baseline,*'} | ConvertFrom-Csv)
    if (!$samples.Count -or @($samples | Where-Object {$_.road_solver -ne 'predictive'}).Count -or
        !($samples | Where-Object {[double]$_.road_rpm -gt 500})) {throw 'No successful predictive restart'}
    "Predictive cold restart and repeated $mode recovery passed"
} finally {
    $env:ENGINE_TEST_STARTUP_FAULT=$priorFault
    $env:ENGINE_TEST_REPEAT_LOSS=$priorRepeat
}
