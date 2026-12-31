# Hold the camera, traffic budget and scenery ranges constant across builds.
# Keep frame logging off unless detailed timing is requested.
param([string]$Build="$PSScriptRoot/../build/stable/Release",
      [switch]$Trace,[switch]$CyclePanels,[switch]$WaitForTraffic,[string]$Name='view-cost')
$ErrorActionPreference='Stop'
if ($Name -notmatch '^[a-zA-Z0-9_-]+$') { throw 'Invalid measurement name' }
if ($WaitForTraffic -and $CyclePanels) {throw 'Use a separate run for panel handoffs'}
if (Get-Process 'Passing Through','Passing Through-*',LogonUI -ErrorAction SilentlyContinue) {throw 'Simulator or desktop busy'}
$app=(Resolve-Path "$Build/Passing Through.exe").Path
$base=Join-Path (Split-Path $app -Parent | Split-Path -Parent) "$Name"
if ($CyclePanels) { $base+='-cycle' }
if ($WaitForTraffic) { $base+='-loaded' }
if ($Trace) { $base+='-trace' }
$options=@('--engine-baseline','--benchmark-audio','--visible-benchmark')
if ($Trace) { $options+='--debug-fps' }
$keys='ENGINE_TEST_WORKSHOP_COMPARE','ENGINE_TEST_HANGAR_EXIT'
$saved=@{}
try {
    foreach($key in $keys) {
        $saved[$key]=[Environment]::GetEnvironmentVariable($key)
        Remove-Item -LiteralPath "Env:$key" -ErrorAction SilentlyContinue
    }
    $env:ENGINE_TEST_WORKSHOP_COMPARE=if($CyclePanels){'panels'}elseif($WaitForTraffic){'loaded'}else{'1'}
    $run=Start-Process -FilePath $app -ArgumentList $options -WindowStyle Normal -PassThru -RedirectStandardOutput "$base.csv" -RedirectStandardError "$base.err"
} finally {
    foreach($key in $saved.Keys) {
        if ($null -eq $saved[$key]) { Remove-Item -LiteralPath "Env:$key" -ErrorAction SilentlyContinue }
        else { [Environment]::SetEnvironmentVariable($key,$saved[$key]) }
    }
}
$peakCommit=0L
$peakResident=0L
while (!$run.WaitForExit(250)) {
    $run.Refresh()
    try {
        $peakCommit=[Math]::Max($peakCommit,$run.PeakPagedMemorySize64)
        $peakResident=[Math]::Max($peakResident,$run.PeakWorkingSet64)
    } catch [System.InvalidOperationException] {
        if (!$run.HasExited) {throw}
    }
}
$run.WaitForExit()
Write-Output "Process peak paged bytes $peakCommit, peak working set bytes $peakResident"
if ($run.ExitCode -ne 0) {throw "Exit $($run.ExitCode), see $base.err"}
$log=Get-Content "$base.err"
if ($WaitForTraffic -and !($log -match '^\[comparison-start\] [\d.]+ traffic=750$')) {
    throw 'Missing loaded comparison start'
}
foreach($pattern in 'fullscreen=1 visible=1','local_minute=720','muted=0','^\[comparison\] workshop frames=[1-9]','^\[comparison\] outside frames=[1-9]') {
    if (!($log -match $pattern)) {throw "Missing $pattern in $base.err"}
}
if ($log -match 'ErrorDeviceLost|VUID-|Validation Error') {throw "Graphics failure in $base.err"}
if ($log -match '^\[exit\]') {throw 'Unexpected hangar flight'}
if (!$Trace -and (Select-String -Quiet -Path "$base.csv" -Pattern '^baseline,\d')) {throw 'Unexpected per-frame trace'}
if ($CyclePanels) {
    # 0 console, 1 drafting desk, 2 radio, 3 no selection. Check the first
    # frame after every handoff as well as steady use.
    $frames=@(0,0,0,0)
    $reuse=@(0,0,0)
    $previous=3
    foreach($line in ($log -match '^\[panel-cycle\] ')) {
        $fields=$line.Split(' ')
        $active=[int]$fields[1]
        $mask=[int]$fields[2]
        ++$frames[$active]
        foreach($panel in 0..2) {
            if($mask -band (1 -shl $panel)) {continue}
            if ($panel -eq $active -or $panel -eq $previous) {throw "Missed panel $panel in $line"}
            ++$reuse[$panel]
        }
        $previous=$active
    }
    if ($frames -contains 0 -or $reuse -contains 0) {throw 'Incomplete panel selection or reuse coverage'}
    Write-Output "Selected frames (console, desk, radio, none) $frames. Reused frames $reuse."
}
(Get-FileHash $app).Hash
$log -match '^\[(comparison|swapchain|audio|display)\]'
$log -match '^\[view-light\].*rotor=[1-9]' | Select-Object -First 1
$log -match '^\[view-light\]' | Select-Object -Last 1
if ($Trace) {
    $rows=@(Get-Content "$base.csv" | Where-Object { $_ -match '^baseline,' } | ConvertFrom-Csv)
    if (!$rows.Count -or ($rows | Where-Object { $_.driving -ne '0' -or $_.audio_open -ne '1' })) {
        throw 'Missing frames, closed audio or unexpected truck activity'
    }
    Write-Output "Device underruns $($rows[-1].underruns)"
    & "$PSScriptRoot/Read-WorkshopViewTimes.ps1" -Base $base
}
