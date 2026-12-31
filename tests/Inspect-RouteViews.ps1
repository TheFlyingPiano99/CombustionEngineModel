param([string]$Build="$PSScriptRoot/../build/stable/Release",[switch]$Capture)
$ErrorActionPreference='Stop'
if (Get-Process 'Passing Through','Passing Through-*',LogonUI -ErrorAction SilentlyContinue) {throw 'Simulator or desktop busy'}
$app=(Resolve-Path "$Build/Passing Through.exe").Path
$base=Join-Path (Split-Path $app -Parent | Split-Path -Parent) 'route-views'
if ($Capture) {
    Add-Type -AssemblyName System.Drawing
    Add-Type -TypeDefinition @'
using System;
using System.Runtime.InteropServices;
public static class RouteWindow {
    [DllImport("user32.dll")] public static extern IntPtr GetForegroundWindow();
    [DllImport("user32.dll")] public static extern bool GetWindowRect(IntPtr window,out Rect bounds);
    public struct Rect { public int Left,Top,Right,Bottom; }
}
'@
}
$previous=$env:ENGINE_TEST_WORKSHOP_COMPARE
try {
    $env:ENGINE_TEST_WORKSHOP_COMPARE='routes'
    $run=Start-Process -FilePath $app -ArgumentList '--engine-baseline','--benchmark-audio','--visible-benchmark' -WindowStyle Normal -PassThru -RedirectStandardOutput "$base.csv" -RedirectStandardError "$base.err"
} finally {
    $env:ENGINE_TEST_WORKSHOP_COMPARE=$previous
}
$saved=@{}
while (!$run.WaitForExit(300)) {
    if (!$Capture) {continue}
    $line=Get-Content "$base.err" -Tail 100 | Select-String '^\[inspection\]' | Select-Object -Last 1
    if (!$line -or $line.Line -notmatch 'step=(\d+) .*state=(ready|off)$') {continue}
    $step=$Matches[1]
    if ($saved[$step]) {continue}
    Start-Sleep -Milliseconds 400
    $run.Refresh()
    $window=$run.MainWindowHandle
    $bounds=[RouteWindow+Rect]::new()
    if (!$window -or [RouteWindow]::GetForegroundWindow() -ne $window -or
        ![RouteWindow]::GetWindowRect($window,[ref]$bounds)) {continue}
    $image=[Drawing.Bitmap]::new($bounds.Right-$bounds.Left,$bounds.Bottom-$bounds.Top)
    $context=[Drawing.Graphics]::FromImage($image)
    try {
        $context.CopyFromScreen($bounds.Left,$bounds.Top,0,0,$image.Size)
        if ([RouteWindow]::GetForegroundWindow() -eq $window) {
            $image.Save("$base-$step.png",[Drawing.Imaging.ImageFormat]::Png)
            $saved[$step]=$true
        }
    } finally {
        $context.Dispose()
        $image.Dispose()
    }
}
$run.WaitForExit()
$log=Get-Content "$base.err"
$log -match '^\[inspection\]' | Select-Object -Last 16
if ($run.ExitCode -ne 0 -or $log -match 'ErrorDeviceLost|VUID-|Validation Error') {throw "Graphics failure, see $base.err"}
$modes=if($log -match '^\[route-cache\] lean=1'){1,4,6,7}else{1,2,3,4,5,6,7}
$endStep=$modes.Count+1
foreach ($pattern in 'fullscreen=1 visible=1','local_minute=720','muted=0',"step=$endStep mode=0 .*vertices=0 state=off") {
    if (!($log -match $pattern)) {throw "Missing $pattern in $base.err"}
}
foreach ($step in 1..$modes.Count) {
    $mode=$modes[$step-1]
    if (!($log -match "step=$step mode=$mode .*vertices=[1-9]\d* state=ready")) {throw "Missing mode $mode in $base.err"}
}
