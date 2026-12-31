param(
    [string]$Build="$PSScriptRoot/../build/route-verify/Release",
    [switch]$Cases
)
$ErrorActionPreference='Stop'
$app=(Resolve-Path "$Build/CombustionEngineModel.exe").Path
$output=Join-Path (Split-Path (Split-Path $app -Parent) -Parent) ("route-paint-"+[guid]::NewGuid().ToString("N"))
New-Item -ItemType Directory -Path $output | Out-Null
$compare=$env:ENGINE_TEST_WORKSHOP_COMPARE
$capture=$env:ENGINE_TEST_ROUTE_FRAMES
$fixtures=$env:ENGINE_TEST_ROUTE_CASES
try {
    $env:ENGINE_TEST_WORKSHOP_COMPARE='routes'
    $env:ENGINE_TEST_ROUTE_FRAMES=$output
    $env:ENGINE_TEST_ROUTE_CASES=if($Cases){(Resolve-Path "$PSScriptRoot/road_placement").Path}else{$null}
    $run=Start-Process -FilePath $app -ArgumentList '--engine-baseline' -WindowStyle Hidden -PassThru -Wait `
        -RedirectStandardOutput "$output/frames.csv" -RedirectStandardError "$output/frames.err"
} finally {
    $env:ENGINE_TEST_WORKSHOP_COMPARE=$compare
    $env:ENGINE_TEST_ROUTE_FRAMES=$capture
    $env:ENGINE_TEST_ROUTE_CASES=$fixtures
}
$log=Get-Content "$output/frames.err"
Write-Output "Daylight captures in $output"
if ($run.ExitCode -ne 0 -or $log -match 'ErrorDeviceLost|VUID-|Validation Error' -or
    !($log -match 'local_minute=720')) {throw 'Failed daylight replay'}
if ($Cases) {
    Add-Type -AssemblyName System.Drawing
    foreach ($case in 'dense-junction','riverside-fork','parallel-rail-bridges','grade-separated-loop') {
        $poses=if ($case -eq 'dense-junction') {'overhead','west','east'} else {'overhead','deck','below'}
        foreach ($pose in $poses) {
            if(!(Test-Path -LiteralPath "$output/$case-$pose.png")) {throw "Missing $case $pose view"}
            if($pose -notin 'west','east','below') {continue}
            # These five poses look along a flat lane. The central strip
            # contains pavement and dashes, with green terrain outside.
            $image=[Drawing.Bitmap]::new("$output/$case-$pose.png")
            try {
                $ground=0
                $asphalt=0
                for($y=74;$y -lt 90;++$y) {
                    for($x=440;$x -lt 560;$x+=2) {
                        $pixel=$image.GetPixel([int]($x*$image.Width/1000),[int]($y*$image.Height/100))
                        if($pixel.G -gt $pixel.R+6 -and $pixel.G -gt $pixel.B+6) {++$ground}
                        if([Math]::Abs($pixel.R-$pixel.G) -le 5 -and [Math]::Abs($pixel.B-$pixel.G) -le 5) {++$asphalt}
                    }
                }
                Write-Output "$case $pose  ground=$ground asphalt=$asphalt samples=960"
                if($ground -or $asphalt -lt 720) {throw "Interrupted pavement in $case $pose"}
            } finally {
                $image.Dispose()
            }
        }
    }
    return
}
if (!($log -match '^\[route-deferred\] frame=\d+ host=0 device=[1-9]\d* resident=0') -or
    !($log -match '^\[route-deferred\] frame=\d+ host=[1-9]\d* device=0 resident=0')) {
    throw 'Missing independent process or device memory deferral before publication'
}
$sequence=@()
$previous=-1
foreach ($line in $log -match '^\[route-frame\]') {
    Write-Output $line
    if ($line -notmatch 'frame=(\d+) stage=(\w+) pending_bytes=(\d+) cut_strokes=(\d+)') {throw 'Missing frame data'}
    $number=[int]$Matches[1]
    $stage=$Matches[2]
    $pending=[long]$Matches[3]
    $cuts=[long]$Matches[4]
    if ($previous -ge 0 -and $number -ne $previous+1) {throw 'Nonconsecutive frames'}
    if (!(Test-Path -LiteralPath "$output/$number-$stage.png")) {throw 'Missing Vulkan readback'}
    if (($stage -eq 'upload') -ne ($pending -gt 0) -or ($stage -eq 'upload') -ne ($cuts -eq 0)) {
        throw 'Ground paint did not switch with the mesh'
    }
    if ($stage -ne 'upload' -or $stage -ne $sequence[-1]) {$sequence+=$stage}
    $previous=$number
}
if (($sequence -join ',') -ne 'upload,published,published,published,published,terrain') {
    throw 'Expected uninterrupted resident geometry and matching paint cuts after upload'
}
