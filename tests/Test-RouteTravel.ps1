param(
    [string]$Build="$PSScriptRoot/../build/route-review/Release",
    [string]$Destination="47.4678,19.0752"
)
$ErrorActionPreference='Stop'
$app=(Resolve-Path "$Build/CombustionEngineModel.exe").Path
$output=Split-Path (Split-Path $app -Parent) -Parent
$log=Join-Path $output 'travel.err'
$settings=@{
    ENGINE_TEST_WORKSHOP_COMPARE='routes'
    ENGINE_TEST_ROUTE_TRAVEL=$Destination
    ENGINE_TEST_ROUTE_MENU='1'
    ENGINE_TEST_ROUTE_TRACE='1'
    ENGINE_TEST_ROUTE_TIMINGS='1'
    VK_INSTANCE_LAYERS='VK_LAYER_KHRONOS_validation'
    VK_LAYER_ENABLES='VK_VALIDATION_FEATURE_ENABLE_SYNCHRONIZATION_VALIDATION_EXT'
}
$previous=@{}
try {
    foreach($key in $settings.Keys) {
        $previous[$key]=[Environment]::GetEnvironmentVariable($key)
        [Environment]::SetEnvironmentVariable($key,$settings[$key])
    }
    & $app --engine-baseline --debug-fps > (Join-Path $output 'travel.csv') 2> $log
    if($LASTEXITCODE) {throw "Travel failed. See $log"}
} finally {
    foreach($key in $previous.Keys) {
        [Environment]::SetEnvironmentVariable($key,$previous[$key])
    }
}
$lines=Get-Content $log
if($lines -match 'Validation Error|VUID-|ErrorDeviceLost|SYNC-HAZARD|^Failure ') {
    throw "Route or graphics failure. See $log"
}
$lean=[bool]($lines -match '^\[route-cache\] lean=1')
$menu=$lines -match '^\[route-menu\].*radius=750 traffic=1'
if(!$menu) {throw "Menu did not preload geometry and traffic. See $log"}
$menu
$destinationFrames=@($lines | Select-Object -Skip ([array]::IndexOf($lines,$menu[0])+1) | Where-Object {
    $_ -match '^\[travel\] t=([\d.]+)' -and [double]$Matches[1] -ge 12
})
# The dense travel fixture has a long enough local solve to observe
# intermediate results. The sliced-upload unit test covers faster jobs.
if($Destination -eq '47.4678,19.0752') {
    $early=@($lines | Where-Object {
        $_ -match '^\[stage-ready\] t=([\d.]+).*active=0$' -and [double]$Matches[1] -ge 12
    })
    # Independent cached tiles can supply fill before the combined
    # outline is ready. Require an actual early GPU upload at destination.
    $afterDeparture=$lines | Select-Object -Skip ([array]::IndexOf($lines,$destinationFrames[0])+1)
    $localUpload=$afterDeparture -match '^\[cell-upload\] .*bytes=[1-9]\d* '
    if(!$localUpload) {throw "No destination geometry tile uploaded. See $log"}
    $localUpload | Select-Object -First 1
    $patterns=if($lean){'curves=1 local=0','volumes=0 sharp=0 rounded=1 fill=0'}else{
        'curves=1 local=0','volumes=1 sharp=1 rounded=1','fill=1'
    }
    foreach($pattern in $patterns) {
        $ready=$early -match $pattern
        if(!$ready) {throw "Missing early F8 results matching $pattern. See $log"}
        $ready | Select-Object -First 1
    }
}
# A distant district must not be presented as the current camera window.
if($destinationFrames -match 'active=1 current=0 .*status=pending') {throw "Old area still displayed. See $log"}
$modes=if($lean){1,4,6,7,0}else{1,2,3,4,5,6,7,0}
foreach($mode in $modes) {
    $inspection=if($mode){'[1-9]\d*'}else{'0'}
    $frames=$destinationFrames -match "mode=$mode .*active=1 current=1 faces=[1-9]\d* inspection=$inspection status=ready radius=750"
    if(!$frames) {throw "No destination frame in mode $mode. See $log"}
    $frames | Select-Object -First 1
}
