param(
    [string]$Build = 'build/stable',
    [ValidateSet('All', 'District', 'Outer', 'Workshop')]
    [string]$Group = 'All'
)

# Use cached DEM and vector tiles only. Start a fresh scene for each
# camera so a previous successful result cannot mask a broken window.
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path -LiteralPath $Build).Path
$exe = Join-Path $root 'Release/route_ground_tests.exe'
$logs = Join-Path $root 'route-replays'
New-Item -ItemType Directory -Force -Path $logs | Out-Null
$district = @(
    '47.46780 19.07400'
    '47.46840 19.07520'
    '47.46805 19.07505'
    '47.46780 19.07520'
    '47.46785 19.07525'
    '47.46775 19.07515'
    '47.46780 19.07480'
    '47.46750 19.07520'
    '47.46790 19.07550'
    '47.46720 19.07520'
    '47.46780 19.07640'
    '47.46830 19.07600'
    '47.46830 19.07440'
    '47.46730 19.07600'
    '47.46730 19.07440'
    '47.46865 19.07565'
    '47.46700 19.07575'
    '47.46775 19.07700'
    '47.46775 19.07340'
    '47.46755 19.07580'
    '47.46750 19.07470'
    '47.46815 19.07575'
)
$outer = @(
    '47.4692 19.0752'
    '47.4692 19.0769'
    '47.4692 19.0735'
    '47.4664 19.0752'
    '47.4664 19.0769'
    '47.4664 19.0735'
    '47.4678 19.0775'
    '47.4678 19.0729'
    '47.4700 19.0752'
    '47.4656 19.0752'
    '47.4678 19.0786'
    '47.4678 19.0718'
)
$workshop = @(
    '47.43300 19.04300'
    '47.43350 19.04250'
    '47.43250 19.04350'
    '47.43330 19.04370'
    '47.43380 19.04300'
    '47.43300 19.04180'
    '47.43300 19.04420'
    '47.43220 19.04300'
    '47.43320 19.04220'
)

function Test-RouteWindow([string]$Tiles, [string]$Camera, [string]$Mode = '--workshop') {
    $params = @($Mode, (Join-Path $root $Tiles))
    if ($Camera) { $params += $Camera.Split(' ') }
    $label = ($Tiles + $Mode + '-' + $Camera).TrimEnd('-').Replace(' ', '-')
    $log = Join-Path $logs "$label.log"
    & $exe @params *> $log
    $code = $LASTEXITCODE
    $counts = (Select-String -Path $log -Pattern '^Workshop ways').Line
    if ($code -ne 0 -or !$counts -or (Select-String -Quiet -Path $log -Pattern '^Incomplete curve')) {
        Write-Warning "Check $log"
        $script:failures++
    } else {
        Write-Output "$label  $counts"
    }
}

$script:failures = 0
$original = $env:ENGINE_TEST_ROUTE_TRACE
try {
    $env:ENGINE_TEST_ROUTE_TRACE = '1'
    if ($Group -in 'All', 'District') {
        foreach ($point in $district) { Test-RouteWindow 'route-474678' $point }
    }
    if ($Group -in 'All', 'Outer') {
        foreach ($point in $outer) { Test-RouteWindow 'route-474678' $point }
    }
    if ($Group -in 'All', 'Workshop') {
        foreach ($point in $workshop) { Test-RouteWindow 'route-local' $point }
        Test-RouteWindow 'route-local' ''
        Test-RouteWindow 'route-local' '' '--workshop-default'
    }
} finally {
    $env:ENGINE_TEST_ROUTE_TRACE = $original
}
if ($failures) { throw "$failures incomplete route replays" }
