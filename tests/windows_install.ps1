# Run on a disposable Windows runner without the build SDK on PATH.
$ErrorActionPreference = 'Stop'
if ($env:RUNNER_ENVIRONMENT -ne 'github-hosted') { throw 'Expected a GitHub-hosted runner' }
foreach ($checksum in Get-ChildItem *.sha256) {
    $expected = ((Get-Content $checksum.FullName -Raw) -split '\s+')[0]
    if ((Get-FileHash $checksum.BaseName).Hash -ne $expected) { throw "Checksum mismatch for $checksum" }
}
function Test-Installation([string] $root) {
    $binary = Join-Path $root 'bin\CombustionEngineModel.exe'
    & $binary --check-install
    if ($LASTEXITCODE -ne 0) { throw "Launch failed for $binary" }
}

$unpacked = Join-Path $env:RUNNER_TEMP 'portable files'
Expand-Archive -LiteralPath (Get-Item *.zip).FullName -DestinationPath $unpacked
Test-Installation (Get-Item "$unpacked\CombustionEngineModel-*").FullName

$target = Join-Path $env:RUNNER_TEMP 'installed files'
if (Test-Path $target) { throw "Already installed in $target" }
$setup = Start-Process -FilePath (Get-Item *.exe).FullName -ArgumentList "/S /D=$target" -PassThru -Wait
if ($setup.ExitCode -ne 0) { throw 'NSIS installation failed' }
Test-Installation $target
$remove = Start-Process -FilePath "$target\Uninstall.exe" -ArgumentList "/S _?=$target" -PassThru -Wait
if ($remove.ExitCode -ne 0 -or (Test-Path "$target\bin\CombustionEngineModel.exe") -or
    (Test-Path "$target\share\CombustionEngineModel\engines\v8.xml")) { throw 'NSIS uninstall failed' }
