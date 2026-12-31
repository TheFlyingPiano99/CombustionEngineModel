# Local verification stops before running the installer or uninstaller.
param([switch] $PortableOnly)
$ErrorActionPreference = 'Stop'
if (!$PortableOnly -and $env:RUNNER_ENVIRONMENT -ne 'github-hosted') { throw 'Expected a GitHub-hosted runner' }
$installer = Get-Item *.exe
$portable = Get-Item *.zip
if (@($installer).Count -ne 1 -or @($portable).Count -ne 1) { throw 'Expected one EXE and one ZIP' }
foreach ($file in $installer, $portable) {
    $expected = ((Get-Content -LiteralPath "$($file.FullName).sha256" -Raw) -split '\s+')[0]
    if ((Get-FileHash -LiteralPath $file.FullName).Hash -ne $expected) { throw "Checksum mismatch for $file" }
}
function Test-ReleaseFile([string] $path) {
    $info = (Get-Item -LiteralPath $path).VersionInfo
    if (!$info.ProductName -or $info.ProductName -cne $installer.VersionInfo.ProductName -or
        $info.ProductVersion -cne $installer.VersionInfo.ProductVersion -or $info.FileVersion -cne $info.ProductVersion -or
        ($env:VERSION -and $info.ProductVersion -cne "$env:VERSION.0")) {
        throw "Unmatched Windows product metadata on $path"
    }
    if ($env:VERIFY_SIGNING -ne 'true') { return }
    $sig = Get-AuthenticodeSignature -LiteralPath $path
    if ($sig.Status -ne 'Valid' -or $sig.SignatureType -ne 'Authenticode' -or !$sig.TimeStamperCertificate) {
        throw "Invalid release signature on $path"
    }
}
Test-ReleaseFile $installer.FullName
function Test-Installation([string] $root) {
    $apps = @(Get-ChildItem -LiteralPath (Join-Path $root 'bin') -Filter '*.exe' -File)
    if ($apps.Count -ne 1) { throw "Expected one workshop executable in $root" }
    $binary = $apps[0].FullName
    if ($apps[0].Name -cne 'PassingThrough.exe' -or $apps[0].VersionInfo.OriginalFilename -cne $apps[0].Name) {
        throw "Unexpected application filename or version resource on $binary"
    }
    Test-ReleaseFile $binary
    & $binary --check-install
    if ($LASTEXITCODE -ne 0) { throw "Launch failed for $binary" }
}

$unpacked = Join-Path ([IO.Path]::GetTempPath()) "portable files $([guid]::NewGuid())"
Expand-Archive -LiteralPath $portable.FullName -DestinationPath $unpacked
$portableRoot = Join-Path $unpacked $portable.BaseName
Test-Installation $portableRoot
if ($PortableOnly) {
    Write-Output "Verified portable installation at $portableRoot"
    return
}

$target = Join-Path $env:RUNNER_TEMP 'installed files'
if (Test-Path $target) { throw "Already installed in $target" }
$setup = Start-Process -FilePath $installer.FullName -ArgumentList "/S /D=$target" -PassThru -Wait
if ($setup.ExitCode -ne 0) { throw 'NSIS installation failed' }
Test-Installation $target
$installed = Get-Item "$target\bin\*.exe"
if ((Get-FileHash $installed.FullName).Hash -ne (Get-FileHash "$portableRoot\bin\*.exe").Hash) {
    throw 'The ZIP and NSIS installer contain different application binaries'
}
$remove = Start-Process -FilePath "$target\Uninstall.exe" -ArgumentList "/S _?=$target" -PassThru -Wait
if ($remove.ExitCode -ne 0 -or (Test-Path -LiteralPath $installed.FullName) -or
    (Test-Path "$target\share\*\engines\v8.xml")) { throw 'NSIS uninstall failed' }
