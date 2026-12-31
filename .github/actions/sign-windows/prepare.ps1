param(
    [Parameter(Mandatory)][ValidateSet('application','installer')][string] $Kind,
    [Parameter(Mandatory)][string] $Build,
    [Parameter(Mandatory)][string] $Version
)
$ErrorActionPreference = 'Stop'
$app, $product, $expected = Get-Content -LiteralPath "$Build/signpath/Release.txt"
if ($expected -cne "$Version.0") { throw "Expected $Version.0, configured $expected" }
$source = if ($Kind -eq 'application') {
    Get-Item -LiteralPath $app
} else {
    $installers = @(Get-ChildItem -LiteralPath "$Build/packages" -Filter '*.exe' -File)
    if ($installers.Count -ne 1) { throw 'Expected exactly one NSIS installer' }
    $installers[0]
}
$info = $source.VersionInfo
if ($info.ProductName -cne $product -or $info.ProductVersion -cne $expected -or $info.FileVersion -cne $expected) {
    throw "Unexpected Windows version information on $source"
}
$stage = New-Item -ItemType Directory -Force -Path "$Build/signpath/unsigned"
Copy-Item -LiteralPath $source.FullName -Destination "$stage/$Kind.exe"
Set-Content -LiteralPath "$stage/$Kind.txt" -Value $source.FullName
"version=$expected" >> $env:GITHUB_OUTPUT
