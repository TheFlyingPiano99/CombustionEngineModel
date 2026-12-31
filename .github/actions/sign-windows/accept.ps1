param(
    [Parameter(Mandatory)][ValidateSet('application','installer')][string] $Kind,
    [Parameter(Mandatory)][string] $Build,
    [Parameter(Mandatory)][string] $Publisher
)
$ErrorActionPreference = 'Stop'
$signed = Get-Item -LiteralPath "$Build/signpath/signed-$Kind/$Kind.exe"
$source = Get-Content -LiteralPath "$Build/signpath/unsigned/$Kind.txt"
$signature = Get-AuthenticodeSignature -LiteralPath $signed.FullName
if ($signature.Status -ne 'Valid' -or $signature.SignatureType -ne 'Authenticode' -or
    !$signature.TimeStamperCertificate -or $signature.SignerCertificate.GetNameInfo('SimpleName', $false) -cne $Publisher) {
    throw "Missing or unexpected timestamped Authenticode signature on $Kind"
}
$original = (Get-Item -LiteralPath $source).VersionInfo
foreach ($key in 'ProductName','ProductVersion','FileVersion','FileDescription','OriginalFilename') {
    if ($signed.VersionInfo.$key -cne $original.$key) { throw "Signed $Kind changed $key" }
}
Copy-Item -LiteralPath $signed.FullName -Destination $source -Force
if ($Kind -eq 'installer') {
    # CPack calculated this before the installer signature was appended.
    $hash = (Get-FileHash -LiteralPath $source -Algorithm SHA256).Hash.ToLowerInvariant()
    Set-Content -LiteralPath "$source.sha256" -Encoding ascii -Value "$hash  $([IO.Path]::GetFileName($source))"
}
