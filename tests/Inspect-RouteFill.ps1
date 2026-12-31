# Offline diagnostic canvas capture. Uses the identical packed mesh and
# projected workshop triangles checked in route_ground_tests.
param([string]$Build = 'build/stable')
$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.Drawing
$prefix = Join-Path (Resolve-Path $Build) "fill"
& (Join-Path $Build "Release/route_ground_tests.exe") $prefix
if ($LASTEXITCODE -ne 0) { throw 'Route ground checks failed' }
foreach ($pose in 'top', 'side') {
    $stream = [IO.BinaryReader]::new([IO.File]::OpenRead("$prefix-$pose.bin"))
    $bitmap = [Drawing.Bitmap]::new(1280,800)
    $canvas = [Drawing.Graphics]::FromImage($bitmap)
    $brush = [Drawing.SolidBrush]::new([Drawing.Color]::White)
    $points = [Drawing.PointF[]]::new(3)
    try {
        $canvas.Clear([Drawing.Color]::FromArgb(19,31,43))
        $canvas.SmoothingMode = 'AntiAlias'
        while ($stream.BaseStream.Position -lt $stream.BaseStream.Length) {
            for ($i=0; $i -lt 3; ++$i) {
                $points[$i] = [Drawing.PointF]::new($stream.ReadSingle(), $stream.ReadSingle())
                $rgba = $stream.ReadBytes(4)
            }
            $brush.Color = [Drawing.Color]::FromArgb($rgba[3],$rgba[0],$rgba[1],$rgba[2])
            $canvas.FillPolygon($brush,$points)
        }
        $bitmap.Save("$prefix-$pose.png",[Drawing.Imaging.ImageFormat]::Png)
        Write-Output "$prefix-$pose.png"
    } finally {
        $brush.Dispose()
        $canvas.Dispose()
        $bitmap.Dispose()
        $stream.Dispose()
    }
}
