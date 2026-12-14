# Render every printable platform part to STL, render previews, and pack 3MF plates on Windows.
$ErrorActionPreference = "Stop"
$dir = Split-Path -Parent $MyInvocation.MyCommand.Path
$scad = Join-Path $dir "llts_platform.scad"
$stlDir = Join-Path $dir "stl"
New-Item -ItemType Directory -Force -Path $stlDir | Out-Null

$exe = "C:\Program Files\OpenSCAD\openscad.exe"
if (-not (Test-Path $exe)) { $exe = (Get-Command openscad).Source }

foreach ($p in @("platform", "test_clips", "test_footprints")) {
    Write-Host "Rendering $p.stl ..."
    $out = Join-Path $stlDir "$p.stl"
    $proc = Start-Process -FilePath $exe -ArgumentList @("-o", $out, "-D", "part=\`"$p\`"", $scad) -Wait -PassThru -NoNewWindow
    if ($proc.ExitCode -ne 0) { throw "OpenSCAD failed on $p (exit $($proc.ExitCode))" }
}

$previews = @(
    @("preview_assembly.png", "1200,900", "15,-85,20,55,0,32,520", "assembly"),
    @("preview_top.png",      "1200,900", "15,-85,0,0,0,0,500",    "assembly"),
    @("preview_platform.png", "1200,900", "15,-85,10,50,0,35,480", "platform"),
    @("preview_clips.png",    "1000,750", "57,14,10,55,0,30,170",  "test_clips")
)
foreach ($pv in $previews) {
    Write-Host "Rendering $($pv[0]) ..."
    $out = Join-Path $dir $pv[0]
    $proc = Start-Process -FilePath $exe -ArgumentList @("-o", $out, "--imgsize=$($pv[1])", "--camera=$($pv[2])", "-D", "part=\`"$($pv[3])\`"", $scad) -Wait -PassThru -NoNewWindow
    if ($proc.ExitCode -ne 0) { throw "OpenSCAD failed on $($pv[0])" }
}

python (Join-Path $dir "make_3mf.py")
