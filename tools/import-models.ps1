# Makes resources/models/*.mesh from the GLB files (see THIRD_PARTY.md for where they come from).
# Only needed to change the models: the results are in the repository.
#   powershell -ExecutionPolicy Bypass -File tools\import-models.ps1 -From <folder of the GLB files>
param([Parameter(Mandatory)][string]$From, [string[]]$Only, [string]$Pictures)
$ErrorActionPreference = 'Stop'
Add-Type -Path "$PSScriptRoot\ModelImporter.cs" -ReferencedAssemblies System.Drawing, System.Web.Extensions, System.Core
$to = Join-Path (Split-Path $PSScriptRoot) 'resources\models'
New-Item -ItemType Directory -Force $to | Out-Null

# Turn: degrees around Y so that the camera looks along -Z. Scale: to metres. Rotors: x, z of each motor.
# Gamma: below 1 brightens the dark ones, else they are only a shape against the grass.
$drones = @(
    @{ Name = 'cinewhoop'; File = 'dji_avata2'; Turn = 180; Scale = 1; Centre = @(-0.00077, -0.011, 0.0236); Triangles = 9000; Gamma = 0.7
        Rotors = @(@(-0.0595, -0.0214), @(-0.0595, 0.0686), @(0.058, -0.0214), @(0.058, 0.0686)); Height = -0.0135; Reach = 0.03
        Turns = { param($i) $i.Name -match 'Object_20 ' -and [Math]::Abs($i.Size.X - 0.0681) -lt 0.002 }; Blade = 0.04 }
    @{ Name = 'cameradrone'; File = 'dji_mavic_3'; Turn = 0; Scale = 0.01; Centre = @(0, 0.9, 0.8); Triangles = 10000; Gamma = 0.75
        Rotors = @(@(-16.15, -9.83), @(16.15, -9.83), @(-12.85, 14.4), @(12.85, 14.4)); Height = 2.2; Reach = 8
        Turns = { param($i) $i.Name -match '[1-4]_\d\d_\d+/' -and [Math]::Abs($i.Middle.X) -gt 11 }; Blade = 5 }
    @{ Name = 'freestyle'; File = 'esp32-s3_3.5_fpv_quadcopter_blender'; Turn = 90; Scale = 1.43; Centre = @(0, 0.028, 0); Triangles = 10000 # 3.5" to 5"
        Rotors = @(@(-0.0585, -0.0585), @(-0.0585, 0.0585), @(0.0585, -0.0585), @(0.0585, 0.0585)); Height = 0.0242; Reach = 0.05
        Turns = { param($i) $i.Name -match '_Prop_' }; Blade = 0.03 }
    @{ Name = 'longrange'; File = 'fpv_drone'; Turn = 162.25; Scale = 0.080; Centre = @(0, -0.19, 0); Triangles = 10000; Gamma = 0.7
        Rotors = @(@(-2.09, -0.836), @(-1.22, 1.9), @(1.22, -1.9), @(2.09, 0.836)); Height = -0.0668; Reach = 0.6
        Turns = { param($i) $i.Count -eq 1280 -and $i.Name -match 'Motor_Top' }; Blade = 1 }
    @{ Name = 'racer'; File = 'racing_drone_lite_graphics_version'; Turn = 0; Scale = 0.030; Centre = @(0, 0.55, 0.48); Triangles = 10000
        Drop = { param($i) $i.Name -match 'Circle\.00[2-5]/' } # discs with a picture of blades: the mod draws real ones
        Rotors = @(@(-3.47, -2.22), @(-3.47, 3.18), @(3.47, -2.22), @(3.47, 3.18)); Height = 0.93; Reach = 1
        Turns = { param($i) $false }; Blade = 1 }
    @{ Name = 'mada'; File = 'Mada3D_V4'; Turn = 180; Scale = 0.13; Centre = @(-0.012, 0.044, -0.380); Triangles = 12000; Gamma = 0.8
        Rotors = @(); Holes = $true; Gather = 0.0011 }
)
foreach ($d in $drones) {
    if ($Only -and $d.Name -notin $Only) { continue }
    if ($d.Holes -and -not (Test-Path (Join-Path $From "$($d.File).glb"))) { continue }
    [ModelImporter]::Holes = [bool]$d.Holes
    $model = New-Object ModelImporter (Join-Path $From "$($d.File).glb")
    if ($d.Drop) { foreach ($i in $model.Islands) { if (& $d.Drop $i) { $i.Removed = $true } } }
    $ways = @()
    foreach ($r in $d.Rotors) {
        foreach ($i in $model.Islands) {
            if ([Math]::Abs($i.Middle.X - $r[0]) -lt $d.Reach -and [Math]::Abs($i.Middle.Z - $r[1]) -lt $d.Reach -and (& $d.Turns $i)) {
                $i.Prop = $ways.Count
                $i.Blade = [Math]::Max($i.Size.X, $i.Size.Z) -gt $d.Blade
            }
        }
        $model.PropCentres.Add((New-Object V3 $r[0], $d.Height, $r[1]))
        $ways += $(if (($r[0] -gt $d.Centre[0]) -eq ($r[1] -gt $d.Centre[2])) { 1 } else { -1 })
    }
    $model.ApplyIslands()
    if ($d.Gamma) { $model.Brighten($d.Gamma) }
    $model.Place((New-Object V3 $d.Centre), $d.Turn, $d.Scale)
    if ($d.Holes) { $model.FillHoles() }
    $all = $model.Tris.Count
    if ($d.Gather) { $model.Gather($d.Gather) }
    $hidden = $model.RemoveHidden(90, 1400)
    $model.Simplify($d.Triangles)
    $saved = $model.Save((Join-Path $to "$($d.Name).mesh"), $ways)
    "$($d.Name): $all triangles, $hidden never seen, now $saved. $($model.Credit)"
    if ($Pictures) { $model.Sheet(640, $false).Save((Join-Path $Pictures "$($d.Name).png")) }
}
