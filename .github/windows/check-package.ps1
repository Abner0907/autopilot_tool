param([Parameter(Mandatory)][string] $PackageDir)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path $PackageDir).Path
foreach ($name in 'Athena.exe', 'AthenaCalibration.exe', 'Qt6Core.dll', 'platforms/qwindows.dll', 'platforms/qoffscreen.dll') {
    if (!(Test-Path -LiteralPath "$root/$name" -PathType Leaf)) { throw "Missing $name" }
}

# No development Qt kit or vcpkg DLLs may rescue an incomplete archive.
$env:PATH = "$env:SystemRoot\System32;$env:SystemRoot"
$env:QT_PLUGIN_PATH = $null
$env:QT_QPA_PLATFORM_PLUGIN_PATH = $null
$env:QT_QPA_PLATFORM = 'offscreen'
$temp = New-Item -ItemType Directory -Path (Join-Path $env:RUNNER_TEMP ([guid]::NewGuid()))
Push-Location $temp.FullName
try {
    $request = @{ action = 'rig'; config = ':/config/octopus_rig.yaml'; temp = $temp.FullName } | ConvertTo-Json -Compress
    $output = $request | & "$root/AthenaCalibration.exe" --worker
    if ($LASTEXITCODE) { throw "Calibration worker failed ($LASTEXITCODE)" }
    $reply = $output | Where-Object { $_ -like '@athena *' } | Select-Object -Last 1
    if (!$reply) { throw 'Missing calibration worker response' }
    $rig = $reply.Substring(8) | ConvertFrom-Json
    if ($rig.cameras.Count -ne 4 -or $rig.pairs.Count -ne 2) { throw 'Invalid embedded stereo rig' }
    Write-Host 'Packaged calibration worker loaded all four cameras and both stereo pairs.'
} finally {
    Pop-Location
}
