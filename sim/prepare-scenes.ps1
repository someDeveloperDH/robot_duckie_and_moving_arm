$ErrorActionPreference = 'Stop'
$source = Join-Path (Split-Path $PSScriptRoot -Parent) 'Duckiebot_SO101.usd'
$expectedSource = 'f2b481510675821baa0ba24859fefc5cfb328b51'
if ((git hash-object -- $source) -ne $expectedSource) {
    throw "The repository's root Duckiebot_SO101.usd does not match the scene revision expected by these demos."
}

$scenes = [ordered]@{
    'Duckiebot_SO101.usd' = '77fe40af3c6a7b65bd587d82798508341c42b34b'
    'Duckiebot_SO101_GraspGrip.usd' = 'a81404d7ab6e03f3ca393b871da56551acbe929c'
}
$scratch = Join-Path ([IO.Path]::GetTempPath()) ('duckie-scene-' + [Guid]::NewGuid())
New-Item -ItemType Directory -Path $scratch | Out-Null
$workingScene = Join-Path $scratch 'scene.usd'
$workingPatch = Join-Path $scratch 'scene.patch'
Push-Location $scratch
try {
    foreach ($scene in $scenes.Keys) {
        $destination = Join-Path $PSScriptRoot $scene
        if (Test-Path -LiteralPath $destination) {
            if ((git hash-object -- $destination) -ne $scenes[$scene]) {
                throw "Existing scene differs from the verified demo. Move it aside before preparing: $destination"
            }
            continue
        }
        Copy-Item -LiteralPath $source -Destination $workingScene -Force
        $patch = [IO.File]::ReadAllText((Join-Path $PSScriptRoot "$scene.patch"))
        [IO.File]::WriteAllText($workingPatch, $patch.TrimEnd("`r", "`n") + "`n`n")
        git apply --binary $workingPatch
        if ($LASTEXITCODE -ne 0 -or (git hash-object -- $workingScene) -ne $scenes[$scene]) {
            throw "Could not reconstruct the verified demo scene: $scene"
        }
        Copy-Item -LiteralPath $workingScene -Destination $destination
        Write-Output "Prepared $scene"
    }
} finally {
    Pop-Location
    if (Test-Path -LiteralPath $workingScene) { Remove-Item -LiteralPath $workingScene }
    if (Test-Path -LiteralPath $workingPatch) { Remove-Item -LiteralPath $workingPatch }
    Remove-Item -LiteralPath $scratch
}
