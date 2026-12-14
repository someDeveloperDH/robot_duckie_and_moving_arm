$ErrorActionPreference = 'Stop'
$repo = Split-Path $PSScriptRoot -Parent
$source = Join-Path $repo 'Duckiebot_SO101.usd'
$sourceCommit = '0b4fe0bcb17feffcc4ac85701041667d6792a4e2'
$expectedSource = 'f2b481510675821baa0ba24859fefc5cfb328b51'

$scenes = [ordered]@{
    'Duckiebot_SO101.usd' = '77fe40af3c6a7b65bd587d82798508341c42b34b'
    'Duckiebot_SO101_GraspGrip.usd' = 'a81404d7ab6e03f3ca393b871da56551acbe929c'
}
$scratch = Join-Path ([IO.Path]::GetTempPath()) ('duckie-scene-' + [Guid]::NewGuid())
New-Item -ItemType Directory -Path $scratch | Out-Null
$workingScene = Join-Path $scratch 'scene.usd'
$workingPatch = Join-Path $scratch 'scene.patch'
$sourceZip = Join-Path $scratch 'source.zip'
$archivedSource = Join-Path $scratch 'Duckiebot_SO101.usd'
Push-Location $scratch
try {
    if ((git hash-object -- $source) -ne $expectedSource) {
        # The root scene evolves independently of the verified demo scene patches.
        git -C $repo archive --format=zip "--output=$sourceZip" $sourceCommit Duckiebot_SO101.usd
        if ($LASTEXITCODE -ne 0) {
            throw "Could not read the demo base revision. Use a full clone of this repository."
        }
        Expand-Archive -LiteralPath $sourceZip -DestinationPath $scratch
        if ((git hash-object -- $archivedSource) -ne $expectedSource) {
            throw "The archived base scene does not match the verified demo revision."
        }
        $source = $archivedSource
    }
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
        $patch = $patch.Replace("`r`n", "`n")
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
    if (Test-Path -LiteralPath $sourceZip) { Remove-Item -LiteralPath $sourceZip }
    if (Test-Path -LiteralPath $archivedSource) { Remove-Item -LiteralPath $archivedSource }
    Remove-Item -LiteralPath $scratch
}
