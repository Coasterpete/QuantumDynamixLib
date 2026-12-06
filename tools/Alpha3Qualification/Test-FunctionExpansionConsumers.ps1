param(
    [Parameter(Mandatory)][string]$CandidateDirectory,
    [Parameter(Mandatory)][string]$OutputDirectory
)

$ErrorActionPreference = 'Stop'
$PSNativeCommandUseErrorActionPreference = $true
$repository = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../..')).Path
$published = Join-Path $repository 'artifacts/alpha3-release'
$candidate = (Resolve-Path -LiteralPath $CandidateDirectory).Path
$output = (New-Item -ItemType Directory -Force $OutputDirectory).FullName
$assemblies = 'QuantumDynamixLib.dll', 'QuantumDynamix.Mathematics.dll'

function Compare-Consumer($source, $name, $arguments = @()) {
    $destination = (New-Item -ItemType Directory -Force (Join-Path $output $name)).FullName
    foreach ($file in $assemblies) {
        Copy-Item -LiteralPath (Join-Path $candidate $file) -Destination $destination
        if ((Get-FileHash (Join-Path $source $file)).Hash -eq (Get-FileHash (Join-Path $destination $file)).Hash) {
            throw "The consumer did not receive a different candidate for $file."
        }
    }
    foreach ($suffix in '.dll', '.deps.json', '.runtimeconfig.json') {
        Copy-Item -LiteralPath (Join-Path $source "$name$suffix") -Destination $destination
    }
    $oldEntry = Join-Path $source "$name.dll"
    $newEntry = Join-Path $destination "$name.dll"
    if ((Get-FileHash -LiteralPath $oldEntry).Hash -ne (Get-FileHash -LiteralPath $newEntry).Hash) {
        throw "The precompiled entry assembly changed for $name."
    }
    $baseline = @(& dotnet $oldEntry @arguments)
    $actual = @(& dotnet $newEntry @arguments)
    if ($name -eq 'M2GeometryBenchmark') {
        $baseline = $baseline | ConvertFrom-Csv | ForEach-Object { "$($_.operation),$($_.length_m),$($_.checksum)" }
        $actual = $actual | ConvertFrom-Csv | ForEach-Object { "$($_.operation),$($_.length_m),$($_.checksum)" }
        if (@($baseline).Count -ne 10) { throw 'Expected ten legacy geometry fingerprint rows.' }
    }
    if (($baseline -join "`n") -cne ($actual -join "`n")) { throw "Output differs for $name." }
    "$name matched ($(@($actual).Count) output rows)."
}

foreach ($name in 'Consumer', 'SplineAndSurface', 'TrackGeometry', 'SpatialClearance') {
    Compare-Consumer (Join-Path $published "published-consumers/$name") $name
}
Compare-Consumer (Join-Path $published 'published-consumers/M2GeometryBenchmark') 'M2GeometryBenchmark' @('legacy', '2')
foreach ($number in 1..12) {
    $name = 'Example{0:D2}' -f $number
    Compare-Consumer (Join-Path $published "extracted/examples/$name/bin/Release/net10.0") $name
}
