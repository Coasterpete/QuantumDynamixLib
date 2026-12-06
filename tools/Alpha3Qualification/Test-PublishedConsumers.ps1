param(
    [Parameter(Mandatory)][string]$CandidateDirectory,
    [Parameter(Mandatory)][string]$Alpha1ConsumerDirectory,
    [Parameter(Mandatory)][string]$Alpha1FingerprintDirectory,
    [Parameter(Mandatory)][string]$Alpha2ExamplesDirectory,
    [Parameter(Mandatory)][string]$OutputDirectory
)

$ErrorActionPreference = 'Stop'
$PSNativeCommandUseErrorActionPreference = $true
$candidate = (Resolve-Path -LiteralPath $CandidateDirectory).Path
$out = (New-Item -ItemType Directory -Force $OutputDirectory).FullName

function Invoke-Consumer([string]$source, [string]$entryName, [string[]]$arguments) {
    $stage = (New-Item -ItemType Directory -Force (Join-Path $out $entryName)).FullName
    foreach ($suffix in '.dll', '.runtimeconfig.json', '.deps.json') {
        Copy-Item -LiteralPath (Join-Path $source "$entryName$suffix") -Destination $stage
    }
    foreach ($name in 'QuantumDynamixLib.dll', 'QuantumDynamix.Mathematics.dll') {
        Copy-Item -LiteralPath (Join-Path $candidate $name) -Destination $stage
        $old = Get-FileHash -LiteralPath (Join-Path $source $name)
        $new = Get-FileHash -LiteralPath (Join-Path $stage $name)
        if ($old.Hash -eq $new.Hash) {
            # An unchanged companion assembly is valid. At least the engineering DLL must differ.
            if ($name -eq 'QuantumDynamixLib.dll') { throw "Consumer $entryName did not receive a distinct candidate engineering DLL." }
        }
    }
    $entry = "$entryName.dll"
    if ((Get-FileHash -LiteralPath (Join-Path $source $entry)).Hash -ne
        (Get-FileHash -LiteralPath (Join-Path $stage $entry)).Hash) {
        throw "Precompiled consumer $entryName changed."
    }
    $baseline = @(& dotnet (Join-Path $source $entry) @arguments)
    $actual = @(& dotnet (Join-Path $stage $entry) @arguments)
    $baseline | Set-Content -Encoding utf8NoBOM -LiteralPath (Join-Path $out "$entryName-baseline.txt")
    $actual | Set-Content -Encoding utf8NoBOM -LiteralPath (Join-Path $out "$entryName-candidate.txt")
    $baseline, $actual
}

$source1 = (Resolve-Path -LiteralPath $Alpha1ConsumerDirectory).Path
$old, $new = Invoke-Consumer $source1 'Consumer' @()
if (($old -join "`n") -cne ($new -join "`n")) { throw 'Alpha 1 precompiled example output differs.' }
'Alpha 1 precompiled example matched.'

$source1Benchmark = (Resolve-Path -LiteralPath $Alpha1FingerprintDirectory).Path
$old, $new = Invoke-Consumer $source1Benchmark 'M2GeometryBenchmark' @('legacy', '2')
$oldFingerprints = $old | ConvertFrom-Csv | ForEach-Object { "$($_.operation),$($_.length_m),$($_.checksum)" }
$newFingerprints = $new | ConvertFrom-Csv | ForEach-Object { "$($_.operation),$($_.length_m),$($_.checksum)" }
if (($oldFingerprints -join "`n") -cne ($newFingerprints -join "`n")) { throw 'Alpha 1 legacy geometry fingerprints differ.' }
"Alpha 1 legacy geometry fingerprints matched ($(@($oldFingerprints).Count) rows)."

$source2 = (Resolve-Path -LiteralPath $Alpha2ExamplesDirectory).Path
foreach ($name in 'SplineAndSurface', 'TrackGeometry', 'SpatialClearance') {
    $old, $new = Invoke-Consumer (Join-Path $source2 "$name/release") $name @()
    if (($old -join "`n") -cne ($new -join "`n")) { throw "Alpha 2 precompiled example $name output differs." }
    "Alpha 2 precompiled example $name matched."
}
