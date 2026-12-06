param(
    [Parameter(Mandatory)][ValidatePattern('^[a-zA-Z0-9_-]+$')][string]$Label,
    [ValidateSet('Build', 'Run', 'Both')][string]$Step = 'Both',
    [ValidateSet('Timing', 'Counts')][string]$Mode = 'Timing',
    [ValidateSet('distance', 'time', 'accelerating', 'varying', 'batch', 'preview')][string[]]$Fixtures = @('distance', 'time', 'accelerating'),
    [ValidateRange(1, 30)][int]$Runs = 5
)

$ErrorActionPreference = 'Stop'
$repo = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$destination = Join-Path $repo "artifacts/m1/$Label/$Mode"

function Add-ProbeSource([string]$relative, [string]$pattern, [string]$replacement) {
    $original = Join-Path $repo $relative
    $contents = [System.IO.File]::ReadAllText($original)
    if ([regex]::Matches($contents, $pattern).Count -ne 1) {
        throw "Expected precisely one instrumentation point in $relative"
    }
    $modified = Join-Path $destination ([System.IO.Path]::GetFileName($relative))
    [System.IO.File]::WriteAllText($modified, [regex]::Replace($contents, $pattern, $replacement))
    $escaped = [System.Security.SecurityElement]::Escape($modified)
    return "    <Compile Remove=`"$relative`" /><Compile Include=`"$escaped`" />"
}

Push-Location $repo
try {
    if ($Step -ne 'Run') {
        $null = New-Item -ItemType Directory -Force $destination
        $items = @(
            Add-ProbeSource 'QuantumDynamix.FVD/HeartlineFitVerification.cs' '(internal bool Verify\(ref int samples\)\s*\{)' "`$1`n        using var measurement = M1Probe.MeasureVerification();"
        )
        if ($Fixtures -contains 'preview') {
            $experiment = Join-Path $destination 'PreviewExperiment.cs'
            Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'PreviewExperiment.cs.txt') -Destination $experiment
            $experiment = [System.Security.SecurityElement]::Escape($experiment)
            $items += "    <Compile Include=`"$experiment`" />"
        }
        if ($Mode -eq 'Counts') {
            $items += Add-ProbeSource 'QuantumDynamix.Math/Numerics/AdaptiveGaussKronrod.cs' '(return new\(result.Value, result.EstimatedAbsoluteError, result.Evaluations, result.Subintervals\);)' "M1Probe.Count(0, result.Evaluations);`n            `$1"
            $definition = 'QuantumDynamix.Splines/SplineDefinition.cs'
            if (Select-String -LiteralPath $definition -Pattern 'internal int EvaluateBasisInto' -Quiet) {
                $items += Add-ProbeSource $definition '(internal int EvaluateBasisInto[^\r\n]+) =>\s*(SplineBasis\.Evaluate\(knots, scaledWeights, Degree, parameter,\s+side == EvaluationSide.Left, derivativeOrder, values\);)' "`$1`n    {`n        M1Probe.Count(1);`n        return `$2`n    }"
            }
            else {
                $items += Add-ProbeSource $definition '(SplineBasis\.Evaluate\(knots, scaledWeights, Degree, parameter,\s+side == EvaluationSide.Left, derivativeOrder, values\);)' "`$1`n        M1Probe.Count(1);"
            }
            $items += Add-ProbeSource 'QuantumDynamix.Track/LongitudinalTrajectory.Distance.cs' '(?s)(\n            Accumulated elapsedTime = prefix.ElapsedTime.Add\(timeChange.Value\);)(.*?)(\n                    value = value.Add\(change.Value\);)' "`n            M1Probe.Count(3, timeChange.Evaluations);`$1`$2`n                    M1Probe.Count(2, change.Evaluations);`$3"
        }
        $probeFile = Join-Path $destination 'Probe.cs'
        Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'Probe.cs.txt') -Destination $probeFile
        $countSymbol = if ($Mode -eq 'Counts') { 'M1_COUNT' } else { '' }
        $probeFile = [System.Security.SecurityElement]::Escape($probeFile)
        $targets = Join-Path $destination 'Instrument.targets'
        @"
<Project>
  <PropertyGroup Condition="'`$(MSBuildProjectName)' == 'QuantumDynamixLib'">
    <DefineConstants>`$(DefineConstants);$countSymbol</DefineConstants>
  </PropertyGroup>
  <ItemGroup Condition="'`$(MSBuildProjectName)' == 'QuantumDynamixLib'">
$($items -join "`n")
    <Compile Include="$probeFile" />
  </ItemGroup>
</Project>
"@ | Set-Content -LiteralPath $targets
        dotnet build QuantumDynamixLib.csproj -c Release --artifacts-path "$destination/sdk" "-p:CustomAfterMicrosoftCommonTargets=$targets" -v quiet
        if ($LASTEXITCODE -ne 0) { throw 'Benchmark SDK build failed' }
        dotnet build "$PSScriptRoot/M1Benchmark.csproj" -c Release --artifacts-path "$destination/runner" "-p:SdkBinaries=$destination/sdk/bin/QuantumDynamixLib/release" -v quiet
        if ($LASTEXITCODE -ne 0) { throw 'Benchmark consumer build failed' }
    }
    if ($Step -ne 'Build') {
        foreach ($fixture in $Fixtures) {
            dotnet "$destination/runner/bin/M1Benchmark/release/M1Benchmark.dll" $fixture $Runs
            if ($LASTEXITCODE -ne 0) { throw "Benchmark failed for $fixture" }
        }
    }
}
finally { Pop-Location }
