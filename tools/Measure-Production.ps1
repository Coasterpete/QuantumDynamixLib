# PowerShell 7, run from the SDK checkout. Use a new output directory for each pass.
param(
    [Parameter(Mandatory)][string]$Sdk,
    [Parameter(Mandatory)][string]$Output,
    [int]$ColdProcesses = 20,
    [int]$Warm = 30,
    [switch]$DefaultTiering
)
$ErrorActionPreference = 'Stop'
$PSNativeCommandUseErrorActionPreference = $true
$pair = (Resolve-Path -LiteralPath $Sdk).Path
$r = (New-Item -ItemType Directory $Output).FullName
$proc = Get-Process -Id $PID
$mask = $proc.ProcessorAffinity
$tiering = $env:DOTNET_TieredCompilation
try {
    Get-CimInstance Win32_Processor | Select-Object Name, NumberOfLogicalProcessors > "$r/host.txt"
    powercfg /getactivescheme >> "$r/host.txt"
    dotnet --info >> "$r/host.txt"
    Get-FileHash "$pair/*.dll" | Export-Csv "$r/hashes.csv"
    foreach ($name in 'EngineeringConsumer','BetaQualification','M2GeometryBenchmark') {
        dotnet build "tools/$name" -c Release --artifacts-path "$r/build" "-p:SdkDirectory=$pair" "-p:SdkBinaries=$pair" -p:Alpha3Api=true -p:M4Api=true > "$r/$name.log"
        foreach ($file in Get-ChildItem "$pair/Quantum*.dll") {
            $copy = "$r/build/bin/$name/release/$($file.Name)"
            if ((Get-FileHash $copy).Hash -ne (Get-FileHash $file).Hash) { throw "Mismatch at $copy" }
        }
    }
    $proc.ProcessorAffinity = [IntPtr]1
    $env:DOTNET_TieredCompilation = if ($DefaultTiering) { $null } else { '0' }
    "CPU 0, DOTNET_TieredCompilation=$env:DOTNET_TieredCompilation" >> "$r/host.txt"
    $preview = "$r/build/bin/BetaQualification/release/BetaQualification.dll"
    $consumer = "$r/build/bin/EngineeringConsumer/release/EngineeringConsumer.dll"
    dotnet $preview smoke > "$r/smoke.log"
    foreach ($d in 'Distance','Time') {
        for ($i = 1; $i -le $ColdProcesses; $i++) {
            dotnet $preview first 1 $d > "$r/$d-first-$i.csv" 2>> "$r/$d-first.log"
        }
        if ($ColdProcesses -gt 0) {
            foreach ($row in Import-Csv (Get-ChildItem "$r/$d-first-*.csv").FullName) {
                if ($row.status -ne 'Complete' -or [int]$row.failed_queries) { throw "Incomplete first $d" }
            }
        }
        foreach ($mode in 'preview','mixed','fit') {
            $count = switch ($mode) { 'preview' { $Warm } 'mixed' { 12 } 'fit' { 7 } }
            dotnet $preview $mode $count $d > "$r/$d-$mode.csv" 2> "$r/$d-$mode.log"
            foreach ($row in Import-Csv "$r/$d-$mode.csv") {
                if ($row.status -ne 'Complete' -or [int]$row.failed_queries) { throw "Incomplete $mode $d" }
            }
        }
    }
    dotnet $consumer --benchmark > "$r/consumer.log"
    dotnet $consumer --scale > "$r/scale.csv"
    dotnet "$r/build/bin/M2GeometryBenchmark/release/M2GeometryBenchmark.dll" kinematics $Warm > "$r/kinematics.csv"
} finally {
    $proc.ProcessorAffinity = $mask
    $env:DOTNET_TieredCompilation = $tiering
}
