param(
    [Parameter(Mandatory)][string]$CandidateDirectory,
    [Parameter(Mandatory)][string]$CompiledExamplesDirectory,
    [Parameter(Mandatory)][string]$EvidenceDirectory,
    [Parameter(Mandatory)][string]$PrintableHandbook,
    [Parameter(Mandatory)][string]$OutputDirectory
)

$ErrorActionPreference = 'Stop'
$PSNativeCommandUseErrorActionPreference = $true
$repo = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../..')).Path
$sdk = (Resolve-Path -LiteralPath $CandidateDirectory).Path
$examples = (Resolve-Path -LiteralPath $CompiledExamplesDirectory).Path
$evidence = (Resolve-Path -LiteralPath $EvidenceDirectory).Path
$fullOutput = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($OutputDirectory)
if (!(Test-Path -LiteralPath $fullOutput) -and !$fullOutput.StartsWith($repo + [IO.Path]::DirectorySeparatorChar,
    [StringComparison]::OrdinalIgnoreCase)) { throw 'Use an output folder inside the SDK checkout.' }
if (Test-Path -LiteralPath $fullOutput) { throw 'Use a new output folder for each immutable local candidate.' }
$out = (New-Item -ItemType Directory -Path $fullOutput).FullName
$bundle = (New-Item -ItemType Directory -Path (Join-Path $out 'sdk')).FullName
$docs = (New-Item -ItemType Directory -Path (Join-Path $bundle 'docs')).FullName
$examplesOut = (New-Item -ItemType Directory -Path (Join-Path $bundle 'examples')).FullName
$recordsOut = (New-Item -ItemType Directory -Path (Join-Path $bundle 'qualification')).FullName

foreach ($assembly in 'QuantumDynamixLib', 'QuantumDynamix.Mathematics') {
    foreach ($extension in 'dll', 'xml', 'deps.json') {
        Copy-Item -LiteralPath (Join-Path $sdk "$assembly.$extension") -Destination $bundle
    }
}
Copy-Item -LiteralPath (Join-Path $repo 'LICENSE') -Destination $bundle
@'
# Use the QuantumDynamixLib Alpha 3 SDK

Reference QuantumDynamixLib.dll and QuantumDynamix.Mathematics.dll from a .NET 10 project. Keep the matching XML files in the same folder for IntelliSense. Deploy the two DLLs together.

The examples under examples/ are separate .NET 10 projects. Run one from the unpacked SDK directory with dotnet run --project examples/Example01. The example projects use the SDK DLLs in this directory by default. To point an example at another matching DLL pair, pass -p:SdkBinaries with its absolute directory path.

Start with the [programming handbook](docs/Alpha3DeveloperHandbook.md) and check the [qualification record](docs/Alpha3Qualification.md) for supported inputs, measured fixtures, and current limitations. The printable handbook is supplied alongside this guide.
'@ | Set-Content -Encoding utf8NoBOM -LiteralPath (Join-Path $bundle 'SDK-Usage.md')
Copy-Item -LiteralPath $PrintableHandbook -Destination $bundle
Copy-Item -Path (Join-Path $repo 'docs/*.md') -Destination $docs
Copy-Item -LiteralPath (Join-Path $evidence 'Alpha3-PublicApi.txt') -Destination $bundle
foreach ($record in Get-ChildItem -LiteralPath $evidence -File) {
    Copy-Item -LiteralPath $record.FullName -Destination $recordsOut
}
foreach ($example in Get-ChildItem -LiteralPath $examples -Directory -Filter 'Example*') {
    $destination = (New-Item -ItemType Directory -Path (Join-Path $examplesOut $example.Name)).FullName
    Copy-Item -LiteralPath (Join-Path $example.FullName 'Program.cs') -Destination $destination
    Copy-Item -LiteralPath (Join-Path $example.FullName ($example.Name + '.csproj')) -Destination $destination
}

$head = git -C $repo rev-parse HEAD
@("SDK v1.0.0-alpha.3 (local candidate)", "Base commit $head",
  "Build source: permanent checkout including uncommitted Alpha 3 changes",
  "See production-source.sha256 for files used in the local SDK build.") |
    Set-Content -Encoding utf8NoBOM -LiteralPath (Join-Path $bundle 'SOURCE-REVISION.txt')
git -C $repo ls-files --cached --others --exclude-standard |
    Where-Object { $_ -match '^QuantumDynamix\.(FVD|Geometry|Interop|IO|Math|Mathematics|Operations|Physics|Splines|Supports|Telemetry|Track|Units|Vehicles)/.*\.cs$' -or
        $_ -match '^(QuantumDynamixLib\.csproj|QuantumDynamix\.Mathematics/QuantumDynamix\.Mathematics\.csproj|Directory\.Build\.(props|targets)|global\.json)$' } |
    Sort-Object -Unique | ForEach-Object {
        $item = Get-FileHash -LiteralPath (Join-Path $repo $_) -Algorithm SHA256
        "$($item.Hash.ToLowerInvariant())  $_"
    } | Set-Content -Encoding utf8NoBOM -LiteralPath (Join-Path $bundle 'production-source.sha256')

$zip = Join-Path $out 'QuantumDynamixLib-SDK-v1.0.0-alpha.3.zip'
[IO.Compression.ZipFile]::CreateFromDirectory($bundle, $zip, [IO.Compression.CompressionLevel]::Optimal, $false)
$archive = [IO.Compression.ZipFile]::OpenRead($zip)
try {
    foreach ($file in Get-ChildItem -Recurse -File -LiteralPath $bundle) {
        $name = [IO.Path]::GetRelativePath($bundle, $file.FullName).Replace('\', '/')
        $entry = $archive.GetEntry($name)
        if ($null -eq $entry) { throw "Missing entry $name" }
        $stream = $entry.Open()
        try {
            if ((Get-FileHash -InputStream $stream).Hash -ne (Get-FileHash -LiteralPath $file.FullName).Hash) {
                throw "ZIP entry verification failed for $name."
            }
        } finally { $stream.Dispose() }
    }
} finally { $archive.Dispose() }
$hash = (Get-FileHash -Algorithm SHA256 -LiteralPath $zip).Hash.ToLowerInvariant()
"$hash  $([IO.Path]::GetFileName($zip))" | Set-Content -Encoding ascii -LiteralPath "$zip.sha256"
[pscustomobject]@{ Archive = $zip; Sha256 = $hash; Bytes = (Get-Item -LiteralPath $zip).Length }
