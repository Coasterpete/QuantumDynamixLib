param([string]$WorkingOutput = 'artifacts/function-expansion')

$ErrorActionPreference = 'Stop'
$PSNativeCommandUseErrorActionPreference = $true
$repo = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../..')).Path
$root = (Resolve-Path -LiteralPath (Join-Path $repo $WorkingOutput)).Path
if (!$root.StartsWith($repo + [IO.Path]::DirectorySeparatorChar, [StringComparison]::OrdinalIgnoreCase)) {
    throw 'Use an output folder inside the SDK checkout.'
}
$candidate = Join-Path $root 'candidate'
$qualification = Join-Path $root 'qualification'
$version = '0.1.1-functions.1'
$packageName = "QuantumDynamix.Mathematics.$version.nupkg"
$package = Join-Path $root "feed/$packageName"
$handbook = 'QuantumDynamixLib-SDK-Programming-Handbook.pdf'
$published = @{
    'Alpha 1' = 'artifacts/m1/official-alpha-1/github-download/QuantumDynamixLib-SDK-v1.0.0-alpha.1.zip'
    'Alpha 2' = 'artifacts/alpha2/publication/assets/QuantumDynamixLib-SDK-v1.0.0-alpha.2.zip'
    'Alpha 3' = 'artifacts/alpha3-release/public-download/QuantumDynamixLib-SDK-v1.0.0-alpha.3.zip'
}

function Hash([string]$path) {
    (Get-FileHash -LiteralPath $path -Algorithm SHA256).Hash.ToLowerInvariant()
}

function Assert-HashSidecar([string]$path) {
    $expected = ((Get-Content -Raw -LiteralPath "$path.sha256").Trim() -split '\s+')[0]
    if ((Hash $path) -cne $expected.ToLowerInvariant()) { throw "SHA-256 mismatch for $path." }
}

function Assert-TestCount([string]$name, [int]$count) {
    [xml]$run = Get-Content -Raw -LiteralPath (Join-Path $qualification "$name.trx")
    $c = $run.TestRun.ResultSummary.Counters
    if ([int]$c.total -ne $count -or [int]$c.passed -ne $count -or [int]$c.failed -ne 0) {
        throw "TRX $name does not document $count passing tests."
    }
}

Assert-TestCount 'debug' 759
Assert-TestCount 'release' 759
Assert-TestCount 'precompiled-alpha2' 624
Assert-TestCount 'precompiled-alpha3' 724
Assert-TestCount 'precompiled-alpha3-companion-only' 724
Assert-HashSidecar $package
foreach ($archive in $published.Values) { Assert-HashSidecar (Join-Path $repo $archive) }
$phaseB = Join-Path $repo 'artifacts/phase-b/feed/QuantumDynamix.Mathematics.0.1.0-phaseb.1.nupkg'
if ((Hash $phaseB) -cne '36ef1e8c6f54d83230fe57d96346fa4510afa5aca4cd94b9f63bfbaf60d41fca') {
    throw 'The original Phase B package SHA-256 differs.'
}

$output = Join-Path $root 'delivery'
if (Test-Path -LiteralPath $output) { throw 'Use a fresh delivery folder.' }
$bundle = (New-Item -ItemType Directory -Path (Join-Path $output 'sdk') -Force).FullName
$docs = (New-Item -ItemType Directory -Path (Join-Path $bundle 'docs')).FullName
$examples = (New-Item -ItemType Directory -Path (Join-Path $bundle 'examples')).FullName
$feed = (New-Item -ItemType Directory -Path (Join-Path $bundle 'local-feed')).FullName
$records = (New-Item -ItemType Directory -Path (Join-Path $bundle 'qualification')).FullName

foreach ($assembly in 'QuantumDynamixLib', 'QuantumDynamix.Mathematics') {
    foreach ($extension in 'dll','xml','deps.json','pdb') {
        Copy-Item -LiteralPath (Join-Path $candidate "$assembly.$extension") -Destination $bundle
    }
}
Copy-Item -LiteralPath $package, "$package.sha256" -Destination $feed
Copy-Item -LiteralPath (Join-Path $repo 'LICENSE'), (Join-Path $root $handbook) -Destination $bundle
Copy-Item -LiteralPath (Join-Path $qualification 'PublicApi.txt') -Destination $bundle
$files = @(git -C $repo ls-files --cached --others --exclude-standard) | Sort-Object -Unique
foreach ($path in $files | Where-Object { $_ -like 'docs/*.md' -and $_ -ne 'docs/NativeSymbolStorage.md' }) {
    Copy-Item -LiteralPath (Join-Path $repo $path) -Destination $docs
}
Copy-Item -LiteralPath (Join-Path $root 'SDK-Programming-Handbook.md') -Destination $docs
foreach ($example in Get-ChildItem -LiteralPath (Join-Path $root 'examples') -Directory -Filter 'Example*') {
    $dir = (New-Item -ItemType Directory -Path (Join-Path $examples $example.Name)).FullName
    Copy-Item -LiteralPath (Join-Path $example.FullName 'Program.cs'), (Join-Path $example.FullName "$($example.Name).csproj") -Destination $dir
}
foreach ($name in 'debug.trx','release.trx','precompiled-alpha2.trx','precompiled-alpha3.trx','precompiled-alpha3-companion-only.trx',
    'api-compatibility.txt','xml-warnings.txt','compiled-consumers.txt','handbook-examples.txt','package-only-consumers.txt',
    'phase-b-consumers.txt','handbook-render.txt') {
    Copy-Item -LiteralPath (Join-Path $qualification $name) -Destination $records
}

$sourceManifest = Join-Path $bundle 'production-source.sha256'
$files | Where-Object {
    $_ -match '^QuantumDynamix\.(FVD|Geometry|Interop|IO|Math|Mathematics|Operations|Physics|Splines|Supports|Telemetry|Track|Units|Vehicles)/.*\.cs$' -or
    $_ -match '^(QuantumDynamixLib\.csproj|QuantumDynamix\.Mathematics/QuantumDynamix\.Mathematics\.csproj|Directory\.Build\.(props|targets)|global\.json|LICENSE)$'
} | ForEach-Object { "$(Hash (Join-Path $repo $_))  $_" } | Set-Content -Encoding ascii -LiteralPath $sourceManifest

$revision = git -C $repo rev-parse HEAD
$sdkVersion = dotnet --version
$toolchain = dotnet --list-runtimes | Where-Object { $_ -match '^Microsoft\.NETCore\.App ' }
$identities = foreach ($name in 'QuantumDynamixLib','QuantumDynamix.Mathematics') {
    [Reflection.AssemblyName]::GetAssemblyName((Join-Path $bundle "$name.dll")).FullName
}
@('Local mathematics expansion', "Base Git revision $revision", 'The working source includes uncommitted changes.',
    "Production source manifest SHA-256 $(Hash $sourceManifest)", "SDK $sdkVersion",
    "OS $([Runtime.InteropServices.RuntimeInformation]::OSDescription)", $toolchain, $identities) |
    Set-Content -Encoding utf8NoBOM -LiteralPath (Join-Path $bundle 'SOURCE-REVISION.txt')

$releaseProof = foreach ($name in $published.Keys | Sort-Object) {
    "$name SDK archive: $(Hash (Join-Path $repo $published[$name]))"
}
$releaseProof + @("Phase B package: $(Hash $phaseB)") |
    Set-Content -Encoding utf8NoBOM -LiteralPath (Join-Path $records 'preserved-archives.txt')

$hashes = Join-Path $records 'payload.sha256'
@(
    foreach ($assembly in 'QuantumDynamixLib','QuantumDynamix.Mathematics') {
        foreach ($extension in 'dll','xml','deps.json','pdb') {
            $file = "$assembly.$extension"
            "$(Hash (Join-Path $bundle $file))  $file"
        }
    }
    foreach ($file in $handbook, 'production-source.sha256', "local-feed/$packageName") {
        "$(Hash (Join-Path $bundle $file))  $file"
    }
) | Set-Content -Encoding ascii -LiteralPath $hashes

$handoff = Join-Path $docs 'ProjectPDMathematicsHandoff.md'
$detail = @(
    '## Verified local build',
    '',
    ('- Package SHA-256 `{0}`.' -f (Hash $package)),
    ('- Packaged DLL SHA-256 `{0}`.' -f (Hash (Join-Path $bundle 'QuantumDynamix.Mathematics.dll'))),
    ('- Production source manifest SHA-256 `{0}`.' -f (Hash $sourceManifest)),
    ('- Base Git revision `{0}` and .NET SDK `{1}`.' -f $revision, $sdkVersion),
    '- Debug and Release each passed 759 cases. The precompiled Alpha 2 and Alpha 3 suites passed 624 and 724 cases with the new pair.',
    '- The original Alpha 3 SDK with the new companion passed the same 724 precompiled cases.',
    '- The 17 precompiled consumers matched, including 10 legacy geometry fingerprint rows. Existing reflected Alpha 1, 2, and 3 entries were retained.',
    '- The updated API has zero new XML documentation warnings. Fourteen handbook examples and two standalone mathematics package examples ran.',
    ''
) -join "`n"
$body = Get-Content -Raw -LiteralPath $handoff
$body = [regex]::Replace($body, '(?ms)^## Verified local build\r?\n.*?(?=^## Function selection\r?$)', '')
$body.Replace('## Function selection', "$detail`n## Function selection") | Set-Content -Encoding utf8NoBOM -LiteralPath $handoff
@'
# QuantumDynamixLib local mathematics SDK

Reference the matching engineering and mathematics DLLs from a .NET 10 project. The companion DLL can also be used by itself. Open the programming handbook or run a bundled example with dotnet run --project examples/Example13. The local-feed directory includes the companion NuGet package. The qualification folder records the tests, compatibility checks, and payload hashes for this build.
'@ | Set-Content -Encoding utf8NoBOM -LiteralPath (Join-Path $bundle 'SDK-Usage.md')

$zip = Join-Path $output 'QuantumDynamixLib-SDK-mathematics-local.zip'
[IO.Compression.ZipFile]::CreateFromDirectory($bundle, $zip, [IO.Compression.CompressionLevel]::Optimal, $false)
$opened = [IO.Compression.ZipFile]::OpenRead($zip)
try {
    foreach ($file in Get-ChildItem -LiteralPath $bundle -File -Recurse) {
        $relative = [IO.Path]::GetRelativePath($bundle, $file.FullName).Replace('\', '/')
        $entry = $opened.GetEntry($relative)
        if ($null -eq $entry) { throw "Missing archive entry $relative." }
        $stream = $entry.Open()
        try {
            if ((Get-FileHash -InputStream $stream -Algorithm SHA256).Hash.ToLowerInvariant() -cne (Hash $file.FullName)) {
                throw "Archive bytes differ for $relative."
            }
        } finally { $stream.Dispose() }
    }
} finally { $opened.Dispose() }
"$(Hash $zip)  $(Split-Path $zip -Leaf)" | Set-Content -Encoding ascii -LiteralPath "$zip.sha256"
Assert-HashSidecar $zip
Get-Item -LiteralPath $zip
