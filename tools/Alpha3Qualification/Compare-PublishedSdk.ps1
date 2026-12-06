param(
    [Parameter(Mandatory)][string]$CandidateDirectory,
    [Parameter(Mandatory)][string]$Alpha1Archive,
    [Parameter(Mandatory)][string]$Alpha2Archive,
    [Parameter(Mandatory)][string]$InventoryPath,
    [string]$Alpha3Archive,
    [string]$LocalMathematicsVersion
)

$ErrorActionPreference = 'Stop'
$assemblyNames = @('QuantumDynamix.Mathematics', 'QuantumDynamixLib')
$candidate = (Resolve-Path -LiteralPath $CandidateDirectory).Path

function Read-ArchiveEntry($archive, [string]$name) {
    $entry = $archive.GetEntry($name)
    if ($null -eq $entry) { throw "Missing release ZIP entry $name." }
    $source = $entry.Open()
    try {
        $buffer = [IO.MemoryStream]::new()
        try {
            $source.CopyTo($buffer)
            return ,$buffer.ToArray()
        } finally { $buffer.Dispose() }
    } finally { $source.Dispose() }
}

function Get-SdkApi([string]$label, [IO.Compression.ZipArchive]$archive) {
    $context = [Runtime.Loader.AssemblyLoadContext]::new($label, $true)
    try {
        foreach ($name in $assemblyNames) {
            if ($archive) {
                $stream = [IO.MemoryStream]::new((Read-ArchiveEntry $archive "$name.dll"), $false)
                try { $assembly = $context.LoadFromStream($stream) }
                finally { $stream.Dispose() }
            } else {
                $assembly = $context.LoadFromAssemblyPath((Join-Path $candidate "$name.dll"))
            }
            $assembly.FullName
            foreach ($type in $assembly.GetExportedTypes()) {
                $interfaces = ($type.GetInterfaces() | ForEach-Object ToString | Sort-Object) -join ','
                "$($type.FullName)|$($type.Attributes)|$($type.BaseType)|$interfaces"
                foreach ($member in $type.GetMembers([Reflection.BindingFlags]'Public, Instance, Static, DeclaredOnly')) {
                    $signature = "$($type.FullName)|$($member.MemberType)|$member"
                    if ($member -is [Reflection.MethodBase]) {
                        $parameters = ($member.GetParameters() | ForEach-Object {
                            "$($_.Name):$($_.Attributes):$($_.DefaultValue)"
                        }) -join ','
                        $signature += "|$parameters"
                    }
                    if ($member -is [Reflection.FieldInfo] -and $member.IsLiteral) {
                        $signature += $member.GetRawConstantValue()
                    }
                    $signature
                }
            }
        }
    } finally { $context.Unload() }
}

function Open-PublishedArchive([string]$path, [string]$sha256) {
    $absolute = (Resolve-Path -LiteralPath $path).Path
    if ((Get-FileHash -Algorithm SHA256 -LiteralPath $absolute).Hash -ne $sha256) {
        throw "Archive SHA-256 differs from the published SDK asset: $absolute"
    }
    return [IO.Compression.ZipFile]::OpenRead($absolute)
}

$alpha1 = Open-PublishedArchive $Alpha1Archive '256c1ed3724c635a4979c8aa02a010c24bf4c881722d60d9e1e3b4405e7c77dc'
try {
    $alpha2 = Open-PublishedArchive $Alpha2Archive 'd686801ed861f124e750c8487b5b14902fe3d401257b9485eb9555195e0b5847'
    try {
        $published1 = @(Get-SdkApi 'published-alpha1' $alpha1)
        $published2 = @(Get-SdkApi 'published-alpha2' $alpha2)
        $current = @(Get-SdkApi 'alpha3-local' $null | Sort-Object -CaseSensitive)
        if ($published1.Count -ne 2642 -or $published2.Count -ne 4003) {
            throw 'The reflected release inventory does not have the expected number of entries.'
        }
        foreach ($reference in @(@{ Name = 'Alpha 1'; Entries = $published1 }, @{ Name = 'Alpha 2'; Entries = $published2 })) {
            $missing = @(Compare-Object $reference.Entries $current -CaseSensitive | Where-Object SideIndicator -eq '<=')
            if ($missing.Count) {
                $missing | ForEach-Object { Write-Host $_.InputObject }
                throw "$($reference.Name) retained entries failed qualification."
            }
        }
        $alpha3Count = 0
        if ($Alpha3Archive) {
            $sha = (Get-Content -Raw -LiteralPath "$Alpha3Archive.sha256").Trim() -split '\s+' | Select-Object -First 1
            $alpha3 = Open-PublishedArchive $Alpha3Archive $sha
            try { $published3 = @(Get-SdkApi 'published-alpha3' $alpha3) }
            finally { $alpha3.Dispose() }
            $alpha3Count = $published3.Count
            $missing = @(Compare-Object $published3 $current -CaseSensitive | Where-Object SideIndicator -eq '<=')
            if ($alpha3Count -ne 6256 -or $missing.Count) {
                $missing | ForEach-Object { Write-Host $_.InputObject }
                throw 'Alpha 3 retained entries failed qualification.'
            }
        }
        foreach ($name in $assemblyNames) {
            $file = "$name.deps.json"
            $expectedText = [Text.Encoding]::UTF8.GetString((Read-ArchiveEntry $alpha2 $file))
            if ($LocalMathematicsVersion) {
                $expectedText = $expectedText.Replace('0.1.0-phaseb.1', $LocalMathematicsVersion)
            }
            $expected = $expectedText | ConvertFrom-Json | ConvertTo-Json -Compress -Depth 64
            $actual = Get-Content -Raw -LiteralPath (Join-Path $candidate $file) | ConvertFrom-Json |
                ConvertTo-Json -Compress -Depth 64
            if ($actual -cne $expected) { throw "Dependency manifest differs from Alpha 2 for $name." }
        }
        $current | Set-Content -Encoding utf8NoBOM -LiteralPath $InventoryPath
        [pscustomobject]@{
            Alpha1Retained = $published1.Count
            Alpha2Retained = $published2.Count
            Alpha3Retained = $alpha3Count
            CandidateEntries = $current.Count
            DependencyManifestChanges = if ($LocalMathematicsVersion) { $assemblyNames.Count } else { 0 }
            AllowedMathematicsPackageVersion = $LocalMathematicsVersion
        }
    } finally { $alpha2.Dispose() }
} finally { $alpha1.Dispose() }
