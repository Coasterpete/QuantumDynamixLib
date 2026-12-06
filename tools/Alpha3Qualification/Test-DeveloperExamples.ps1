param(
    [Parameter(Mandatory)][string]$CandidateDirectory,
    [Parameter(Mandatory)][string]$HandbookPath,
    [Parameter(Mandatory)][string]$ExamplesDirectory
)

$ErrorActionPreference = 'Stop'
$PSNativeCommandUseErrorActionPreference = $true
$candidate = (Resolve-Path -LiteralPath $CandidateDirectory).Path
$root = (New-Item -ItemType Directory -Force $ExamplesDirectory).FullName
$handbook = Get-Content -LiteralPath $HandbookPath -Raw
$examples = [regex]::Matches($handbook, '(?ms)^~~~csharp[^\S\r\n]*\r?\n(.*?)^~~~\s*$')
if ($examples.Count -eq 0) { throw 'The handbook contains no complete C# examples.' }
$project = @'
<Project Sdk="Microsoft.NET.Sdk">
  <PropertyGroup>
    <OutputType>Exe</OutputType>
    <TargetFramework>net10.0</TargetFramework>
    <ImplicitUsings>enable</ImplicitUsings>
    <Nullable>enable</Nullable>
    <TreatWarningsAsErrors>true</TreatWarningsAsErrors>
    <SdkBinaries Condition="'$(SdkBinaries)' == ''">$(MSBuildThisFileDirectory)../..</SdkBinaries>
  </PropertyGroup>
  <ItemGroup>
    <Reference Include="QuantumDynamixLib" HintPath="$(SdkBinaries)/QuantumDynamixLib.dll" />
    <Reference Include="QuantumDynamix.Mathematics" HintPath="$(SdkBinaries)/QuantumDynamix.Mathematics.dll" />
  </ItemGroup>
</Project>
'@

for ($i = 0; $i -lt $examples.Count; $i++) {
    $name = 'Example{0:D2}' -f ($i + 1)
    $dir = (New-Item -ItemType Directory -Force (Join-Path $root $name)).FullName
    $program = $examples[$i].Groups[1].Value
    Set-Content -Encoding utf8NoBOM -LiteralPath (Join-Path $dir 'Program.cs') -Value $program
    Set-Content -Encoding utf8NoBOM -LiteralPath (Join-Path $dir "$name.csproj") -Value $project
    Write-Output $name
    dotnet run --project (Join-Path $dir "$name.csproj") -c Release "-p:SdkBinaries=$candidate"
}
"$($examples.Count) isolated .NET 10 examples passed."
