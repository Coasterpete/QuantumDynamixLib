param(
    [ValidateSet('dx12','vulkan')][string[]]$Backends = @('dx12','vulkan'),
    [switch]$RunOnly,
    [switch]$Reverse
)

$ErrorActionPreference = 'Stop'
$PSNativeCommandUseErrorActionPreference = $true
$repo = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$artifacts = (New-Item -ItemType Directory -Force (Join-Path $repo 'artifacts/m1/gpu')).FullName
$suffix = if ($Reverse) { '-reverse' } else { '' }
Push-Location $repo
try {
    if (-not $RunOnly) {
        dotnet build QuantumDynamixLib.csproj -c Release --artifacts-path "$artifacts/sdk" -v quiet
        dotnet build tools/M1Benchmark/M1Benchmark.csproj -c Release --artifacts-path "$artifacts/runner" "-p:SdkBinaries=$artifacts/sdk/bin/QuantumDynamixLib/release" -v quiet
        dotnet "$artifacts/runner/bin/M1Benchmark/release/M1Benchmark.dll" gpu-input $artifacts |
            Set-Content -LiteralPath "$artifacts/cpu.csv"
        foreach ($precision in 32, 64) {
            $doubleOption = if ($precision -eq 64) { @('-D', 'USE_DOUBLE') } else { @() }
            if ($Backends -contains 'dx12') {
                dxc -T cs_6_6 -E main -O3 @doubleOption -Fo "$artifacts/spline$precision.dxil" "$PSScriptRoot/Spline.hlsl"
            }
            if ($Backends -contains 'vulkan') {
                dxc -T cs_6_6 -E main -O3 @doubleOption -D VULKAN -spirv '-fspv-target-env=vulkan1.2' -Fo "$artifacts/spline$precision.spv" "$PSScriptRoot/Spline.hlsl"
                spirv-val --target-env vulkan1.2 "$artifacts/spline$precision.spv"
            }
        }
        & "$PSScriptRoot/Build.cmd" $artifacts
    }
    foreach ($backend in $Backends) {
        foreach ($precision in 32, 64) {
            $order = if ($Reverse) { @('reverse') } else { @() }
            & "$artifacts/M1GpuProbe.exe" $artifacts $backend $precision @order |
                Tee-Object -FilePath "$artifacts/$backend-$precision$suffix.csv" |
                Where-Object { $_ -match '^#' }
        }
    }
}
finally { Pop-Location }
