"""Run the same contact and preview consumers against both exact Alpha 3 DLL pairs."""

import argparse
from pathlib import Path
import shutil
import subprocess
from xml.sax.saxutils import escape


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("baseline", type=Path)
    parser.add_argument("candidate", type=Path)
    args = parser.parse_args()
    pairs = {"before": args.baseline.resolve(strict=True), "after": args.candidate.resolve(strict=True)}
    repo = Path(__file__).resolve().parents[2]
    output = repo / "artifacts/alpha3-performance/comparison"
    output.mkdir(parents=True, exist_ok=True)

    def run(*command, **options):
        subprocess.run(command, cwd=repo, check=True, **options)

    build = output / "build"
    run("dotnet", "build", "tools/M2GeometryBenchmark/M2GeometryBenchmark.csproj", "-c", "Release",
        "--artifacts-path", str(build), f"-p:SdkBinaries={pairs['after']}", "-p:Alpha3Api=true", "-v", "quiet")
    project = output / "preview"
    project.mkdir(exist_ok=True)
    (project / "Replay.csproj").write_text(f"""<Project Sdk="Microsoft.NET.Sdk">
<PropertyGroup>
  <AssemblyName>QuantumDynamix.Tests</AssemblyName><OutputType>Exe</OutputType>
  <TargetFramework>net10.0</TargetFramework><Nullable>enable</Nullable>
  <TieredCompilation>false</TieredCompilation>
</PropertyGroup>
<ItemGroup>
  <Reference Include="QuantumDynamixLib" HintPath="{escape(str(pairs['before']))}/QuantumDynamixLib.dll"/>
  <Reference Include="QuantumDynamix.Mathematics" HintPath="{escape(str(pairs['before']))}/QuantumDynamix.Mathematics.dll"/>
</ItemGroup>
</Project>""", encoding="utf-8")
    (project / "Program.cs").write_text("""using System;
using System.Diagnostics;
using System.Globalization;
CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
using var process = Process.GetCurrentProcess();
if (OperatingSystem.IsWindows() && (process.ProcessorAffinity.ToInt64() & 1) != 0)
{ process.ProcessorAffinity = new IntPtr(1); }
M1PreviewExperiment.RunPrepared(int.Parse(args[0], CultureInfo.InvariantCulture));
""", encoding="utf-8")
    shutil.copyfile(repo / "tools/M1Benchmark/PreviewExperiment.cs.txt", project / "PreviewExperiment.cs")
    run("dotnet", "build", str(project / "Replay.csproj"), "-c", "Release", "--artifacts-path", str(build), "-v", "quiet")

    for label, directory in pairs.items():
        for name, assembly in (("contact", "M2GeometryBenchmark"), ("preview", "QuantumDynamix.Tests")):
            launch = output / label / name
            launch.mkdir(parents=True, exist_ok=True)
            for suffix in ("dll", "deps.json", "runtimeconfig.json"):
                build_name = assembly if name == "contact" else "Replay"
                shutil.copyfile(build / f"bin/{build_name}/release/{assembly}.{suffix}", launch / f"{assembly}.{suffix}")
            for library in ("QuantumDynamixLib", "QuantumDynamix.Mathematics"):
                shutil.copyfile(directory / f"{library}.dll", launch / f"{library}.dll")

    for name, assembly, options in (("contact", "M2GeometryBenchmark", ["contact-train", "5"]),
                                     ("preview", "QuantumDynamix.Tests", ["16"])):
        for label, sequence in (("before", 1), ("after", 1), ("after", 2), ("before", 2)):
            with (output / f"{name}-{label}-{sequence}.csv").open("w") as data, \
                    (output / f"{name}-{label}-{sequence}.log").open("w") as notes:
                run("dotnet", str(output / label / name / f"{assembly}.dll"), *options, stdout=data, stderr=notes)


if __name__ == "__main__":
    main()
