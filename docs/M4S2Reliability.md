# M4.S.2 — Numerical and SDK reliability

**2026-12-13.** [M4.S.1](M4S1Geometry.md) checkpoint `3327dec`, failing reproductions `042211a`, implementation and [regressions](../QuantumDynamix.Tests/ReliabilityTests.cs) `7a881e7`. The four [December 12 audit](QuantumDynamixLib-Independent-Engineering-Audit-2026-12-12.md) cases pass within the tested scope. The strict Alpha 1 geometry fingerprint comparison still fails on both checkpoints. No acceptance limit changed. This work grants no release, production contact or Level C qualification.

## Reproduction and correction

All six original Release tests failed before implementation. Running the final 14 cases on the retained M4.S.1 pair gives 12 failures and two passes. The explicit hinge controls and ordinary shortened-step restart already worked.

### M2 · Coincident stop

For a 1 kg point on a flat 10 m path with a held −6 N load, s(t) = 7 + 6t − 3t² m and v(t) = 6 − 6t m/s with t in seconds. The endpoint equation is −3(t − 1)² = 0. M4.S.1 reported PathBoundary at 0.9999999866845086 s with +7.989294825705429e−8 m/s. Reversing from 3 m with −6 m/s and +6 N reproduced the opposite velocity.

[Step](../QuantumDynamix.Vehicles/PrescribedPathSimulation.cs) previously took square roots of the acceleration magnitude and distance before scaling. Squaring the rounded product perturbed the repeated root. The boundary status also displaced the stop flag. For directed braking, classify D = v² + 2ad using exact power-of-two factors near cancellation. With e = floor(log₂ v), scale v by 2⁻ᵉ and scale the product 2ad by 2⁻²ᵉ. One fused multiply-add evaluates the product plus the rounded square. A second recovers the square's rounding error. A negative D puts the boundary beyond rest. A positive D uses the rationalized first root 2d/(v + √D). At D = 0 an interval reaching the stop keeps the stop time and zero speed independently of status.

Both directions now land at exactly 1 s, 10 m or 0 m and zero speed. Priority at a tie is path endpoint, station device change, stop, timed device change. Tests include a three-way tie, interior device entry, a timed event one representable instant earlier, adjacent starting stations, immediate outward arrival and unrepresentable time advancement. The earlier spatial arrival has speed √(12 × (nextFloat(7) − 7)) m/s, checked within 2e−15 m/s for time division and the final velocity evaluation. The stop test requires exact zero. No speed threshold was added. Binary64 station addition can still map distinct positions to one stored coordinate. The method assumes a force-held substep and representable directed distance. Step has no cancellation parameter. Clock trials provide cancellation before publication.

### M3 · Bounded hinge

The [fixture](../tools/M2GeometryBenchmark/KinematicBenchmarks.cs) uses θᵢ = 0.1 + 0.001i rad for i = 0…383, seed 0 and bounds [−1, 1] rad. The target relative to the pivot is (2 cos θᵢ, 2 sin θᵢ, 0) m. The [optimizer](../QuantumDynamix.Mathematics/NonlinearOptimizer.cs) tests the projected scaled gradient Jᵀr. For this single guide its magnitude in the interior is |sin Δθ|, while physical chord error is 4|sin(Δθ/2)| m. A 1e−8 gradient can therefore allow about 2e−8 m. Only indices 161–183 stopped in the gap. The worst returned trial residual was 1.9638836452394982e−8 m.

Changing only stationarity to 1e−10 in the control sweep resolved every case. At index 170 the residual fell from 1.3277160541527451e−8 m in seven evaluations to 1.790180836524724e−15 m in nine. [Fit](../QuantumDynamix.Vehicles/KinematicHingePlacement.cs) now caps default stationarity by the position budget divided by maximum radial leverage, bounded below by the smallest positive double. Here that gives 5e−9. Caller options and the general optimizer are unchanged. A scaled gradient alone cannot guarantee closure when guides conflict or a limit is active. The stored pose must pass the existing pivot and maximum world guide checks.

All 384 accepted poses meet 1e−8 m, the angle check of 1e−8 rad and the existing 1e−12 fixture checks on pivot, axis and rigid distance. Separate tests retain the selected turn, reject an axial offset, conflicting points and out-of-limit fits, and cover zero leverage, cancellation and work exhaustion. This is a local branch fit with explicit refusals.

### M4 · Schema 1

The incomplete header `{"schemaVersion":1,"runId":"r","modelRevision":"m","solverConfigurationId":"s"}` acquired a zero datum. The step `{"snapshot":{"timeSeconds":0.01}}` acquired zero sequence, start and topology revision, Level A and empty channels. CLR defaults had erased presence information before validation.

[EngineeringRecordJson](../QuantumDynamix.IO/EngineeringRecordJson.cs) now requires nonoptional constructor arguments, checks non-null references, disallows duplicate properties and requires positional sample fields through serializer metadata. Private read contracts require explicit arrays for events, interval loads, bodies, wheels, contacts, devices, air and vibration. Empty arrays remain valid. Schema 1 lines written before contact resultants may omit that array. Each supplied resultant needs its own moment datum. Optional event sides, evidence and reason retain their defaults. A channel requires validity and an explicit value, including null for unavailable data. The public writer, version, string Int64 representation and [domain constructors](../QuantumDynamix.Telemetry/EngineeringRecords.cs) remain in place.

Tests delete fields individually, round-trip explicit zero and false, and reject truncation, duplicates, null arrays, invalid vectors, numeric Int64 tokens, invalid fidelity, contradictory channel validity, unsupported versions and nonadvancing time. Existing tests retain large identifiers and old lines. ReadStep validates one batch. Cross-line sequence continuity requires stream context.

### Clock restart

Epoch 0, step 0.001 s, accepted time 0 and next tick 1000 passed the old future-only test, allowing a 1 s first interval. [The clock](../QuantumDynamix.Operations/EngineeringSimulationClock.cs) now requires B(k−1) ≤ t < B(k), with B(i) = FusedMultiplyAdd(i, step, epoch) in the same binary64 representation as advancement. The example fails because B(999) = 0.999 s. This avoids rounding a quotient to guess the tick. Event-shortened intervals remain valid. A trial reaching a nominal tick must also have a finite strictly later successor before state, sequence, queue or Latest changes.

Tests exercise adjacent doubles on both sides of the interval, a nonzero epoch, a half-step restart with byte-identical ordered observation/outcome batches, pause/resume, cancellation inside a trial, invalid trial sequence, and successor collapse at epoch 2⁵³ s with a 1.25 s step. The last case returns Unresolved with no publication. Model state provenance is outside this local time check.

## Evidence

Windows x64, SDK 10.0.404, runtime 10.0.15. Full Debug and Release each passed **860/860** with zero skipped. The DLL/XML build passed with CS1591 suppressed. Initial no-restore output carried an old Mathematics dependency version in the main manifest. A normal SDK build refreshed it to the project's 0.1.1-functions.1 with both tested DLL hashes unchanged. No dependency edits. Local evidence is under `artifacts/m4s2`. Commit metadata and build paths can affect rebuilt hashes.

| Artifact | SHA-256 |
| --- | --- |
| M4.S.1 main | `495C6573D35135CA4EF4B00997DAD3883CAE6349BFBA40E66F69A1B3398BD835` |
| M4.S.1 Mathematics | `386E1DDE97FD59A528BB507F871B7638E3C4F27FE57B266E014D91430D732165` |
| Tested main | `B67948299A8156FB624B50EAFCCDAF41D1DBD859B1EF47530E44D5C45B3C1F9D` |
| Tested Mathematics | `2510D87ABB65D49B327887AB9C79985610D28DE179661282E747EA4B4D270D6A` |
| Both sorted inventories | `0E704632B29BB902944A2167E3B814D07BF96397F0C0A8AF8C0C3CBE8BDCD943` |

All 7,333 reflected entries match case-sensitively. Alpha 1/2/3 retained 2,642/4,003/6,256 entries respectively. Precompiled Alpha 2 passed 624/624 and Alpha 3 passed 724/724. DLL-only BetaQualification smoke passed. Test, replay, smoke and benchmark copies matched their respective DLL pairs by SHA-256.

**Open compatibility exception.** The precompiled Alpha 1 example and all three Alpha 2 examples matched. Test-PublishedConsumers stops at the exact Alpha 1 geometry comparison. Separate replay of the unchanged executables against their originals, M4.S.1 and M4.S.2 found six of ten accumulated curve checksums differ from Alpha 1 by one binary64 spacing each. Both repetitions at 500, 1000 and 3000 m differ. The 2000 and 5000 m checksums match. At 500 m the checksum moved from 1023944.9208274692 to 1023944.9208274693. **All ten match M4.S.1 exactly.** Preserve the M4.S.1 geometry corrections and the original comparison. Any change to that compatibility gate needs owner review.

Independent Python 3.12 suites passed 4 formulation and 7 verification tests. Fresh Debug and Release pose and diagnostic files matched byte for byte. Both 1 ms captures reproduced the [M4.S.1 equation digests](M4S1Geometry.md#downstream-evidence), checked all 495 bases each and passed the independent linear velocity, angular velocity and linear impulse research gates. Twice-rounded radii were 1.851174692832005e−12 N·s symmetric and 1.8509492779085426e−12 N·s eccentric. The diagnostic rows supply inputs only. The audit M5 recovery limitation, production admission and continuous contact remain open. Original archives were untouched.

## Matched Release measurements

Same CPU affinity, tiering disabled, base/candidate/candidate/base order, 30 timed sweeps per process. Exclude run 0. Pool 60 observations per pair and take the median and nearest-rank p95. Allocation is median bytes per sweep.

| Inputs | Pair | Accepted | Evaluations | Median / p95 ms | Bytes |
| --- | --- | ---: | ---: | ---: | ---: |
| Full 384 | M4.S.1 | 361 | 3,088 | 2.4077 / 3.8978 | 5,909,120 |
| Full 384 | M4.S.2 | 384 | 3,134 | 2.4491 / 4.0706 | 6,019,888 |
| Common 361 | M4.S.1 | 361 | 2,927 | 2.2486 / 2.4408 | 5,612,880 |
| Common 361 | M4.S.2 | 361 | 2,927 | 2.3063 / 2.4682 | 5,612,880 |

Maximum accepted guide error stayed 9.756362567865793e−9 m and maximum angular error stayed 4.878181303347162e−9 rad. Full coverage cost 46 additional evaluations, 110,768 bytes and about 1.7% more median time. Common-case median time rose about 2.6% with identical work and allocation. GC counts per process were 11/1/0 for full and 10/0/0 for common. Peak process working sets were 51.45–51.60 MB. Directed placement retained 132,096 bytes and wheel sampling retained 38,664 bytes. Timings include host variation. No general speedup is inferred.

## Reproduction in the permanent checkout

Use PowerShell 7 from the repository root and a fresh evidence folder. These commands reuse the retained M4.S.1 binaries, published archives and consumer builds. They require no branch change. The original red run at `042211a` used `dotnet test QuantumDynamixLib.sln -c Release --no-restore --filter FullyQualifiedName~ReliabilityTests --logger "console;verbosity=detailed"`. The following replay runs the expanded tests against that same SDK implementation. Expect failures only in the baseline replay and the separately identified legacy comparison.

```powershell
$r="$PWD/artifacts/m4s2-recheck"
New-Item -ItemType Directory $r -ErrorAction Stop
Copy-Item artifacts/m4s2/base "$r/base" -Recurse
foreach($config in 'Debug','Release'){
$env:QD_B2_POSE_DIRECTORY="$r/poses-$config"
$env:QD_FROZEN_DIAGNOSTIC_DIRECTORY=$env:QD_B2_POSE_DIRECTORY
dotnet test QuantumDynamixLib.sln -c $config --no-restore -p:GenerateDocumentationFile=true -p:NoWarn=1591 --results-directory $r --logger "trx;LogFileName=$config.trx" > "$r/$config.log"
Get-Content "$r/$config.log" -Tail 12
}
Remove-Item Env:QD_B2_POSE_DIRECTORY,Env:QD_FROZEN_DIAGNOSTIC_DIRECTORY
$pair=(New-Item -ItemType Directory "$r/verified").FullName
dotnet build QuantumDynamixLib.csproj -c Release -p:GenerateDocumentationFile=true -p:NoWarn=1591 > "$r/sdk.log"
Get-Content "$r/sdk.log" -Tail 7
Copy-Item bin/Release/net10.0/Quantum*.dll,bin/Release/net10.0/Quantum*.xml,bin/Release/net10.0/Quantum*.deps.json,QuantumDynamix.Mathematics/bin/Release/net10.0/Quantum*.deps.json $pair
Copy-Item QuantumDynamix.Tests/bin/Release/net10.0 "$r/repro-tests" -Recurse
Copy-Item "$r/base/*.dll" "$r/repro-tests" -Force
dotnet vstest "$r/repro-tests/QuantumDynamix.Tests.dll" "--TestCaseFilter:FullyQualifiedName~ReliabilityTests" "--logger:console;verbosity=detailed" > "$r/replay.log"
Get-Content "$r/replay.log" | Select-String '^  Failed|Work |Total tests'
```

### Independent verification

```powershell
foreach($tool in 'ContactFormulationResearch','ContactVerification'){
 python -B -m unittest discover -s "tools/$tool" -v *> "$r/$tool.log"
 Get-Content "$r/$tool.log" -Tail 5
}
@'
import json, pathlib, sys
sys.path.insert(0, "tools/ContactVerification")
import verify_entrance as v
v.POSES = pathlib.Path("artifacts/m4s2-recheck/poses-Release")
for name in ("symmetric", "eccentric"):
    data = (v.POSES / (name + ".json")).read_bytes()
    rows = json.loads(data, parse_int=lambda x: -0.0 if x == "-0" else int(x))
    print(name, v.equation_digest(rows))
    result = v.verify(rows, v.load_pose(name, rows), v.BASIS_BUDGET)
    print(result["tested_bases"], result["research_threshold_checks"])
    print(float(result["linear_impulse_refinement"]["twice_rounded_radius_N_s"]))
'@ | python -B - | Tee-Object artifacts/m4s2-recheck/fresh.log
```

### Compatibility and DLL-only smoke

```powershell
. ./tools/Alpha3Qualification/Compare-PublishedSdk.ps1 $pair artifacts/m1/official-alpha-1/github-download/QuantumDynamixLib-SDK-v1.0.0-alpha.1.zip artifacts/alpha2/publication/assets/QuantumDynamixLib-SDK-v1.0.0-alpha.2.zip "$r/verified.txt" artifacts/alpha3-release/public-download/QuantumDynamixLib-SDK-v1.0.0-alpha.3.zip 0.1.1-functions.1
$candidate="$r/base"
Get-SdkApi 'M4S1' $null | Sort-Object -CaseSensitive | Set-Content "$r/base.txt"
Compare-Object (Get-Content "$r/base.txt") (Get-Content "$r/verified.txt") -CaseSensitive | Measure-Object
dotnet build tools/BetaQualification -c Release --artifacts-path "$r/smoke" "-p:SdkDirectory=$pair" > "$r/smoke.log"
dotnet "$r/smoke/bin/BetaQualification/release/BetaQualification.dll" smoke
foreach($n in 2,3){
 $src="artifacts/managed-performance/precompiled-alpha$n"
 $dest="$r/alpha$n"
 Copy-Item $src $dest -Recurse
 Copy-Item "$pair/*.dll" $dest -Force
 if((Get-FileHash "$src/QuantumDynamix.Tests.dll").Hash -ne (Get-FileHash "$dest/QuantumDynamix.Tests.dll").Hash){throw "Test assembly changed"}
 dotnet vstest "$dest/QuantumDynamix.Tests.dll" "--ResultsDirectory:$r" "--logger:trx;LogFileName=alpha$n.trx" > "$r/alpha$n.log"
 Get-Content "$r/alpha$n.log" -Tail 3
}
```

Run the independent three-way replay below so a fingerprint difference cannot skip later examples. The final command invokes the unmodified strict gate and is expected to throw at the Alpha 1 fingerprints.

```powershell
foreach($name in 'SplineAndSurface','TrackGeometry','SpatialClearance','M2GeometryBenchmark'){
 $src=if($name -eq 'M2GeometryBenchmark'){'artifacts/m2/benchmark/alpha1/bin/M2GeometryBenchmark/release'}else{"artifacts/alpha2/publication/example-builds/bin/$name/release"}
 $argList=if($name -eq 'M2GeometryBenchmark'){@('legacy','2')}else{@()}
 foreach($variant in 'original','base','verified'){
  $dest=(New-Item -ItemType Directory "$r/$variant-$name").FullName
  Copy-Item "$src/$name.*" $dest
  $sdk=if($variant -eq 'original'){$src}else{"$r/$variant"}
  Copy-Item "$sdk/Quantum*.dll" $dest
  if((Get-FileHash "$src/$name.dll").Hash -ne (Get-FileHash "$dest/$name.dll").Hash){throw "Consumer changed"}
  $output = @(dotnet "$dest/$name.dll" @argList)
  if($name -eq 'M2GeometryBenchmark'){$output=$output | ConvertFrom-Csv | ForEach-Object {"$($_.length_m),$($_.checksum)"}}
  $output | Set-Content "$dest/output.txt"
 }
 foreach($ref in 'original','base'){
  $diff=Compare-Object (Get-Content "$r/$ref-$name/output.txt") (Get-Content "$r/verified-$name/output.txt") -CaseSensitive
  "$name $ref differences: $(@($diff | Where-Object SideIndicator -eq '=>').Count)"
 }
}
./tools/Alpha3Qualification/Test-PublishedConsumers.ps1 $pair artifacts/m1/official-alpha-1/baseline-compatibility artifacts/m2/benchmark/alpha1/bin/M2GeometryBenchmark/release artifacts/alpha2/publication/example-builds/bin "$r/consumers"
```

### Matched timings

```powershell
$ErrorActionPreference='Stop'
$PSNativeCommandUseErrorActionPreference=$true
foreach($name in 'base','verified'){
 dotnet build tools/M2GeometryBenchmark -c Release --artifacts-path "$r/matched-$name" "-p:SdkBinaries=$r/$name" -p:Alpha3Api=true -p:M4Api=true > "$r/matched-build-$name.log"
 $dir="$r/matched-$name/bin/M2GeometryBenchmark/release"
 foreach($dll in Get-ChildItem "$r/$name/*.dll"){
 if((Get-FileHash "$dir/$($dll.Name)").Hash -ne (Get-FileHash $dll.FullName).Hash){throw 'DLL mismatch'}
 }
}
$i=0
foreach($name in 'base','verified','verified','base'){
 $i++
 dotnet "$r/matched-$name/bin/M2GeometryBenchmark/release/M2GeometryBenchmark.dll" kinematics 30 > "$r/matched-$name-$i.csv"
 Get-Content "$r/matched-$name-$i.csv" | Select-String '^# hinge|peak_working|^hinge-fit-384,384,1,'
}
@'
import csv,glob,statistics as st, math
for name in ['base','verified']:
 rows=[]
 for f in glob.glob('artifacts/m4s2-recheck/matched-'+name+'-*.csv'):
    with open(f) as s: rows.extend(r for r in csv.DictReader(line for line in s if not line.startswith('#')) if int(r['run'])>0)
 for key in sorted(set(r['fixture'] for r in rows)):
    data=[r for r in rows if r['fixture']==key]
    t=sorted(float(r['ms']) for r in data)
    print(name,key,len(t),st.median(t),t[math.ceil(.95*len(t))-1],st.median(int(r['allocated_bytes']) for r in data),data[0]['work'],data[0]['maximum_error'])
'@ | python -B -
```
