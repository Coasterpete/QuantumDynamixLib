# Articulated contact-train scaling

`contact-train` exercises 2, 4, and 8 connected chassis on a 38 m straight horizontal rail with one independently rotating wheel per chassis. Every wheel is mounted through its chassis center of mass on a revolute bearing. Adjacent chassis centers are 3 m apart, connected by spherical point joints with symmetric 1.5 m arms. The train has 4, 8, or 16 physical bodies and 3, 7, or 15 bilateral joints. One bounded, smooth rail patch is paired with each wheel. The fixture starts with 1 m/s translation and compatible 5 rad/s wheel spin. Each attempted replay starts from the same initialized state and advances 20 discrete steps of 0.001 s each.

Each chassis and wheel has mass `4c` and `c` kg with `c = 1 + i/8` for zero-based chassis index `i`. The wheel's axial inertia is `0.02c` kg·m² and radius is 0.2 m. Gravity is 9.81 m/s². In the coast mode, the analytical vertical reaction is `5c * 9.81` N for each matched support, with constant speed and spin. In the rolling-pull mode, each chassis receives `20c` N horizontally and the rail has coefficient 0.4. The analytical adhesion solution follows from total longitudinal impulse and wheel spin balance. The common acceleration is `20 / (5 + 0.02/0.2²)` m/s², the backward tangential force is `0.02c * acceleration / 0.2²` N, and the angular rate equals speed divided by radius. Because the inertial and load scale factors match, the ideal couplers transmit no net traction in the analytic reference. The local geometry and bilateral solve still execute on every measured step.

The fixture checks the exact number of matched contacts and impulses, absolute normal reaction error no greater than 1e-6 N per wheel, total support error no greater than chassis count times 1e-6 N, tangential error no greater than 2e-5 N per wheel, contact gaps no greater than 1e-8 m, and bilateral gap and slip limits of 1e-10 m and 1e-10 m/s. Speed and angular rate must agree within 1e-7 m/s and 5e-7 rad/s. These are synthetic fixture thresholds. The timed loop covers solving and independent verification, with verification time also recorded separately. The CSV includes solver-accepted contact geometry evaluation counts and final normal active-set iterations, with full replay time accounting for every executed solve. Unresolved attempts retain the verified prefix length, observed error, and diagnostic and are omitted from completed-run percentiles.

## Measured scaling

The figures below record the initial Alpha 3 candidate. The refreshed candidate uses the same fixture and thresholds. [Matched results for both candidates](Alpha3PerformanceRefinement.md#matched-contact-replays)

The Release runner used an Intel Core i7-14700KF, Windows x64, .NET 10.0.15, and affinity mask `0x4`. The reported first invocation at each fixture precedes its five warm measurements. Only the first fixture is the first managed execution of the process. Warm p95 is the nearest-rank statistic over five observations. Each complete replay covers 20 ms of simulated time.

| Chassis | Mode | First ms | Warm p50 ms | Warm p95 ms | Maximum managed allocation per replay |
| ---: | --- | ---: | ---: | ---: | ---: |
| 2 | Coast | 368.56 | 312.50 | 321.07 | 63,039,400 B |
| 2 | Rolling pull | 337.83 | 338.10 | 339.49 | 106,493,400 B |
| 4 | Coast | 624.46 | 629.01 | 640.28 | 130,890,744 B |
| 4 | Rolling pull | 1,005.85 | 1,014.15 | 1,022.39 | 697,694,976 B |
| 8 | Coast | 1,305.79 | 1,297.86 | 1,315.10 | 288,846,232 B |
| 8 | Rolling pull | 8,733.90 | 8,642.30 | 8,710.71 | 8,780,169,184 B |

All 36 runs completed against the fixture criteria. The final configuration used a contact geometry position tolerance of 1e-11 m and tangency tolerance of 1e-10. An earlier smoke run with the default geometry resolution exceeded the unchanged 1e-6 N per-contact limit in the larger coast and loaded cases. The corresponding failures are retained in `artifacts/alpha3/articulated-contact/smoke.csv`.

Maximum error across the final runs was 5.40e-7 N per normal reaction, 2.64e-6 N for tangential reaction, and 3.31e-6 N for total support. The maximum accepted gap was 4.51e-14 m, maximum bilateral gap was 1.78e-15 m, maximum speed error was 4.87e-11 m/s, and maximum spin error was 1.42e-8 rad/s. Accepted endpoint searches contributed 7,880, 15,760, and 31,520 evaluations across the three train sizes. The process peak working set was 54,616,064 bytes. Managed allocation is cumulative within each timed replay. The 8-chassis cases took about 66 times the simulated duration for coast and 436 times for rolling pull at p95. This quantifies the cost of the current coupled solver on that supported topology.

The full CSV and timing summary are in `artifacts/alpha3/articulated-contact/contact-train.csv` and `artifacts/alpha3/articulated-contact/contact-train.txt`.

## Reproduce

Build the existing benchmark against a matching Alpha 3 Release DLL pair. The optional benchmark mode selects logical CPU 2 on Windows when it is available.

```powershell
$sdk = (Resolve-Path './bin/Release/net10.0').Path
$bench = 'artifacts/alpha3/articulated-contact'
dotnet build tools/M2GeometryBenchmark/M2GeometryBenchmark.csproj -c Release --artifacts-path $bench '-p:Alpha3Api=true' "-p:SdkBinaries=$sdk"
dotnet "$bench/bin/M2GeometryBenchmark/release/M2GeometryBenchmark.dll" contact-train 5
```
