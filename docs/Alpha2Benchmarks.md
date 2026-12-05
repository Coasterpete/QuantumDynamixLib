# Alpha 2 geometry benchmark

The `m24-track-v1` runner uses five synthetic FP64 track layouts at 500, 1,000, 2,000, 3,000, and 5,000 m. The geometry varies lateral and vertical curvature, sinusoidal banking, and spine section dimensions. Every layout has two physical rails, a transitioned spine, and instanced ties. Layouts of 2,000 m and longer add a second repeated connection component. The runner scales the input spline to the measured station length and partitions it into stable regions of roughly 75 m. The benchmark does not represent any particular manufacturer's track or establish structural behavior.

Measurements use Release .NET SDK 10.0.404 and .NET runtime 10.0.15 on Windows x64 on the i7-14700KF. The benchmark process was pinned to one logical processor. Each operation had one warm-up and 12 measured runs per fixture. p95 is nearest rank. The raw CSV records each invocation, cumulative current-thread allocations, numerical outputs, and geometry counts. Peak working set for the process across all runs was 127,840,256 bytes, about 121.9 MiB.

## Track geometry

Full generation includes sweeps and repeated placement. The incremental workload alternates between two spine definitions and retains the same immutable rail geometry, station map, and placement inputs. It uses a previously published snapshot and reuses the unchanged rails and placements.

| Station length | Full p50 / p95 ms | Spine edit p50 / p95 ms | Full / edit maximum allocated MB | Baseline vertices | Baseline triangles | Instances | Reused chunks |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 500 m | 27.89 / 32.24 | 4.66 / 7.21 | 12.48 / 4.15 | 7,920 | 10,656 | 201 | 21 |
| 1,000 m | 34.65 / 36.48 | 5.04 / 5.51 | 16.31 / 5.54 | 10,540 | 13,792 | 401 | 42 |
| 2,000 m | 69.44 / 74.38 | 8.89 / 9.27 | 29.08 / 9.40 | 19,440 | 26,112 | 1,272 | 108 |
| 3,000 m | 99.10 / 118.71 | 13.47 / 14.35 | 46.99 / 15.73 | 29,240 | 39,872 | 1,907 | 160 |
| 5,000 m | 157.58 / 164.84 | 21.62 / 37.47 | 74.30 / 23.95 | 47,920 | 65,824 | 3,177 | 268 |

On the 5,000 m fixture, the incremental spine edit was about **7.29× as fast at the median** and allocated **67.8% fewer managed bytes** at the measured maximum. This comparison applies to the defined spine edit with verified chunk reuse.

Without repeated placement, the 5,000 m sweeps took 117.26 ms median and 135.75 ms p95. Placement alone took 40.58 ms median and 41.87 ms p95. The track sweep fixture measures observed midpoint deviations. No caller-supplied sweep certificate is included. The unresolved column in the track rows records the cells lacking a conservative physical sweep error bound. It does not indicate missing visual triangles.

## Tessellation and queries

The endpoints of the workload range are shown below. Each surface-tessellation workload uses the same short rational cylinder, producing 324 vertices and 512 triangles. The spatial index covers the generated mesh chunks. The minimum-distance and clearance batches use short curved subintervals from the corresponding complete layout.

| Operation | 500 m fixture p50 / p95 ms | 5,000 m fixture p50 / p95 ms | 5,000 m fixture count |
| --- | ---: | ---: | --- |
| Certified curve tessellation | 18.81 / 40.00 | 77.03 / 82.39 | 771 edges |
| Certified surface tessellation | 25.40 / 29.52 | 24.84 / 25.57 | 512 triangles |
| BVH build | 0.01 / 0.03 | 0.07 / 0.10 | 201 boxes |
| BVH single-leaf refit | <0.01 / 0.02 | 0.01 / 0.02 | 201 boxes |
| BVH overlap batch | <0.01 / <0.01 | 0.04 / 0.05 | 201 queries |
| Global minimum-distance batch | 17.98 / 20.44 | 24.21 / 25.43 | 7 queries |
| Static clearance batch | 2.42 / 2.52 | 9.62 / 10.01 | 8 queries |

Broad-phase overlap batches recorded zero current-thread managed allocations. All distance and clearance batches completed. On the 5,000 m fixture, maximum distance-bracket widths in those batches were 0.02885 m and 0.02843 m respectively, within their 0.03 m query tolerance. Certified geometry tessellation and observed physical sweep deviation are separate results.

## Supporting M1 preview replay

A separate eight-run replay of the existing prepared 100 m windows measured 5.53–7.20 ms p95 for low curvature and 156.23–355.83 ms p95 for varied curvature. Early, middle and late varied windows had p95 of 156.23, 291.61 and 355.83 ms. The constant and varying acceleration cases reran with the existing reference quadrature. The varying profile retained analytic maximum errors of 3.55e-15 m/s for speed and 1.78e-14 s for elapsed time. These workloads confirm that varied FVD reconstruction remains above the 50 ms objective.

## Reproduce

With a Release SDK build, reference the DLL pair using the existing benchmark project and select track mode.

~~~powershell
$sdk = (Resolve-Path './bin/Release/net10.0').Path
dotnet build tools/M2GeometryBenchmark/M2GeometryBenchmark.csproj -c Release --artifacts-path artifacts/alpha2/benchmark/runner "-p:SdkBinaries=$sdk"
dotnet ./artifacts/alpha2/benchmark/runner/bin/M2GeometryBenchmark/release/M2GeometryBenchmark.dll track 12
~~~

Raw CSV and derived statistics are under `artifacts/alpha2/benchmark` in the qualification checkout. A spine geometry update is a different workload from an FVD reconstruction preview. The 50 ms prepared FVD preview target does not follow from these mesh timings. Tail-latency parity with Alpha 1 remains unqualified.
