# M1 GPU compute experiment

## Result

For this weighted quintic position batch, the first tested size where a verified GPU round trip beat the one-worker optimized SDK CPU path at both median and p95 was **1,024 samples** on DirectX 12 and Vulkan, for FP32 and FP64. The Vulkan FP32 resident path crossed at **256 samples**. The other resident paths crossed consistently at 1,024 samples. At 256 samples Vulkan FP64 resident was slightly faster at the median and slower at p95. CPU won at 64 samples. These thresholds apply to the measured batch and comparison path.

The workstation used an RTX 4070, NVIDIA driver 617.42, and an i7-14700KF. The DirectX device reported `DoublePrecisionFloatShaderOps`, and the Vulkan 1.4 device reported `shaderFloat64`. Both APIs executed both shader precisions. A separate Vulkan FP64 run with the installed validation layer produced no reported Vulkan validation errors.

## Procedure

- The fixture is a clamped degree-five NURBS curve with 256 positive-weight controls, about 25.5 m along its principal axis. Each input size uses a fixed shuffled sequence of interior parameters. The GPU evaluates weighted homogeneous controls using de Boor recurrence and divides by the interpolated homogeneous weight. The existing FP64 SDK batch evaluates the rational basis independently and provides the XYZ reference. Its position-only evaluation writes into the current caller-owned `CurveJet3d` buffer. It uses one CPU worker and allocates zero managed bytes in the measured kernel.
- Each GPU API and precision ran 25 warm measurements per size in ascending order and 25 in descending order after four discarded measurements per size in each process. The CPU measurement has 25 runs after four warm-ups. The native benchmark times model/parameter packing, submission, synchronization and host verification. Device timestamps split transfer, dispatch and readback. The resident path dispatches again with device-local input and output, charging command recording, submission and synchronization and omitting transfers from that loop. A resident-input dispatch is separately read back and checked per series and size. GPU setup and the first round trip are reported separately.
- The same HLSL builds DXIL and SPIR-V through the installed `dxc`. The Vulkan binaries also pass `spirv-val`. The native probe uses installed Windows SDK and Vulkan SDK headers and existing driver runtimes. Its build lives under `tools/M1GpuProbe`, outside the SDK solution and project. It adds zero package references and required runtime dependencies to the production SDK.

## Latency and crossover

All entries are milliseconds. CPU cells show median/p95. GPU cells show **verified round-trip median/p95 · resident median/p95**. Verified round-trip includes packing, submission, transfer, execution, synchronization, readback and complete position comparison. Resident wall time covers the synchronized dispatch. Its comparison is performed separately.

| Samples | CPU FP64 | DirectX 12 FP32 | DirectX 12 FP64 | Vulkan FP32 | Vulkan FP64 |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 64 | 0.013/0.013 | 0.062/0.065 · 0.054/0.056 | 0.068/0.070 · 0.059/0.061 | 0.050/0.060 · 0.042/0.045 | 0.056/0.079 · 0.048/0.066 |
| 256 | 0.051/0.052 | 0.063/0.067 · 0.054/0.058 | 0.068/0.071 · 0.060/0.061 | 0.052/0.054 · 0.042/0.044 | 0.058/0.077 · 0.048/0.064 |
| 1024 | 0.196/0.200 | 0.065/0.068 · 0.054/0.057 | 0.073/0.113 · 0.060/0.078 | 0.053/0.067 · 0.043/0.053 | 0.062/0.072 · 0.049/0.058 |
| 4096 | 0.769/0.840 | 0.076/0.102 · 0.054/0.063 | 0.089/0.092 · 0.063/0.066 | 0.065/0.070 · 0.042/0.044 | 0.077/0.081 · 0.051/0.056 |
| 16384 | 3.169/3.281 | 0.123/0.128 · 0.056/0.063 | 0.162/0.167 · 0.083/0.086 | 0.111/0.113 · 0.044/0.046 | 0.148/0.154 · 0.070/0.073 |
| 65536 | 12.600/12.760 | 0.320/0.391 · 0.069/0.097 | 0.485/0.541 · 0.173/0.195 | 0.299/0.312 · 0.057/0.070 | 0.465/0.479 · 0.158/0.168 |
| 262144 | 49.355/49.755 | 1.123/1.169 · 0.083/0.118 | 1.750/1.828 · 0.468/0.533 | 1.100/1.168 · 0.074/0.154 | 1.776/1.892 · 0.452/0.477 |

At 262,144 samples the verified GPU path was about **44–45×** faster at the median in FP32 and **28×** in FP64 for this workload. These ratios compare one CPU worker and GPU end-to-end work. The experiment does not establish a crossover for multithreaded CPU evaluation, full jets, station inversion, track reconstruction, or in-editor contention.

### Breakdown at 262,144 samples

Each entry is a median in milliseconds. Device-stage times are contained in the wall wait and are not additive to it.

| Phase | DX12 FP32 | DX12 FP64 | Vulkan FP32 | Vulkan FP64 |
| --- | ---: | ---: | ---: | ---: |
| Pack | 0.046 | 0.062 | 0.052 | 0.099 |
| Submit | 0.032 | 0.035 | 0.022 | 0.020 |
| Wait | 0.292 | 0.919 | 0.276 | 0.904 |
| Upload GPU | 0.047 | 0.091 | 0.047 | 0.090 |
| Dispatch GPU | 0.018 | 0.396 | 0.017 | 0.395 |
| Readback GPU | 0.196 | 0.399 | 0.183 | 0.391 |
| Verify | 0.751 | 0.731 | 0.749 | 0.745 |
| Verified total | 1.123 | 1.750 | 1.100 | 1.776 |
| Resident wall | 0.083 | 0.468 | 0.074 | 0.452 |
| Resident GPU | 0.019 | 0.397 | 0.018 | 0.395 |

Setup across both orderings ranged from 172 to 300 ms on DirectX 12 and 122 to 138 ms on Vulkan. The first 64-sample GPU round trip in ascending order took 0.37–2.00 ms across the four variants. The warm crossover assumes an existing device, buffers, and pipeline.

The first Vulkan trial selected coherent but uncached host readback memory. At 262,144 samples CPU verification alone then consumed about 53 ms. Preferring host-cached coherent readback reduced that phase to about 0.75 ms. The observed memory flags were `0xe`. The table uses the corrected memory selection. The diagnostic first runs remain under `artifacts/m1/gpu/*-uncached.csv`. [Vulkan memory properties](https://docs.vulkan.org/refpages/latest/refpages/source/VkMemoryPropertyFlagBits.html) · [Vulkan timestamp specification](https://docs.vulkan.org/refpages/latest/refpages/source/vkCmdWriteTimestamp.html) · [DirectX timestamp documentation](https://learn.microsoft.com/en-us/windows/win32/direct3d12/timing)

## Accuracy

For both APIs the worst FP32 position error across the seven sizes was **8.40e-6 m**, with RMS **1.26e-6 m** at 262,144 samples. The worst FP64 position error was **1.78e-14 m**, with RMS **2.85e-15 m** at 262,144 samples. No position exceeded the 2e-5 m comparison threshold. The separately read-back resident runs produced the same error maxima.

This validates finite, moderate-weight, position-only inputs at the scale tested. Position error can grow at large world offsets or for poorly conditioned weights. Derivatives, repeated/discontinuous knots, periodic seams, force/telemetry evaluation, and graphics interoperability were outside this kernel. CPU reconstruction and verification continue to use authoritative FP64.

## Zenith.NET

Zenith.NET provides compute dispatch, storage buffers, shader compilation and synchronization on DirectX 12 and Vulkan. Its Vulkan backend requires the documented descriptor-heap capability and the RTX 4070 driver reports that extension. The measured probe uses the native APIs directly. Zenith.NET was assessed from its source and documentation and has no measured timing or shader qualification here. It remains an MIT-licensed candidate for a separately approved wrapper experiment. Application deployment would also need review of the chosen backend and shader-tool dependencies. [Zenith.NET project](https://github.com/qian-o/Zenith.NET/) · [Compute sample](https://github.com/qian-o/ZenithTutorials/blob/master/ZenithTutorials/Renderers/ComputeShaderRenderer.cs) · [Tagged Vulkan backend](https://github.com/qian-o/Zenith.NET/blob/v1.1.0/sources/Zenith.NET.Vulkan/VKGraphicsContext.cs)

## Reproduce

Run in the SDK checkout with the already installed C++ and Vulkan SDK tools. The first command builds the SDK DLLs, runs the .NET CPU reference, compiles the shaders and standalone native probe, and measures ascending workloads. The second reuses those fixtures and binaries in descending order. Raw logs and shader binaries go into the ignored `artifacts/m1/gpu` directory.

```powershell
& ./tools/M1GpuProbe/Measure.ps1
& ./tools/M1GpuProbe/Measure.ps1 -RunOnly -Reverse
```
