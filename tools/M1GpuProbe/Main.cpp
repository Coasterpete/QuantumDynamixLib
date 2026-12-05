#include "Probe.h"
#include "VulkanBackend.h"
#include "DirectXBackend.h"

struct Accuracy
{
    double maximum, rms;
    uint32_t over;
};

template<typename Real> Accuracy verify(const Fixture& fixture, const void* output)
{
    double maximum = 0, squared = 0;
    uint32_t over = 0;
    const auto* value = static_cast<const Real*>(output);
    for (uint32_t i = 0; i < fixture.count; i++)
    {
        double point = 0;
        for (int axis = 0; axis < 3; axis++)
        {
            size_t index = 3 * i + axis;
            double difference = double(value[index]) - fixture.expected[index];
            if (!std::isfinite(difference)) { throw std::runtime_error("GPU returned a non-finite value"); }
            point += difference * difference;
        }
        squared += point;
        double error = std::sqrt(point);
        maximum = std::max(maximum, error);
        if (error > 2e-5) { over++; }
    }
    return {maximum, std::sqrt(squared / fixture.count), over};
}

template<class Backend, typename Real>
void measure(const std::string& root, const char* api, const std::string& extension, bool descending)
{
    constexpr bool fp64 = sizeof(Real) == sizeof(double);
    const char* precision = fp64 ? "FP64" : "FP32";
    auto code = loadShader(root + "/spline" + (fp64 ? "64." : "32.") + extension);
    auto start = Clock::now();
    Backend backend(code, sizeof(Real), fp64);
    std::printf("# %s,%s,setup_ms,%.6f\n", api, precision, milliseconds(start));
    std::array<uint32_t,7> sizes{64, 256, 1024, 4096, 16384, 65536, 262144};
    if (descending) { std::reverse(sizes.begin(), sizes.end()); }
    for (uint32_t size : sizes)
    {
        Fixture fixture = loadFixture(root, size);
        const int warmup = 4, repetitions = 25;
        for (int run = -warmup; run < repetitions; run++)
        {
            auto begin = Clock::now();
            auto* upload = static_cast<Real*>(backend.Upload());
            std::transform(fixture.input.begin(), fixture.input.end(), upload, [](double x) { return Real(x); });
            auto packed = Clock::now();
            Metrics withTransfer = backend.Run(size, true, true);
            auto ready = Clock::now();
            Accuracy accuracy = verify<Real>(fixture, backend.Output());
            double checkedMs = milliseconds(ready);
            Metrics resident = backend.Run(size, false, false);

            if (run == -warmup)
            {
                std::printf("# %s,%s,%u,first_round_trip_ms,%.6f\n", api, precision, size, milliseconds(begin, ready));
            }
            if (run >= 0)
            {
                std::printf("%s,%s,%u,%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.12g,%.12g,%u\n",
                    api, precision, size, run, milliseconds(begin, packed), withTransfer.wall, withTransfer.submit,
                    withTransfer.wait, withTransfer.upload, withTransfer.dispatch, withTransfer.readback, checkedMs,
                    milliseconds(begin, ready) + checkedMs, resident.wall, resident.dispatch, accuracy.maximum, accuracy.rms, accuracy.over);
            }
        }

        // Independently read back a resident-input dispatch at the end of the series.
        backend.Run(size, false, true);
        Accuracy residentCheck = verify<Real>(fixture, backend.Output());
        std::printf("# %s,%s,%u,resident_check,max=%.12g,rms=%.12g,over=%u\n",
            api, precision, size, residentCheck.maximum, residentCheck.rms, residentCheck.over);
    }
}

int main(int argc, char** argv)
{
    if (argc < 4) { std::fputs("Usage: M1GpuProbe folder vulkan|dx12 32|64 [reverse]\n", stderr); return 2; }
    const std::string root = argv[1], api = argv[2], precision = argv[3];
    bool descending = argc > 4;
    std::puts("api,precision,samples,run,pack_ms,roundtrip_ms,submit_ms,wait_ms,upload_gpu_ms,dispatch_gpu_ms,readback_gpu_ms,verify_ms,verified_total_ms,resident_wall_ms,resident_gpu_ms,max_m,rms_m,over_2e_5_m");
    try
    {
        if (api == "vulkan" && precision == "32") { measure<VulkanBackend, float>(root, "Vulkan", "spv", descending); }
        else if (api == "vulkan" && precision == "64") { measure<VulkanBackend, double>(root, "Vulkan", "spv", descending); }
        else if (api == "dx12" && precision == "32") { measure<DirectXBackend, float>(root, "DX12", "dxil", descending); }
        else if (api == "dx12" && precision == "64") { measure<DirectXBackend, double>(root, "DX12", "dxil", descending); }
        else { throw std::runtime_error("Unrecognized backend or precision"); }
    }
    catch (const std::exception& ex)
    {
        std::fprintf(stderr, "%s\n", ex.what());
        return 1;
    }
}
